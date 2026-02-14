//! Blinks the LED on a Pico board
//!
//! This will blink an LED attached to GP25, which is the pin the Pico uses for the on-board LED.
#![no_std]
#![no_main]

mod adc;
mod buzzer;
mod commands;
mod config;
mod led;
mod power;
mod relay;
mod state;
mod uart;

// Provide an alias for our BSP so we can switch targets quickly.
// Uncomment the BSP you included in Cargo.toml, the rest of the code does not need to change.
use waveshare_rp2040_zero as bsp;
// HERE /\ -- choose your BSP
// HERE /\ -- choose your BSP
// HERE /\ -- choose your BSP

use defmt::*;
use defmt_rtt as _;
use embedded_hal::pwm::SetDutyCycle;
use panic_halt as _;
//use panic_probe as _;
use ads1x1x::{Ads1x1x, FullScaleRange, SlaveAddr};

use bsp::entry;
use bsp::hal::{
    clocks::{init_clocks_and_plls, Clock},
    fugit::RateExtU32,
    gpio,
    i2c::I2C,
    pac,
    pio::PIOExt,
    pwm::Slices,
    sio::Sio,
    timer::Timer,
    uart::{DataBits, StopBits, UartConfig, UartPeripheral},
    watchdog::Watchdog,
};
use bsp::XOSC_CRYSTAL_FREQ;
use core::fmt::Write;
use core::iter::once;
use smart_leds::{brightness, SmartLedsWrite, RGB8};
use ws2812_pio::Ws2812;

use crate::adc::{compute_batt_current, compute_batt_voltage, read_ads1115_a0, read_ads1115_a1};
use crate::commands::CommandParser;
use crate::power::{handle_adc_failure, handle_battery_voltage};
use crate::relay::set_relay_enabled;
use crate::state::PowerState;
use crate::uart::{handle_shutdown_countdown, process_uart_commands};
#[entry]
fn main() -> ! {
    info!("Program start");
    let mut pac = pac::Peripherals::take().unwrap();
    let core = pac::CorePeripherals::take().unwrap();
    let mut watchdog = Watchdog::new(pac.WATCHDOG);
    let sio = Sio::new(pac.SIO);

    let clocks = init_clocks_and_plls(
        XOSC_CRYSTAL_FREQ,
        pac.XOSC,
        pac.CLOCKS,
        pac.PLL_SYS,
        pac.PLL_USB,
        &mut pac.RESETS,
        &mut watchdog,
    )
    .ok()
    .unwrap();

    let mut delay = cortex_m::delay::Delay::new(core.SYST, clocks.system_clock.freq().to_Hz());
    let timer = Timer::new(pac.TIMER, &mut pac.RESETS, &clocks);

    let pins = bsp::Pins::new(
        pac.IO_BANK0,
        pac.PADS_BANK0,
        sio.gpio_bank0,
        &mut pac.RESETS,
    );

    // UART TX (characters sent from pico) on pin 1 (GPIO0) and RX (on pin 2 (GPIO1)
    let uart_pins = (
        pins.gp0.into_function::<gpio::FunctionUart>(),
        pins.gp1.into_function::<gpio::FunctionUart>(),
    );
    // Create a UART driver
    let mut uart = UartPeripheral::new(pac.UART0, uart_pins, &mut pac.RESETS)
        .enable(
            UartConfig::new(115200_u32.Hz(), DataBits::Eight, None, StopBits::One),
            clocks.peripheral_clock.freq(),
        )
        .unwrap();
    uart.write_full_blocking(b"START\r\n");

    // I2C setup for ADS1115 (16-bit ADC with programmable gain)
    // SDA: GP14, SCL: GP15 (I2C1)
    // ADS1115 provides much better precision than internal 12-bit ADC
    // 16-bit resolution: 65536 steps vs 4096 steps (16x better!)
    // A0: Battery voltage (through 5x voltage divider)
    // A1: Battery current (through amplifier and 5x voltage divider)
    let sda_pin = pins.gp14.reconfigure();
    let scl_pin = pins.gp15.reconfigure();

    let i2c = I2C::i2c1(
        pac.I2C1,
        sda_pin,
        scl_pin,
        400.kHz(),
        &mut pac.RESETS,
        &clocks.system_clock,
    );

    // Initialize ADS1115 with default address (0x48) in Continuous mode
    // Continuous mode is more reliable for repeated readings than OneShot
    let ads = Ads1x1x::new_ads1115(i2c, SlaveAddr::default());

    // Convert to Continuous conversion mode for reliable repeated readings
    let mut ads = ads.into_continuous().ok().unwrap(); // Configure ADS1115 settings
                                                       // Set full scale range to ±4.096V (good for 3.3V systems with 5x divider)
                                                       // This gives us resolution of: 4.096V / 32768 = 0.000125V per step (4x better than internal ADC)
    if let Err(_) = ads.set_full_scale_range(FullScaleRange::Within4_096V) {
        uart.write_full_blocking(b"ADS1115 FSR error\r\n");
    }

    // Set data rate to 128 SPS (samples per second) for faster readings
    if let Err(_) = ads.set_data_rate(ads1x1x::DataRate16Bit::Sps128) {
        uart.write_full_blocking(b"ADS1115 rate error\r\n");
    }

    uart.write_full_blocking(b"ADS1115 Continuous mode\r\n");

    // Give ADS1115 time to settle
    delay.delay_ms(100);
    let (mut pio, sm0, _, _, _) = pac.PIO0.split(&mut pac.RESETS);
    let mut ws = Ws2812::new(
        // The onboard NeoPixel is attached to GPIO pin #16 on the Waveshare RP2040-Zero.
        pins.neopixel.into_function(),
        &mut pio,
        sm0,
        clocks.peripheral_clock.freq(),
        timer.count_down(),
    );

    // Initialize PWM for buzzer on GP6
    let mut pwm_slices = Slices::new(pac.PWM, &mut pac.RESETS);
    let pwm3 = &mut pwm_slices.pwm3;
    pwm3.set_ph_correct();
    pwm3.enable();

    // Configure PWM channel A on PWM3 for GP6
    let buzzer_channel = &mut pwm3.channel_a;
    buzzer_channel.output_to(pins.gp6);

    // CRITICAL: Ensure buzzer starts OFF to prevent overheating
    let _ = buzzer_channel.set_duty_cycle(0);

    //let mut led_pin = pins.led.into_push_pull_output();
    let mut relay_servos_pin = pins.gp8.into_push_pull_output();
    let mut relay_all_pin = pins.gp7.into_push_pull_output();

    // Initialize relays:
    // - Servo relay OFF (will stay off until CMD:ENABLE_SERVOS is received)
    // - Pi relay ON (Pi can boot immediately)
    set_relay_enabled(
        &mut relay_servos_pin,
        false,
        config::SERVO_RELAY_ACTIVE_HIGH,
    );
    set_relay_enabled(&mut relay_all_pin, true, config::ALL_RELAY_ACTIVE_HIGH);

    ws.write(brightness(once(RGB8 { r: 0, g: 128, b: 0 }), 200))
        .unwrap();

    uart.write_full_blocking(b"INFO:SERVOS_DISABLED_WAITING_CMD\r\n");

    // Startup beep sequence - 3 short beeps
    // for _ in 0..3 {
    //     beep(buzzer_channel, &mut delay, 2000, 100);
    // }

    let mut state = PowerState::new();
    let mut command_parser = CommandParser::new();

    loop {
        process_uart_commands(&mut uart, &mut state, &mut command_parser);
        handle_shutdown_countdown(&mut uart, &mut state, &mut relay_servos_pin, &mut ws);

        // Read from ADS1115 16-bit ADC in Continuous mode
        // Channel A0: Battery voltage (through 5x divider)
        // Channel A1: Battery current (through amplifier and 5x divider)
        // Take 10 samples per channel for averaging, then switch channels
        // This is more efficient than switching every reading
        let volt_at_pin = read_ads1115_a0(&mut ads, &mut delay, 10);
        let amp_at_pin = read_ads1115_a1(&mut ads, &mut delay, 10);

        // Debug: check if readings are failing
        if volt_at_pin.is_none() {
            let _ = writeln!(uart, "ERROR:ADS_A0_READ_FAILED\r\n");
        }
        if amp_at_pin.is_none() {
            let _ = writeln!(uart, "ERROR:ADS_A1_READ_FAILED\r\n");
        }

        if let (Some(v_pin), Some(a_pin)) = (volt_at_pin, amp_at_pin) {
            // Successfully read ADC values, reset failure counter
            state.record_read_success();

            // Apply voltage divider calculations to get actual battery voltage and current
            // ADS1115 gives us 16-bit precision with ±4.096V range
            // Resolution: 0.000125V per step (much better than internal 12-bit ADC)
            let batt_voltage =
                config::FORCE_BATT_VOLTAGE.unwrap_or_else(|| compute_batt_voltage(v_pin));
            let _batt_current = compute_batt_current(a_pin);

            handle_battery_voltage(
                batt_voltage,
                &mut state,
                &mut relay_servos_pin,
                &mut relay_all_pin,
                &mut ws,
                &mut uart,
                buzzer_channel,
                &mut delay,
            );

            let _ = writeln!(
                uart,
                "DATA:VOLTAGE:{:.3}\r\nDATA:CURRENT:{:.3}\r\n",
                batt_voltage, 0 /*batt_current*/
            );
        } else {
            // Failed to read ADC values
            let failed_read_count = state.record_read_failure();

            handle_adc_failure(
                failed_read_count,
                &mut relay_servos_pin,
                &mut relay_all_pin,
                &mut ws,
                &mut uart,
            );
        }

        delay.delay_ms(config::LOOP_DELAY_MS);
    }
}
