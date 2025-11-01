//! Blinks the LED on a Pico board
//!
//! This will blink an LED attached to GP25, which is the pin the Pico uses for the on-board LED.
#![no_std]
#![no_main]

// Provide an alias for our BSP so we can switch targets quickly.
// Uncomment the BSP you included in Cargo.toml, the rest of the code does not need to change.
use waveshare_rp2040_zero as bsp;
// HERE /\ -- choose your BSP
// HERE /\ -- choose your BSP
// HERE /\ -- choose your BSP

use defmt::*;
use defmt_rtt as _;
use embedded_hal::digital::OutputPin;
use embedded_hal_0_2::adc::OneShot;
use panic_halt as _;
//use panic_probe as _;

use bsp::entry;
use bsp::hal::{
    adc::{Adc, AdcPin},
    clocks::{init_clocks_and_plls, Clock},
    fugit::RateExtU32,
    gpio, pac,
    pio::PIOExt,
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
    uart.write_full_blocking(b"ADC example\r\n");

    // ADC setup
    // pins.gp26 -> external voltage divider measuring battery voltage
    // pins.gp28 -> amplifier output measuring current (after sense resistor)
    // To test on hardware: connect a multimeter to the ADC pin and compare readings.
    // Adjust VOLTDIV_R1/R2 and R_SENSE constants below to match your circuit.
    let mut adc = Adc::new(pac.ADC, &mut pac.RESETS);
    let mut adc_battvolt = AdcPin::new(pins.gp26.into_floating_input()).unwrap();
    let mut adc_battamp = AdcPin::new(pins.gp28.into_floating_input()).unwrap();

    let (mut pio, sm0, _, _, _) = pac.PIO0.split(&mut pac.RESETS);
    let mut ws = Ws2812::new(
        // The onboard NeoPixel is attached to GPIO pin #16 on the Waveshare RP2040-Zero.
        pins.neopixel.into_function(),
        &mut pio,
        sm0,
        clocks.peripheral_clock.freq(),
        timer.count_down(),
    );

    //let mut led_pin = pins.led.into_push_pull_output();
    let mut relay_pin = pins.gp29.into_push_pull_output();
    relay_pin.set_high().unwrap();

    const VOLTDIV_R2: f32 = 10_000.0; // 10k ohm resistor
    const VOLTDIV_R1: f32 = 22_000.0; // 22k ohm resistor
    const VOLTGAIN: f32 = (VOLTDIV_R1 + VOLTDIV_R2) / VOLTDIV_R2;
    const AMPGAIN: f32 = (VOLTDIV_R1 + VOLTDIV_R2) / VOLTDIV_R2;

    // ADC on RP2040 is 12-bit (0..=4095) and reference is VREF ~ 3.3V
    const ADC_MAX: f32 = 4095.0;
    const VREF: f32 = 3.3;

    ws.write(brightness(once(RGB8 { r: 0, g: 128, b: 0 }), 200))
        .unwrap();

    loop {
        // Read raw ADC values (12-bit, 0..=4095) from the two pins
        let volt_reading: u16 = adc.read(&mut adc_battvolt).unwrap();
        let amp_reading: u16 = adc.read(&mut adc_battamp).unwrap();

        // Convert raw ADC to voltage at the ADC pin
        let volt_at_pin: f32 = (volt_reading as f32) * VREF / ADC_MAX;
        let volt_at_pin = if volt_at_pin < 0.05 { 0.0 } else { volt_at_pin };

        // Convert raw ADC to voltage at the ADC pin
        let amp_at_pin: f32 = ((amp_reading as f32) * VREF / ADC_MAX) * 2.5;
        let amp_at_pin = if amp_at_pin < 0.05 { 0.0 } else { amp_at_pin };
        writeln!(uart, "Raw ADC: Volt: {volt_reading} Amp: {amp_reading}\r\n").unwrap();

        // Compensate for voltage divider to get battery voltage
        let batt_voltage: f32 = volt_at_pin * VOLTGAIN;

        let batt_current: f32 = (amp_at_pin - 1.6329) * 0.01176;
        //let batt_current: f32 = amp_at_pin * AMPGAIN;
        if batt_voltage > 6.6 {
            relay_pin.set_low().unwrap();
        } else {
            relay_pin.set_high().unwrap();
        }

        let color = voltage_to_rgb(batt_voltage);
        ws.write(brightness(once(color), 100)).unwrap();

        writeln!(
            uart,
            "ADC readings: Volt: {batt_voltage:.5}V Amp: {batt_current:.5}A\r\n"
        )
        .unwrap();

        delay.delay_ms(500);
    }
}

fn voltage_to_rgb(voltage: f32) -> RGB8 {
    if voltage >= 8.4 {
        // Max voltage → Green
        RGB8 { r: 0, g: 255, b: 0 }
    } else if voltage >= 6.0 {
        // Map from 6 V → 8.4 V to Red→Green gradient
        // We'll do linear interpolation
        let ratio = (voltage - 6.0) / (8.4 - 6.0); // 0 at 6V, 1 at 8.4V
        let r = ((1.0 - ratio) * 255.0) as u8;
        let g = (ratio * 255.0) as u8;
        RGB8 { r, g, b: 0 }
    } else {
        // Below 6V → weird error color
        RGB8 {
            r: 255,
            g: 0,
            b: 128,
        } // pinkish/purple
    }
}
// End of file
