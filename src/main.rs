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
use embedded_hal::pwm::SetDutyCycle;
use embedded_hal_0_2::serial::Read;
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

// Beep function for buzzer alerts
fn beep<D, C>(channel: &mut C, delay: &mut D, frequency: u32, duration_ms: u32)
where
    D: embedded_hal_0_2::blocking::delay::DelayMs<u32>,
    C: embedded_hal::pwm::SetDutyCycle,
{
    // Calculate PWM top value for desired frequency
    // System clock is 125 MHz, PWM is phase-correct (divides by 2)
    // Top value = (125_000_000 / (2 * frequency)) - 1
    let top = (125_000_000 / (2 * frequency)).saturating_sub(1) as u16;

    // Set 50% duty cycle for audible tone
    let duty = top / 2;

    // Turn on buzzer with PWM
    let _ = channel.set_duty_cycle(duty);
    delay.delay_ms(duration_ms);

    // CRITICAL: Ensure buzzer is completely OFF to prevent overheating
    let _ = channel.set_duty_cycle(0);
    delay.delay_ms(100); // Short pause between beeps
}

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
    relay_servos_pin.set_low().unwrap(); // Servos OFF until enabled via UART
    relay_all_pin.set_high().unwrap(); // Pi ON for boot

    ws.write(brightness(once(RGB8 { r: 0, g: 128, b: 0 }), 200))
        .unwrap();

    uart.write_full_blocking(b"INFO:SERVOS_DISABLED_WAITING_CMD\r\n");

    // Startup beep sequence - 3 short beeps
    // for _ in 0..3 {
    //     beep(buzzer_channel, &mut delay, 2000, 100);
    // }

    // Track consecutive read failures for 1 minute timeout
    // 60 seconds / 0.25s delay = 240 iterations
    const LOOP_DELAY: u32 = 250;
    const MAX_FAILED_READS: u32 = 240; //60 / LOOP_DELAY;
    let mut failed_read_count: u32 = 0;

    // LiPo battery protection settings (2S LiPo: 6.0-8.4V range)
    const SERVO_DISABLE_VOLTAGE: f32 = 6.6; // Below this, servos permanently disabled
    const ALL_SHUTDOWN_VOLTAGE: f32 = 6.3; // Below this, Pi is shut down (which cuts Pico power)
    const LIPO_LOW_VOLTAGE: f32 = 6.4; // Warning threshold (3.2V per cell)
    const LIPO_CRITICAL_VOLTAGE: f32 = 6.0; // Critical cutoff (3.0V per cell)
    const WARNING_TIME_SEC: u32 = 30; // Countdown time in seconds
    const WARNING_ITERATIONS: u32 = (WARNING_TIME_SEC * 1000) / LOOP_DELAY;

    let mut low_voltage_counter: u32 = 0;
    let mut warning_active = false;

    // Permanent shutdown states
    let mut servos_permanently_disabled = false;
    let mut all_shutdown_triggered = false;

    // Servo enable control - servos stay OFF until Pi explicitly enables them
    let mut servos_enabled_by_command = false;

    // Shutdown command state
    let mut shutdown_active = false;
    let mut shutdown_counter: u32 = 0;
    let mut shutdown_iterations: u32 = 0;

    // Buffer for UART command parsing
    let mut uart_buffer: [u8; 64] = [0; 64];
    let mut uart_index: usize = 0;

    loop {
        // Check for UART commands (non-blocking)
        while let Ok(byte) = uart.read() {
            if byte == b'\n' || byte == b'\r' {
                if uart_index > 0 {
                    // Parse the command
                    if let Some((cmd, delay_sec)) =
                        parse_shutdown_command(&uart_buffer[..uart_index])
                    {
                        if cmd == "SHUTDOWN" && delay_sec > 0 {
                            shutdown_active = true;
                            shutdown_counter = 0;
                            shutdown_iterations = (delay_sec * 1000) / LOOP_DELAY;
                            let _ = writeln!(uart, "CMD:SHUTDOWN_SCHEDULED:{}\r\n", delay_sec);
                        }
                    }

                    // Check for ENABLE_SERVOS command
                    if let Some(cmd) = parse_enable_command(&uart_buffer[..uart_index]) {
                        if cmd == "ENABLE_SERVOS" {
                            if !servos_permanently_disabled {
                                servos_enabled_by_command = true;
                                let _ = writeln!(uart, "CMD:SERVOS_ENABLED\r\n");
                            } else {
                                // Cannot enable servos - permanently disabled due to low voltage
                                let _ = writeln!(
                                    uart,
                                    "CMD:SERVOS_ENABLE_REJECTED:PERMANENT_DISABLE\r\n"
                                );
                            }
                        } else if cmd == "DISABLE_SERVOS" {
                            servos_enabled_by_command = false;
                            let _ = writeln!(uart, "CMD:SERVOS_DISABLED\r\n");
                        }
                    }

                    uart_index = 0;
                    uart_buffer = [0; 64];
                }
            } else if uart_index < uart_buffer.len() {
                uart_buffer[uart_index] = byte;
                uart_index += 1;
            }
        }

        // Handle shutdown countdown if active
        if shutdown_active {
            shutdown_counter += 1;

            // Send periodic countdown updates every 5 seconds (20 iterations)
            if shutdown_counter % 20 == 0 {
                let remaining_sec = ((shutdown_iterations - shutdown_counter) * LOOP_DELAY) / 1000;
                let _ = writeln!(uart, "CMD:SHUTDOWN_COUNTDOWN:{}\r\n", remaining_sec);
            }

            // Time's up - disconnect relay
            if shutdown_counter >= shutdown_iterations {
                relay_servos_pin.set_low().ok();
                let _ = ws.write(brightness(once(RGB8 { r: 0, g: 0, b: 255 }), 100));
                let _ = writeln!(uart, "CMD:SHUTDOWN_EXECUTED\r\n");
                shutdown_active = false;
                shutdown_counter = 0;
            }
        }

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
            failed_read_count = 0;

            // Apply voltage divider calculations to get actual battery voltage and current
            // ADS1115 gives us 16-bit precision with ±4.096V range
            // Resolution: 0.000125V per step (much better than internal 12-bit ADC)
            let batt_voltage = compute_batt_voltage(v_pin);
            let batt_current = compute_batt_current(a_pin);

            // NEW LOGIC: Permanent servo disable below 6.6V
            if batt_voltage < SERVO_DISABLE_VOLTAGE
                && batt_voltage >= 0.5
                && !servos_permanently_disabled
            {
                servos_permanently_disabled = true;
                relay_servos_pin.set_low().ok();
                let _ = ws.write(brightness(once(RGB8 { r: 255, g: 0, b: 0 }), 100));
                let _ = writeln!(
                    uart,
                    "CRITICAL:SERVOS_DISABLED_PERMANENT:{:.3}\r\n",
                    batt_voltage
                );
                // Alert beep: 2 long beeps at 1kHz
                // for _ in 0..2 {
                //     beep(buzzer_channel, &mut delay, 1000, 500);
                // }
            }

            // NEW LOGIC: Pi shutdown below 6.3V (this will cut Pico power)
            if batt_voltage < ALL_SHUTDOWN_VOLTAGE && batt_voltage >= 0.5 && !all_shutdown_triggered
            {
                all_shutdown_triggered = true;
                relay_all_pin.set_low().ok(); // Cut Pi power, which will also cut Pico
                let _ = ws.write(brightness(
                    once(RGB8 {
                        r: 128,
                        g: 0,
                        b: 128,
                    }),
                    100,
                ));
                let _ = writeln!(uart, "CRITICAL:PI_SHUTDOWN:{:.3}\r\n", batt_voltage);
                // Alert beep: 3 long beeps at 800Hz
                // for _ in 0..3 {
                //     beep(buzzer_channel, &mut delay, 800, 600);
                // }
            }

            // CRITICAL: Check for voltage below 6V - immediate disconnect, no waiting!
            if batt_voltage < LIPO_CRITICAL_VOLTAGE && batt_voltage >= 0.5 {
                relay_servos_pin.set_low().ok();
                relay_all_pin.set_low().ok();
                let _ = ws.write(brightness(once(RGB8 { r: 255, g: 0, b: 0 }), 100));
                let _ = writeln!(
                    uart,
                    "CRITICAL:VOLTAGE_LOW:{:.3}:{:.1}\r\n",
                    batt_voltage, LIPO_CRITICAL_VOLTAGE
                );
                // Critical alert beep: 5 rapid beeps at 2.5kHz
                // for _ in 0..5 {
                //     beep(buzzer_channel, &mut delay, 2500, 150);
                // }
                warning_active = false;
                low_voltage_counter = 0;
            }

            // Check for low voltage warning - start countdown (only if above critical)
            if batt_voltage >= LIPO_CRITICAL_VOLTAGE
                && batt_voltage <= LIPO_LOW_VOLTAGE
                && batt_voltage >= 0.5
            {
                if !warning_active {
                    warning_active = true;
                    low_voltage_counter = 0;
                    let _ = writeln!(
                        uart,
                        "WARNING:LOW_BATTERY_START:{:.3}:{}\r\n",
                        batt_voltage, WARNING_TIME_SEC
                    );
                }

                low_voltage_counter += 1;

                // Send periodic countdown updates every 5 seconds (20 iterations)
                if low_voltage_counter % 20 == 0 && batt_voltage >= 0.5 {
                    let remaining_sec =
                        WARNING_TIME_SEC - (low_voltage_counter * LOOP_DELAY / 1000);
                    let _ = writeln!(
                        uart,
                        "WARNING:LOW_BATTERY_COUNTDOWN:{:.3}:{}\r\n",
                        batt_voltage, remaining_sec
                    );
                }

                // Time's up - disconnect relay
                if low_voltage_counter >= WARNING_ITERATIONS {
                    relay_servos_pin.set_low().ok();
                    let _ = ws.write(brightness(once(RGB8 { r: 255, g: 0, b: 0 }), 100));
                    let _ = writeln!(uart, "CRITICAL:LOW_VOLTAGE_TIMEOUT:{:.3}\r\n", batt_voltage);
                    // Timeout alert beep: 4 medium beeps at 1.5kHz
                    for _ in 0..4 {
                        beep(buzzer_channel, &mut delay, 1500, 300);
                    }
                }

                // Flash LED during warning
                let color = if (low_voltage_counter / 2) % 2 == 0 {
                    RGB8 {
                        r: 255,
                        g: 128,
                        b: 0,
                    } // Orange
                } else {
                    RGB8 { r: 255, g: 0, b: 0 } // Red
                };
                let _ = ws.write(brightness(core::iter::once(color), 100));
            }
            // Voltage recovered above warning threshold
            else {
                // Normal operation relay logic
                // Servo relay control with multiple conditions:
                // 1. Must be explicitly enabled via UART command
                // 2. Must not be permanently disabled due to low voltage
                if servos_permanently_disabled || !servos_enabled_by_command {
                    relay_servos_pin.set_low().ok(); // Keep servos OFF
                } else {
                    relay_servos_pin.set_high().ok(); // Enable servos (all conditions met)
                }

                if all_shutdown_triggered {
                    relay_all_pin.set_low().ok(); // Keep Pi off once triggered
                } // Show shutdown LED if shutdown is active, otherwise show voltage color
                if shutdown_active {
                    let color = if (shutdown_counter / 2) % 2 == 0 {
                        RGB8 { r: 0, g: 0, b: 255 } // Blue
                    } else {
                        RGB8 {
                            r: 0,
                            g: 128,
                            b: 255,
                        } // Cyan
                    };
                    let _ = ws.write(brightness(core::iter::once(color), 100));
                } else {
                    let color = voltage_to_rgb(batt_voltage);
                    let _ = ws.write(brightness(core::iter::once(color), 100));
                }
            }

            let _ = writeln!(
                uart,
                "DATA:VOLTAGE:{:.3}\r\nDATA:CURRENT:{:.3}\r\n",
                batt_voltage, 0 /*batt_current*/
            );
        } else {
            // Failed to read ADC values
            failed_read_count += 1;

            if failed_read_count >= MAX_FAILED_READS {
                // More than 1 minute of failed reads, disconnect everything for safety
                relay_servos_pin.set_low().ok();
                relay_all_pin.set_low().ok();
                let _ = ws.write(brightness(once(RGB8 { r: 255, g: 0, b: 0 }), 100));
                let _ = writeln!(uart, "ERROR:ADC_TIMEOUT:{}\r\n", failed_read_count);
                // ADC error beep: 6 very short beeps at 3kHz
                // for _ in 0..6 {
                //     beep(buzzer_channel, &mut delay, 3000, 100);
                // }
            }
        }

        delay.delay_ms(LOOP_DELAY);
    }
}

fn read_ads1115_a0<I2C, E, D>(
    adc: &mut Ads1x1x<
        ads1x1x::interface::I2cInterface<I2C>,
        ads1x1x::ic::Ads1115,
        ads1x1x::ic::Resolution16Bit,
        ads1x1x::mode::Continuous,
    >,
    delay: &mut D,
    samples: usize,
) -> Option<f32>
where
    I2C: embedded_hal_0_2::blocking::i2c::Write<Error = E>
        + embedded_hal_0_2::blocking::i2c::WriteRead<Error = E>,
    D: embedded_hal_0_2::blocking::delay::DelayMs<u32>,
{
    // ADS1115: 16-bit ADC with ±4.096V full scale range
    // Resolution: 4.096V / 32768 = 0.000125V per step
    // This is 6.4x better than RP2040's internal 12-bit ADC (0.000806V per step)

    const FSR: f32 = 4.096; // Full Scale Range in volts
    const ADC_MAX: f32 = 32768.0; // 16-bit signed maximum value

    // In Continuous mode: select channel once, then read multiple samples
    // This avoids constantly switching channels which can introduce errors
    if let Err(_) = adc.select_channel(&mut ads1x1x::channel::SingleA0) {
        return None;
    }

    // CRITICAL: Wait after channel switch for ADC to settle
    // At 128 SPS, conversion takes ~8ms
    // Discard first few readings to ensure we're reading from the correct channel
    for _ in 0..3 {
        delay.delay_ms(10); // Wait for conversion
        let _ = adc.read(); // Discard stale data
    }

    // Take multiple readings and average them for better accuracy
    let mut total: f32 = 0.0;
    let mut successful_reads = 0;

    for _ in 0..samples {
        delay.delay_ms(10); // Wait for fresh conversion (~8ms needed at 128 SPS)

        match adc.read() {
            Ok(raw) => {
                let v = (raw as f32) * FSR / ADC_MAX;
                total += v;
                successful_reads += 1;
            }
            Err(_) => {}
        }
    }

    if successful_reads > 0 {
        let avg = total / successful_reads as f32;
        // Filter out noise below 50mV
        Some(if avg.abs() < 0.05 { 0.0 } else { avg })
    } else {
        None
    }
}
fn read_ads1115_a1<I2C, E, D>(
    adc: &mut Ads1x1x<
        ads1x1x::interface::I2cInterface<I2C>,
        ads1x1x::ic::Ads1115,
        ads1x1x::ic::Resolution16Bit,
        ads1x1x::mode::Continuous,
    >,
    delay: &mut D,
    samples: usize,
) -> Option<f32>
where
    I2C: embedded_hal_0_2::blocking::i2c::Write<Error = E>
        + embedded_hal_0_2::blocking::i2c::WriteRead<Error = E>,
    D: embedded_hal_0_2::blocking::delay::DelayMs<u32>,
{
    const FSR: f32 = 4.096;
    const ADC_MAX: f32 = 32768.0;

    // In Continuous mode: select channel once, then read multiple samples
    if let Err(_) = adc.select_channel(&mut ads1x1x::channel::SingleA1) {
        return None;
    }

    // CRITICAL: Wait after channel switch and discard stale readings
    for _ in 0..3 {
        delay.delay_ms(10);
        let _ = adc.read();
    }

    // Take multiple readings and average them for better accuracy
    let mut total: f32 = 0.0;
    let mut successful_reads = 0;

    for _ in 0..samples {
        delay.delay_ms(10); // Wait for fresh conversion

        match adc.read() {
            Ok(raw) => {
                let v = (raw as f32) * FSR / ADC_MAX;
                total += v;
                successful_reads += 1;
            }
            Err(_) => {}
        }
    }

    if successful_reads > 0 {
        let avg = total / successful_reads as f32;
        Some(if avg.abs() < 0.05 { 0.0 } else { avg })
    } else {
        None
    }
}

fn compute_batt_voltage(v_pin: f32) -> f32 {
    // Voltage divider calculation using ADS1115 (16-bit, ±4.096V range)
    // Based on Arduino voltage divider module principle with 5x reduction
    // Vin = Vout × 5 (standard voltage divider module)
    //
    // ADS1115 with ±4.096V range: max detectable voltage = 4.096V × 5 = 20.48V
    // ADC resolution: 4.096V / 32768 = 0.000125V per step
    // Voltage detection resolution: 0.000125V × 5 = 0.000625V (64x better than Arduino!)

    const VOLTGAIN: f32 = 5.0; // Standard 5x voltage divider module
    const OFFSET: f32 = 0.0; // Calibration offset (adjust if needed)

    // Convert ADC voltage to actual battery voltage
    (v_pin * VOLTGAIN) + OFFSET
}

fn compute_batt_current(a_pin: f32) -> f32 {
    // Current sensing voltage divider calculation using ADS1115
    // Using standard 5x voltage divider module (same as voltage measurement)
    // The amplifier output voltage is proportional to current through sense resistor

    const VOLTGAIN: f32 = 5.0; // Standard 5x voltage divider module

    // ADS1115 resolution with divider: 0.000125V × 5 = 0.000625V per step
    // Restore the actual voltage at the amplifier output
    let amplifier_voltage = a_pin * VOLTGAIN;

    // Convert amplifier voltage to current using calibrated linear equation
    // Current (A) = slope × voltage + offset
    // TODO: Recalibrate these values with actual current measurements using ADS1115
    -49.09 * amplifier_voltage + 190.00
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

// Parse shutdown command: "SHUTDOWN:N" where N is seconds
fn parse_shutdown_command(buffer: &[u8]) -> Option<(&str, u32)> {
    // Convert buffer to string
    let s = core::str::from_utf8(buffer).ok()?;
    let s = s.trim();

    // Split by ':'
    let mut parts = s.split(':');
    let cmd = parts.next()?;

    if cmd == "SHUTDOWN" {
        let delay_str = parts.next()?;
        let delay_sec = parse_u32(delay_str)?;
        return Some(("SHUTDOWN", delay_sec));
    }

    None
}

// Parse enable/disable servo commands: "CMD:ENABLE_SERVOS" or "CMD:DISABLE_SERVOS"
fn parse_enable_command(buffer: &[u8]) -> Option<&str> {
    // Convert buffer to string
    let s = core::str::from_utf8(buffer).ok()?;
    let s = s.trim();

    // Check if it starts with "CMD:"
    if s.starts_with("CMD:") {
        let cmd = s.strip_prefix("CMD:")?;
        if cmd == "ENABLE_SERVOS" || cmd == "DISABLE_SERVOS" {
            return Some(cmd);
        }
    }

    None
}

// Simple u32 parser (no_std compatible)
fn parse_u32(s: &str) -> Option<u32> {
    let mut result: u32 = 0;
    for c in s.chars() {
        if let Some(digit) = c.to_digit(10) {
            result = result.checked_mul(10)?.checked_add(digit)?;
        } else {
            return None;
        }
    }
    Some(result)
}
// End of file
