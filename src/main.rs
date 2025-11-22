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
use embedded_hal_0_2::adc::{Channel, OneShot};
use embedded_hal_0_2::serial::Read;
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
    uart.write_full_blocking(b"START\r\n");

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
    let mut relay_servos_pin = pins.gp6.into_push_pull_output();
    let mut relay_pi_pin = pins.gp7.into_push_pull_output();

    relay_servos_pin.set_high().unwrap();
    relay_pi_pin.set_high().unwrap();

    ws.write(brightness(once(RGB8 { r: 0, g: 128, b: 0 }), 200))
        .unwrap();

    // Track consecutive read failures for 1 minute timeout
    // 60 seconds / 0.25s delay = 240 iterations
    const LOOP_DELAY: u32 = 250;
    const MAX_FAILED_READS: u32 = 240; //60 / LOOP_DELAY;
    let mut failed_read_count: u32 = 0;

    // LiPo battery protection settings (2S LiPo: 6.0-8.4V range)
    const LIPO_LOW_VOLTAGE: f32 = 6.4; // Warning threshold (3.2V per cell)
    const LIPO_CRITICAL_VOLTAGE: f32 = 6.0; // Critical cutoff (3.0V per cell)
    const WARNING_TIME_SEC: u32 = 30; // Countdown time in seconds
    const WARNING_ITERATIONS: u32 = (WARNING_TIME_SEC * 1000) / LOOP_DELAY;

    let mut low_voltage_counter: u32 = 0;
    let mut warning_active = false;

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

        let volt_at_pin = read_adc_voltage_avrg(&mut adc, &mut adc_battvolt, 10);
        let amp_at_pin = read_adc_voltage_avrg(&mut adc, &mut adc_battamp, 10);

        if let (Some(v_pin), Some(a_pin)) = (volt_at_pin, amp_at_pin) {
            // Successfully read ADC values, reset failure counter
            failed_read_count = 0;

            // Apply voltage divider calculations to get actual battery voltage and current
            // Following Arduino example principle: ADC reading → voltage divider correction
            let batt_voltage = compute_batt_voltage(v_pin);
            let batt_current = compute_batt_current(a_pin);

            // CRITICAL: Check for voltage below 6V - immediate disconnect, no waiting!
            if batt_voltage < LIPO_CRITICAL_VOLTAGE && batt_voltage >= 0.5 {
                relay_servos_pin.set_low().ok();
                let _ = ws.write(brightness(once(RGB8 { r: 255, g: 0, b: 0 }), 100));
                let _ = writeln!(
                    uart,
                    "CRITICAL:VOLTAGE_LOW:{:.3}:{:.1}\r\n",
                    batt_voltage, LIPO_CRITICAL_VOLTAGE
                );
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
                /*                 if warning_active {
                    warning_active = false;
                    low_voltage_counter = 0;
                    let _ = writeln!(uart, "INFO:VOLTAGE_RECOVERED:{:.3}\r\n", batt_voltage);
                } */

                // Normal operation - original relay logic
                if batt_voltage > 6.6 {
                    relay_servos_pin.set_low().ok();
                } else {
                    relay_servos_pin.set_high().ok();
                }

                // Show shutdown LED if shutdown is active, otherwise show voltage color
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
                batt_voltage, batt_current
            );
        } else {
            // Failed to read ADC values
            failed_read_count += 1;

            if failed_read_count >= MAX_FAILED_READS {
                // More than 1 minute of failed reads, disconnect relay
                relay_servos_pin.set_low().ok();
                let _ = ws.write(brightness(once(RGB8 { r: 255, g: 0, b: 0 }), 100));
                let _ = writeln!(uart, "ERROR:ADC_TIMEOUT:{}\r\n", failed_read_count);
            }
        }

        delay.delay_ms(LOOP_DELAY);
    }
}

fn read_adc_voltage<T: Channel<Adc, ID = u8>>(adc: &mut Adc, pin: &mut T) -> Option<f32> {
    const ADC_MAX: f32 = 4095.0; // 12-bit ADC (0-4095)
    const VREF: f32 = 3.3; // RP2040 ADC reference voltage

    // explicitly specify the OneShot trait type params
    match <Adc as OneShot<Adc, u16, T>>::read(adc, pin) {
        Ok(raw) => {
            // Calculate voltage at ADC pin using voltage divider principle
            // Similar to Arduino example: temp = val/4.092
            // ADC resolution: VREF/ADC_MAX = 3.3/4095 ≈ 0.000806V per step
            let v = (raw as f32) * VREF / ADC_MAX;
            Some(if v < 0.05 { 0.0 } else { v })
        }
        Err(_) => None,
    }
}

fn read_adc_voltage_avrg<T: Channel<Adc, ID = u8>>(
    adc: &mut Adc,
    pin: &mut T,
    samples: usize,
) -> Option<f32> {
    let mut total = 0.0;
    for _ in 0..samples {
        if let Some(voltage) = read_adc_voltage(adc, pin) {
            total += voltage;
        }
    }
    Some(total / samples as f32)
}

fn compute_batt_voltage(v_pin: f32) -> f32 {
    // Voltage divider calculation for RP2040 Pico (3.3V, 12-bit ADC)
    // Based on Arduino voltage divider module principle with 5x reduction
    // Vin = Vout × 5 (standard voltage divider module)
    //
    // For 3.3V system: max detectable voltage = 3.3V × 5 = 16.5V
    // ADC resolution: 3.3V / 4095 = 0.000806V per step
    // Voltage detection resolution: 0.000806V × 5 = 0.00403V

    const VOLTGAIN: f32 = 5.0; // Standard 5x voltage divider module
    const OFFSET: f32 = 0.0; // Calibration offset (adjust if needed)

    // Convert ADC voltage to actual battery voltage
    (v_pin * VOLTGAIN) + OFFSET
}

fn compute_batt_current(a_pin: f32) -> f32 {
    // Current sensing voltage divider calculation for RP2040 Pico
    // Using standard 5x voltage divider module (same as voltage measurement)
    // The amplifier output voltage is proportional to current through sense resistor

    const VOLTGAIN: f32 = 5.0; // Standard 5x voltage divider module

    // ADC voltage resolution with divider: 0.000806V × 5 = 0.00403V per step
    // Restore the actual voltage at the amplifier output
    let amplifier_voltage = a_pin * VOLTGAIN;

    // Convert amplifier voltage to current using calibrated linear equation
    // Current (A) = slope × voltage + offset
    // TODO: Calibrate these values with actual current measurements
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
