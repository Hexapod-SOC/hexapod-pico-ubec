use core::fmt::Write;

use embedded_hal::digital::OutputPin;
use embedded_hal::pwm::SetDutyCycle;
use smart_leds::{brightness, SmartLedsWrite, RGB8};

use crate::buzzer::beep;
use crate::config;
use crate::led::voltage_to_rgb;
use crate::relay::set_relay_enabled;
use crate::state::PowerState;

pub fn handle_battery_voltage<U, R1, R2, W, C, D>(
    batt_voltage: f32,
    state: &mut PowerState,
    relay_servos_pin: &mut R1,
    relay_all_pin: &mut R2,
    ws: &mut W,
    uart: &mut U,
    buzzer_channel: &mut C,
    delay: &mut D,
) where
    U: Write,
    R1: OutputPin,
    R2: OutputPin,
    W: SmartLedsWrite<Color = RGB8>,
    C: SetDutyCycle,
    D: embedded_hal_0_2::blocking::delay::DelayMs<u32>,
{
    if batt_voltage < config::SERVO_DISABLE_VOLTAGE
        && batt_voltage >= 0.5
        && !state.servos_permanently_disabled
    {
        state.servos_permanently_disabled = true;
        set_relay_enabled(
            relay_servos_pin,
            false,
            config::SERVO_RELAY_ACTIVE_HIGH,
        );
        let _ = ws.write(brightness(
            core::iter::once(RGB8 { r: 255, g: 0, b: 0 }),
            100,
        ));
        let _ = writeln!(
            uart,
            "CRITICAL:SERVOS_DISABLED_PERMANENT:{:.3}\r\n",
            batt_voltage
        );
        // Alert beep: 2 long beeps at 1kHz
        // for _ in 0..2 {
        //     beep(buzzer_channel, delay, 1000, 500);
        // }
    }

    if batt_voltage < config::ALL_SHUTDOWN_VOLTAGE
        && batt_voltage >= 0.5
        && !state.all_shutdown_triggered
    {
        state.all_shutdown_triggered = true;
        set_relay_enabled(relay_all_pin, false, config::ALL_RELAY_ACTIVE_HIGH);
        let _ = ws.write(brightness(
            core::iter::once(RGB8 {
                r: 128,
                g: 0,
                b: 128,
            }),
            100,
        ));
        let _ = writeln!(uart, "CRITICAL:PI_SHUTDOWN:{:.3}\r\n", batt_voltage);
        // Alert beep: 3 long beeps at 800Hz
        // for _ in 0..3 {
        //     beep(buzzer_channel, delay, 800, 600);
        // }
    }

    if batt_voltage < config::LIPO_CRITICAL_VOLTAGE && batt_voltage >= 0.5 {
        set_relay_enabled(
            relay_servos_pin,
            false,
            config::SERVO_RELAY_ACTIVE_HIGH,
        );
        set_relay_enabled(relay_all_pin, false, config::ALL_RELAY_ACTIVE_HIGH);
        let _ = ws.write(brightness(
            core::iter::once(RGB8 { r: 255, g: 0, b: 0 }),
            100,
        ));
        let _ = writeln!(
            uart,
            "CRITICAL:VOLTAGE_LOW:{:.3}:{:.1}\r\n",
            batt_voltage,
            config::LIPO_CRITICAL_VOLTAGE
        );
        // Critical alert beep: 5 rapid beeps at 2.5kHz
        // for _ in 0..5 {
        //     beep(buzzer_channel, delay, 2500, 150);
        // }
        state.warning_clear();
    }

    if batt_voltage >= config::LIPO_CRITICAL_VOLTAGE
        && batt_voltage <= config::LIPO_LOW_VOLTAGE
        && batt_voltage >= 0.5
    {
        if !state.warning_active {
            state.warning_start();
            let _ = writeln!(
                uart,
                "WARNING:LOW_BATTERY_START:{:.3}:{}\r\n",
                batt_voltage,
                config::WARNING_TIME_SEC
            );
        }

        let warning_tick = state.warning_tick(
            config::LOOP_DELAY_MS,
            config::WARNING_COUNTDOWN_STEP_ITER,
            config::WARNING_ITERATIONS,
        );

        if let Some(remaining_sec) = warning_tick.countdown_update {
            let _ = writeln!(
                uart,
                "WARNING:LOW_BATTERY_COUNTDOWN:{:.3}:{}\r\n",
                batt_voltage, remaining_sec
            );
        }

        if warning_tick.expired {
            set_relay_enabled(
                relay_servos_pin,
                false,
                config::SERVO_RELAY_ACTIVE_HIGH,
            );
            let _ = ws.write(brightness(
                core::iter::once(RGB8 { r: 255, g: 0, b: 0 }),
                100,
            ));
            let _ = writeln!(uart, "CRITICAL:LOW_VOLTAGE_TIMEOUT:{:.3}\r\n", batt_voltage);
            for _ in 0..4 {
                beep(buzzer_channel, delay, 1500, 300);
            }
        }

        let color = if (state.low_voltage_counter / 2) % 2 == 0 {
            RGB8 {
                r: 255,
                g: 128,
                b: 0,
            }
        } else {
            RGB8 { r: 255, g: 0, b: 0 }
        };
        let _ = ws.write(brightness(core::iter::once(color), 100));
    } else {
        state.warning_clear();

        if state.servos_permanently_disabled || !state.servos_enabled_by_command {
            set_relay_enabled(
                relay_servos_pin,
                false,
                config::SERVO_RELAY_ACTIVE_HIGH,
            );
        } else {
            set_relay_enabled(
                relay_servos_pin,
                true,
                config::SERVO_RELAY_ACTIVE_HIGH,
            );
        }

        if state.all_shutdown_triggered {
            set_relay_enabled(relay_all_pin, false, config::ALL_RELAY_ACTIVE_HIGH);
        }

        if state.shutdown_active {
            let color = if (state.shutdown_counter() / 2) % 2 == 0 {
                RGB8 { r: 0, g: 0, b: 255 }
            } else {
                RGB8 {
                    r: 0,
                    g: 128,
                    b: 255,
                }
            };
            let _ = ws.write(brightness(core::iter::once(color), 100));
        } else {
            let color = voltage_to_rgb(batt_voltage);
            let _ = ws.write(brightness(core::iter::once(color), 100));
        }
    }
}

pub fn handle_adc_failure<U, R1, R2, W>(
    failed_read_count: u32,
    relay_servos_pin: &mut R1,
    relay_all_pin: &mut R2,
    ws: &mut W,
    uart: &mut U,
) where
    U: Write,
    R1: OutputPin,
    R2: OutputPin,
    W: SmartLedsWrite<Color = RGB8>,
{
    if failed_read_count < config::MAX_FAILED_READS {
        return;
    }

    set_relay_enabled(
        relay_servos_pin,
        false,
        config::SERVO_RELAY_ACTIVE_HIGH,
    );
    set_relay_enabled(relay_all_pin, false, config::ALL_RELAY_ACTIVE_HIGH);
    let _ = ws.write(brightness(
        core::iter::once(RGB8 { r: 255, g: 0, b: 0 }),
        100,
    ));
    let _ = writeln!(uart, "ERROR:ADC_TIMEOUT:{}\r\n", failed_read_count);
}
