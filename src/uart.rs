use core::fmt::Write;

use embedded_hal::digital::OutputPin;
use embedded_hal_0_2::serial::Read;
use smart_leds::{brightness, SmartLedsWrite, RGB8};

use crate::commands::{Command, CommandParser};
use crate::config;
use crate::relay::set_relay_enabled;
use crate::state::PowerState;

pub fn process_uart_commands<U>(uart: &mut U, state: &mut PowerState, parser: &mut CommandParser)
where
    U: Read<u8> + Write,
{
    while let Ok(byte) = uart.read() {
        if let Some(command) = parser.push(byte) {
            match command {
                Command::Shutdown(delay_sec) => {
                    if delay_sec > 0 {
                        state.schedule_shutdown(delay_sec, config::LOOP_DELAY_MS);
                        let _ = writeln!(uart, "CMD:SHUTDOWN_SCHEDULED:{}\r\n", delay_sec);
                    }
                }
                Command::EnableServos => {
                    if !state.servos_permanently_disabled {
                        state.servos_enabled_by_command = true;
                        let _ = writeln!(uart, "CMD:SERVOS_ENABLED\r\n");
                    } else {
                        let _ = writeln!(uart, "CMD:SERVOS_ENABLE_REJECTED:PERMANENT_DISABLE\r\n");
                    }
                }
                Command::DisableServos => {
                    state.servos_enabled_by_command = false;
                    let _ = writeln!(uart, "CMD:SERVOS_DISABLED\r\n");
                }
            }
        }
    }
}

pub fn handle_shutdown_countdown<U, R, W>(
    uart: &mut U,
    state: &mut PowerState,
    relay_servos_pin: &mut R,
    ws: &mut W,
) where
    U: Write,
    R: OutputPin,
    W: SmartLedsWrite<Color = RGB8>,
{
    if !state.shutdown_active {
        return;
    }

    let tick = state.shutdown_tick(config::LOOP_DELAY_MS, config::SHUTDOWN_COUNTDOWN_STEP_ITER);

    if let Some(remaining_sec) = tick.countdown_update {
        let _ = writeln!(uart, "CMD:SHUTDOWN_COUNTDOWN:{}\r\n", remaining_sec);
    }

    if tick.expired {
        set_relay_enabled(
            relay_servos_pin,
            false,
            config::SERVO_RELAY_ACTIVE_HIGH,
        );
        let _ = ws.write(brightness(
            core::iter::once(RGB8 { r: 0, g: 0, b: 255 }),
            100,
        ));
        let _ = writeln!(uart, "CMD:SHUTDOWN_EXECUTED\r\n");
        state.clear_shutdown();
    }
}
