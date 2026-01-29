#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Command {
    Shutdown(u32),
    EnableServos,
    DisableServos,
}

pub struct CommandParser {
    buffer: [u8; 64],
    index: usize,
}

impl CommandParser {
    pub const fn new() -> Self {
        Self {
            buffer: [0; 64],
            index: 0,
        }
    }

    pub fn push(&mut self, byte: u8) -> Option<Command> {
        if byte == b'\n' || byte == b'\r' {
            if self.index == 0 {
                return None;
            }
            let command = parse_command(&self.buffer[..self.index]);
            self.reset();
            return command;
        }

        if self.index < self.buffer.len() {
            self.buffer[self.index] = byte;
            self.index += 1;
        } else {
            self.reset();
        }

        None
    }

    fn reset(&mut self) {
        self.buffer = [0; 64];
        self.index = 0;
    }
}

fn parse_command(buffer: &[u8]) -> Option<Command> {
    let s = core::str::from_utf8(buffer).ok()?;
    let s = s.trim();

    if let Some(cmd) = parse_enable_command(s) {
        return Some(cmd);
    }

    parse_shutdown_command(s)
}

fn parse_shutdown_command(s: &str) -> Option<Command> {
    let mut parts = s.split(':');
    let cmd = parts.next()?;

    if cmd == "SHUTDOWN" {
        let delay_str = parts.next()?;
        let delay_sec = parse_u32(delay_str)?;
        return Some(Command::Shutdown(delay_sec));
    }

    None
}

fn parse_enable_command(s: &str) -> Option<Command> {
    if let Some(cmd) = s.strip_prefix("CMD:") {
        if cmd == "ENABLE_SERVOS" {
            return Some(Command::EnableServos);
        }
        if cmd == "DISABLE_SERVOS" {
            return Some(Command::DisableServos);
        }
    }

    None
}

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
