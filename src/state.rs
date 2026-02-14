pub struct PowerState {
    pub failed_read_count: u32,
    pub low_voltage_counter: u32,
    pub warning_active: bool,
    pub servos_permanently_disabled: bool,
    pub all_shutdown_triggered: bool,
    pub servos_enabled_by_command: bool,
    pub shutdown_active: bool,
    shutdown_counter: u32,
    shutdown_iterations: u32,
    pi_shutdown_sent: bool,
}

pub struct ShutdownTick {
    pub countdown_update: Option<u32>,
    pub expired: bool,
}

pub struct WarningTick {
    pub countdown_update: Option<u32>,
    pub expired: bool,
}

impl PowerState {
    pub const fn new() -> Self {
        Self {
            failed_read_count: 0,
            low_voltage_counter: 0,
            warning_active: false,
            servos_permanently_disabled: false,
            all_shutdown_triggered: false,
            servos_enabled_by_command: false,
            shutdown_active: false,
            shutdown_counter: 0,
            shutdown_iterations: 0,
            pi_shutdown_sent: false,
        }
    }

    pub fn mark_pi_shutdown_sent(&mut self) -> bool {
        if self.pi_shutdown_sent {
            false
        } else {
            self.pi_shutdown_sent = true;
            true
        }
    }

    pub fn schedule_shutdown(&mut self, delay_sec: u32, loop_delay_ms: u32) {
        self.shutdown_active = true;
        self.shutdown_counter = 0;
        self.shutdown_iterations = (delay_sec * 1000) / loop_delay_ms;
    }

    pub fn clear_shutdown(&mut self) {
        self.shutdown_active = false;
        self.shutdown_counter = 0;
        self.shutdown_iterations = 0;
    }

    pub fn shutdown_tick(&mut self, loop_delay_ms: u32, update_every: u32) -> ShutdownTick {
        self.shutdown_counter = self.shutdown_counter.saturating_add(1);

        let mut countdown_update = None;
        if update_every > 0 && self.shutdown_counter % update_every == 0 {
            let remaining_ms = self
                .shutdown_iterations
                .saturating_sub(self.shutdown_counter)
                .saturating_mul(loop_delay_ms);
            countdown_update = Some(remaining_ms / 1000);
        }

        let expired = self.shutdown_counter >= self.shutdown_iterations;
        ShutdownTick {
            countdown_update,
            expired,
        }
    }

    pub fn shutdown_counter(&self) -> u32 {
        self.shutdown_counter
    }

    pub fn warning_start(&mut self) {
        self.warning_active = true;
        self.low_voltage_counter = 0;
    }

    pub fn warning_clear(&mut self) {
        self.warning_active = false;
        self.low_voltage_counter = 0;
    }

    pub fn warning_tick(
        &mut self,
        loop_delay_ms: u32,
        update_every: u32,
        warning_iterations: u32,
    ) -> WarningTick {
        self.low_voltage_counter = self.low_voltage_counter.saturating_add(1);

        let mut countdown_update = None;
        if update_every > 0 && self.low_voltage_counter % update_every == 0 {
            let remaining_ms = warning_iterations
                .saturating_sub(self.low_voltage_counter)
                .saturating_mul(loop_delay_ms);
            countdown_update = Some(remaining_ms / 1000);
        }

        let expired = self.low_voltage_counter >= warning_iterations;
        WarningTick {
            countdown_update,
            expired,
        }
    }

    pub fn record_read_success(&mut self) {
        self.failed_read_count = 0;
    }

    pub fn record_read_failure(&mut self) -> u32 {
        self.failed_read_count = self.failed_read_count.saturating_add(1);
        self.failed_read_count
    }
}
