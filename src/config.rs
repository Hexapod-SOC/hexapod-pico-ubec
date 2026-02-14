pub const LOOP_DELAY_MS: u32 = 250;
pub const MAX_FAILED_READS: u32 = 240;

// LiPo battery protection settings (2S LiPo: 6.0-8.4V range)
pub const SERVO_DISABLE_VOLTAGE: f32 = 6.6;
pub const ALL_SHUTDOWN_VOLTAGE: f32 = 6.3;
pub const LIPO_LOW_VOLTAGE: f32 = 6.4;
pub const LIPO_CRITICAL_VOLTAGE: f32 = 6.0;

pub const WARNING_TIME_SEC: u32 = 30;
pub const WARNING_ITERATIONS: u32 = (WARNING_TIME_SEC * 1000) / LOOP_DELAY_MS;

pub const SHUTDOWN_COUNTDOWN_STEP_ITER: u32 = 20;
pub const WARNING_COUNTDOWN_STEP_ITER: u32 = 20;

// Temporary test override: set to Some(8.0) to force voltage reading
pub const FORCE_BATT_VOLTAGE: Option<f32> = None; //Some(8.0);

// Relay polarity configuration
// true = active-high, false = active-low
pub const SERVO_RELAY_ACTIVE_HIGH: bool = true;
pub const ALL_RELAY_ACTIVE_HIGH: bool = true;
