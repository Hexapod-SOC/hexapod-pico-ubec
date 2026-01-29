use embedded_hal::digital::OutputPin;

pub fn set_relay_enabled<R>(relay: &mut R, enabled: bool, active_high: bool)
where
    R: OutputPin,
{
    let on_level = if active_high { enabled } else { !enabled };
    if on_level {
        relay.set_high().ok();
    } else {
        relay.set_low().ok();
    }
}
