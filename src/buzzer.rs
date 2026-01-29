use embedded_hal::pwm::SetDutyCycle;

pub fn beep<D, C>(channel: &mut C, delay: &mut D, frequency: u32, duration_ms: u32)
where
    D: embedded_hal_0_2::blocking::delay::DelayMs<u32>,
    C: SetDutyCycle,
{
    let top = (125_000_000 / (2 * frequency)).saturating_sub(1) as u16;
    let duty = top / 2;

    let _ = channel.set_duty_cycle(duty);
    delay.delay_ms(duration_ms);

    let _ = channel.set_duty_cycle(0);
    delay.delay_ms(100);
}
