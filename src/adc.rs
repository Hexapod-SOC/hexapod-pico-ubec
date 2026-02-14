use ads1x1x::Ads1x1x;

pub type Ads1115Continuous<I2C> = Ads1x1x<
    ads1x1x::interface::I2cInterface<I2C>,
    ads1x1x::ic::Ads1115,
    ads1x1x::ic::Resolution16Bit,
    ads1x1x::mode::Continuous,
>;

pub fn read_ads1115_a0<I2C, E, D>(
    adc: &mut Ads1115Continuous<I2C>,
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

    if let Err(_) = adc.select_channel(&mut ads1x1x::channel::SingleA0) {
        return None;
    }

    for _ in 0..3 {
        delay.delay_ms(10);
        let _ = adc.read();
    }

    let mut total: f32 = 0.0;
    let mut successful_reads = 0;

    for _ in 0..samples {
        delay.delay_ms(10);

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

pub fn read_ads1115_a1<I2C, E, D>(
    adc: &mut Ads1115Continuous<I2C>,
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

    if let Err(_) = adc.select_channel(&mut ads1x1x::channel::SingleA1) {
        return None;
    }

    for _ in 0..3 {
        delay.delay_ms(10);
        let _ = adc.read();
    }

    let mut total: f32 = 0.0;
    let mut successful_reads = 0;

    for _ in 0..samples {
        delay.delay_ms(10);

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

pub fn compute_batt_voltage(v_pin: f32) -> f32 {
    const VOLTGAIN: f32 = 5.0;
    const OFFSET: f32 = 0.0;
    (v_pin * VOLTGAIN) + OFFSET
}

#[allow(unused_variables)]
pub fn compute_batt_current(a_pin: f32) -> f32 {
    0.0
    //    const VOLTGAIN: f32 = 5.0;
    //    let amplifier_voltage = a_pin * VOLTGAIN;
    //    -49.09 * amplifier_voltage + 190.00
}
