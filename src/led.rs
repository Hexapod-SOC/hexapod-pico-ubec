use smart_leds::RGB8;

pub fn voltage_to_rgb(voltage: f32) -> RGB8 {
    if voltage >= 8.4 {
        RGB8 { r: 0, g: 255, b: 0 }
    } else if voltage >= 6.0 {
        let ratio = (voltage - 6.0) / (8.4 - 6.0);
        let r = ((1.0 - ratio) * 255.0) as u8;
        let g = (ratio * 255.0) as u8;
        RGB8 { r, g, b: 0 }
    } else {
        RGB8 {
            r: 255,
            g: 0,
            b: 128,
        }
    }
}
