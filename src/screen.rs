use arduino_hal::Delay;
use embedded_hal::digital::OutputPin;
use tm1637_embedded_hal::{tokens::Blocking, Brightness, TM1637Builder, TM1637};

/// Wrapper for a 4-digit TM1637 LED display.
pub struct Screen<CLK, DIO> {
    tm: TM1637<4, Blocking, CLK, DIO, Delay>,
}

impl<CLK, DIO, E> Screen<CLK, DIO>
where
    CLK: OutputPin<Error = E>,
    DIO: OutputPin<Error = E>,
{
    pub fn new(clk: CLK, dio: DIO) -> Self {
        let delay = Delay::new();
        let mut tm = TM1637Builder::new(clk, dio, delay)
            .brightness(Brightness::L1)
            .delay_us(100)
            .build_blocking::<4>();
        tm.init().ok();
        Self { tm }
    }

    /// Display a raw 4-character string (e.g. "LOC " or "    ").
    pub fn show_str(&mut self, s: &str) {
        let _ = self.tm.options().str(s).display();
    }

    /// Display a position in steps as whole millimeters on the 4-digit display.
    /// The value is right-justified (e.g. "  12" or " -5 ").
    pub fn show_position(&mut self, steps: i32, steps_per_mm: i32) {
        let mm = steps / steps_per_mm;
        let mut buf = [b' '; 4];
        format_i16(&mut buf, mm.clamp(-999, 9999) as i16);
        // Safety: buf only contains ASCII digits, '-', or ' '
        if let Ok(s) = core::str::from_utf8(&buf) {
            self.show_str(s);
        }
    }
}

/// Format a value in the range -999..=9999 into a right-justified 4-byte ASCII buffer.
/// Caller must ensure the value is within range (values outside are rendered incorrectly).
fn format_i16(buf: &mut [u8; 4], value: i16) {
    let negative = value < 0;
    let mut remaining = if negative {
        (-(value as i32)) as u16
    } else {
        value as u16
    };

    // Fill digits right-to-left, always writing at least one digit
    let mut cursor: usize = 4;
    loop {
        cursor -= 1;
        buf[cursor] = b'0' + (remaining % 10) as u8;
        remaining /= 10;
        if remaining == 0 || cursor == 0 {
            break;
        }
    }

    // Insert minus sign if negative and there is room
    if negative && cursor > 0 {
        cursor -= 1;
        buf[cursor] = b'-';
    }

    // Fill remaining leading positions with spaces
    while cursor > 0 {
        cursor -= 1;
        buf[cursor] = b' ';
    }
}
