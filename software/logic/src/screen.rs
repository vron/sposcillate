//! Turns what the display should say into segments.

use crate::config::{DIGIT_REGISTERS, DISPLAY_UPSIDE_DOWN};

/// Six digits, from the left. Bit 0 is segment A, bit 7 the dot.
pub type Digits = [u8; 6];

#[rustfmt::skip]
const fn letter(c: u8) -> u8 {
    match c {
        b'0' => 0x3F, b'1' => 0x06, b'2' => 0x5B, b'3' => 0x4F, b'4' => 0x66,
        b'5' | b'S' => 0x6D, b'6' => 0x7D, b'7' => 0x07, b'8' => 0x7F, b'9' => 0x6F,
        b'-' => 0x40, b'A' => 0x77, b'C' => 0x39, b'E' => 0x79, b'F' => 0x71, b'H' => 0x76, b'I' => 0x06,
        b'L' => 0x38, b'O' => 0x3F, b'U' => 0x3E, b'o' => 0x5C, b'r' => 0x50, b't' => 0x78,
        b'?' => 0x53, b'd' => 0x5E, b'n' => 0x54, b'_' => 0x08,
        _ => 0,
    }
}

pub fn text(s: &str) -> Digits {
    let mut d = [0; 6];
    for (out, c) in d.iter_mut().zip(s.bytes()) {
        *out = letter(c);
    }
    d
}

/// A number in hundredths, right-aligned, with a letter first: `L 12.50`.
pub fn number(first: char, hundredths: i32) -> Digits {
    let mut d = text("------");
    let mut rest = hundredths.unsigned_abs();
    let minus = hundredths < 0;
    if rest > if minus { 9_999 } else { 99_999 } {
        return d;
    }
    d = [0; 6];
    let mut i = 5;
    while rest > 0 || i >= 3 {
        d[i] = letter(b'0' + (rest % 10) as u8);
        rest /= 10;
        i -= 1;
    }
    if minus {
        d[i] = letter(b'-');
    }
    d[3] |= 0x80;
    if d[0] == 0 {
        d[0] = letter(first as u8);
    }
    d
}

/// The bytes for the display's six registers.
pub fn registers(mut d: Digits) -> [u8; 6] {
    if DISPLAY_UPSIDE_DOWN {
        d.reverse();
        // A-D, B-E and C-F change places. The dots end up above the digits.
        d = d.map(|s| s & 0xC0 | (s & 0x07) << 3 | (s & 0x38) >> 3);
    }
    let mut r = [0; 6];
    for (digit, register) in d.into_iter().zip(DIGIT_REGISTERS) {
        r[register as usize] = digit;
    }
    r
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Reads the segments back.
    pub fn read(d: Digits) -> String {
        let mut s = String::new();
        for x in d {
            let c = "0123456789-ACEFHLUortdn_? "
                .bytes()
                .find(|c| letter(*c) == x & 0x7F);
            s.push(c.unwrap() as char);
            if x & 0x80 != 0 {
                s.push('.');
            }
        }
        s
    }

    #[test]
    fn numbers() {
        assert_eq!(read(number('L', 1250)), "L 12.50");
        assert_eq!(read(number(' ', 0)), "   0.00");
        assert_eq!(read(number('H', -5)), "H -0.05");
        assert_eq!(read(number('H', -1234)), "H-12.34");
        assert_eq!(read(number(' ', 12345)), " 123.45");
        assert_eq!(read(number('?', 1250)), "? 12.50");
        assert_eq!(read(number(' ', 100_000)), "------");
    }
}
