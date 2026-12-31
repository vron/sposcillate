//! One line about how things are, for the computer on the USB cable.

use core::fmt::{self, Write};

use crate::config::{STEPS_PER_UNIT, UNITS_PER_MM};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Report {
    pub milliseconds: u32,
    pub supply_mv: u32,
    /// `None` while the motor is on.
    pub off_because: Option<&'static str>,
    pub is_moving: bool,
    /// In steps.
    pub position: i32,
    /// The height can be trusted.
    pub is_sure: bool,
    /// The memory works.
    pub is_saved: bool,
    /// In steps.
    pub target: i32,
    /// Low, high, emergency low, emergency high.
    pub pressed: [bool; 4],
    /// The register DRV_STATUS of the motor driver.
    pub driver_status: u32,
}

impl Report {
    pub const START: Self = Self {
        milliseconds: 0,
        supply_mv: 0,
        off_because: Some("just started"),
        is_moving: false,
        position: 0,
        is_sure: true,
        is_saved: true,
        target: 0,
        pressed: [false; 4],
        driver_status: 0,
    };

    /// Worth a line at once.
    pub fn is_news(&self, last: &Self) -> bool {
        self.off_because != last.off_because
            || self.is_moving != last.is_moving
            || self.pressed != last.pressed
    }
}

struct Mm(i32);

impl fmt::Display for Mm {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        let um = i64::from(self.0) * 1000 / i64::from(STEPS_PER_UNIT * UNITS_PER_MM);
        let sign = if um < 0 { "-" } else { "" };
        write!(f, "{sign}{}.{:03}", um.abs() / 1000, um.abs() % 1000)
    }
}

impl fmt::Display for Report {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        let (s, mv) = (self.milliseconds, self.supply_mv + 50);
        write!(f, "{:5}.{} s  ", s / 1000, s / 100 % 10)?;
        write!(f, "{:2}.{} V  ", mv / 1000, mv / 100 % 10)?;
        write!(f, "at {} mm", Mm(self.position))?;
        if self.is_moving {
            write!(f, ", going to {}", Mm(self.target))?;
        }
        if !self.is_sure {
            f.write_str(" (not sure)")?;
        }
        if !self.is_saved {
            f.write_str("  NOT SAVED")?;
        }
        match self.off_because {
            None => f.write_str("  motor on")?,
            Some(reason) => write!(f, "  motor off: {reason}")?,
        }
        let names = ["low", "high", "emergency low", "emergency high"];
        for (name, _) in names.iter().zip(self.pressed).filter(|(_, p)| *p) {
            write!(f, "  [{name}]")?;
        }
        write!(f, "  driver {:08X}", self.driver_status)
    }
}

/// A line of text in a fixed place. What does not fit is left out.
pub struct Line {
    text: [u8; 160],
    length: usize,
}

impl Line {
    pub fn new(text: fmt::Arguments) -> Self {
        let mut line = Self {
            text: [0; 160],
            length: 0,
        };
        // Only fails when the line is full.
        let _ = line.write_fmt(text);
        line
    }

    pub fn bytes(&self) -> &[u8] {
        &self.text[..self.length]
    }
}

impl Write for Line {
    fn write_str(&mut self, s: &str) -> fmt::Result {
        let room = &mut self.text[self.length..];
        let n = s.len().min(room.len());
        room[..n].copy_from_slice(&s.as_bytes()[..n]);
        self.length += n;
        if n == s.len() {
            Ok(())
        } else {
            Err(fmt::Error)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::motion::steps;

    #[test]
    fn says_what_happens() {
        let mut r = Report {
            milliseconds: 83_456,
            supply_mv: 47_960,
            off_because: None,
            is_moving: true,
            position: -steps(5) - 1,
            target: steps(1250),
            driver_status: 0x8000_0000,
            ..Report::START
        };
        assert_eq!(
            r.to_string(),
            "   83.4 s  48.0 V  at -0.050 mm, going to 12.500  motor on  driver 80000000"
        );
        let last = r;
        r.is_moving = false;
        r.off_because = Some("too hot");
        r.pressed = [true, false, false, true];
        r.is_sure = false;
        assert!(r.is_news(&last));
        assert_eq!(
            r.to_string(),
            "   83.4 s  48.0 V  at -0.050 mm (not sure)  motor off: too hot  [low]  [emergency high]  driver 80000000"
        );
    }

    #[test]
    fn cuts_long_lines() {
        assert_eq!(
            Line::new(format_args!("{}", "ab".repeat(200)))
                .bytes()
                .len(),
            160
        );
        assert_eq!(Line::new(format_args!("a{}", 1)).bytes(), b"a1");
    }
}
