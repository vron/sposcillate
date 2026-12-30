//! Settings for the TMC5160A stepper driver. Register names as in its data sheet.

use crate::config::{HOLD_MA, MICROSTEPS, QUIET_BELOW, RUN_MA};
use crate::motion::steps;

pub const GSTAT: u8 = 0x01;
pub const IOIN: u8 = 0x04;
pub const DRV_STATUS: u8 = 0x6F;
/// `IOIN` bits 31 to 24.
pub const VERSION: u32 = 0x30;

const SENSE_MILLIOHM: u32 = 75;
const FULL_SCALE_MV: u32 = 325;
/// The chip's own clock, roughly.
const CLOCK_HZ: u32 = 12_000_000;

/// The current when both scales are at their maximum, in mA rms.
pub const MAX_MA: u32 = FULL_SCALE_MV * 1000 / SENSE_MILLIOHM * 1000 / 1414;

/// GLOBALSCALER and IHOLD. IRUN is always 31, which gives the smoothest steps.
pub const fn current(run_ma: u32, hold_ma: u32) -> (u32, u32) {
    let scaler = run_ma * 256 / MAX_MA;
    // 0 means 256, and the data sheet wants at least 32.
    let scaler = if scaler >= 256 {
        0
    } else if scaler < 32 {
        32
    } else {
        scaler
    };
    let hold = hold_ma * 32 / run_ma;
    (
        scaler,
        if hold == 0 {
            0
        } else if hold > 32 {
            31
        } else {
            hold - 1
        },
    )
}

/// Written in this order at start and after a power loss.
pub fn settings() -> [(u8, u32); 11] {
    let (scaler, hold) = current(RUN_MA, HOLD_MA);
    let resolution = 8 - MICROSTEPS.ilog2(); // MRES: 8 is full steps, 0 is 256
    let quiet_microsteps_per_s = steps(QUIET_BELOW) as u32 * (256 / MICROSTEPS as u32);
    [
        (GSTAT, 0b111), // clear old errors
        // StealthChop allowed, step filter, DIAG0 low on a driver error
        (0x00, 1 << 2 | 1 << 3 | 1 << 5),
        // A motor wire counts as shorted above 12 (upper transistor) and 8 (lower one with its sense resistor),
        // about 1.25 and 0.8 V. The data sheet asks for 12 if the supply can pass 52 V, as it can while the motor
        // brakes. Normal is 0.45 V at most. 1 us filter.
        (0x09, 1 << 16 | 12 << 8 | 8),
        // Weakest gate drive, right for the transistors' Miller charge of 11 nC. Default dead time.
        (0x0A, 4 << 8),
        (0x0B, scaler),
        (0x10, 6 << 16 | 31 << 8 | hold),
        (0x11, 10), // wait about 0.2 s before going down to the hold current
        (0x13, CLOCK_HZ / quiet_microsteps_per_s),
        // Data sheet's starting values (HSTRT 4, HEND 1, TBL 2), smoothed to 256 steps. TOFF is 5 as in its quick
        // start guide, not 3: about 30 instead of 45 kHz, so that charging the gates loads the driver's 12 V
        // regulator with at most 15 of the allowed 20 mA.
        (0x6C, 0x0001_00C5 | resolution << 24 | 1 << 28),
        (0x70, 0xC40C_001E), // StealthChop tunes itself
        (0x14, 0),           // no CoolStep
    ]
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Trouble {
    /// A motor wire is shorted to another one, to 0 V or to 48 V.
    Short,
    TooHot,
}

/// Reads DRV_STATUS.
pub const fn trouble(status: u32) -> Option<Trouble> {
    // s2gb, s2ga, s2vsb, s2vsa
    if status & (1 << 28 | 1 << 27 | 1 << 13 | 1 << 12) != 0 {
        Some(Trouble::Short)
    } else if status & 1 << 25 != 0 {
        Some(Trouble::TooHot)
    } else {
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn current_follows_the_sense_resistors() {
        assert!((3060..3070).contains(&MAX_MA));
        assert_eq!(current(2000, 600), (167, 8)); // 9/32 of 2 A = 560 mA
        assert_eq!(current(5000, 5000).0, 0);
    }

    #[test]
    fn eight_microsteps() {
        let chopconf = settings().iter().find(|s| s.0 == 0x6C).unwrap().1;
        assert_eq!(chopconf, 0x1501_00C5);
    }

    #[test]
    fn errors() {
        assert_eq!(trouble(0), None);
        assert_eq!(trouble(1 << 12), Some(Trouble::Short));
        assert_eq!(trouble(1 << 25), Some(Trouble::TooHot));
        assert_eq!(trouble(1 << 31), None); // standing still
    }
}
