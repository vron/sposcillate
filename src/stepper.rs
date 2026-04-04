//! Acceleration-limited stepper motor driver.
//!
//! Accepts high-level commands ([`Command::GoTo`], [`Command::Velocity`],
//! [`Command::Stop`]) and translates them into correctly timed step pulses
//! while respecting maximum velocity and acceleration constraints.
//!
//! # Units
//!
//! | Quantity     | Unit           |
//! |--------------|----------------|
//! | Position     | steps (i32)    |
//! | Velocity     | steps/s (i32)  |
//! | Acceleration | steps/s² (i32) |
//!
//! # Generic parameters
//!
//! - `MAX_V`    – maximum absolute velocity in steps/s
//! - `MAX_A`    – maximum acceleration/deceleration in steps/s²
//! - `PULSE_US` – duration of the step-pulse HIGH phase in µs
//! - `TOL`      – position tolerance in steps (position is "reached" when
//!                |error| < TOL *and* |velocity| < TOL)

use arduino_hal::Delay;
use embedded_hal::{delay::DelayNs, digital::OutputPin};

use crate::timer::{Micros, Millis};

// ---------------------------------------------------------------------------
// Public command type
// ---------------------------------------------------------------------------

/// What the stepper should be doing.
pub enum Command {
    /// Decelerate to a stop as quickly as the acceleration limit allows.
    Stop,
    /// Move to a specific position (in steps) using a trapezoidal profile.
    GoTo(i32),
    /// Maintain a target velocity (in steps/s, signed).
    Velocity(i32),
}

// ---------------------------------------------------------------------------
// Stepper driver
// ---------------------------------------------------------------------------

pub struct Stepper<D, S, const MAX_V: i32, const MAX_A: i32, const PULSE_US: u32, const TOL: i32> {
    dir_pin: D,
    step_pin: S,
    delay: Delay,

    /// Current position in steps.
    pos: i32,
    /// Current velocity in steps/s (signed: positive = "up").
    vel: i32,

    /// Timestamp of the last acceleration update (ms resolution is sufficient).
    last_accel: Millis,
    /// Timestamp of the last step pulse (µs resolution for precise timing).
    last_step: Micros,

    /// The active command.
    command: Command,
}

impl<D, S, const MAX_V: i32, const MAX_A: i32, const PULSE_US: u32, const TOL: i32>
    Stepper<D, S, MAX_V, MAX_A, PULSE_US, TOL>
where
    D: OutputPin,
    S: OutputPin,
{
    /// Create a new stepper driver.
    ///
    /// `enable` is driven LOW (active) once and then released — the driver
    /// stays enabled for the lifetime of the program.
    pub fn new<E: OutputPin>(mut enable: E, mut dir: D, mut step: S) -> Self {
        let mut delay = Delay::new();
        let _ = step.set_low();
        let _ = dir.set_high();
        let _ = enable.set_low(); // enable the driver
        delay.delay_us(20);
        Self {
            dir_pin: dir,
            step_pin: step,
            delay,
            pos: 0,
            vel: 0,
            last_accel: Millis::default(),
            last_step: Micros::default(),
            command: Command::Stop,
        }
    }

    // -- public interface ---------------------------------------------------

    /// Set the command for the next (and subsequent) `update()` calls.
    pub fn set_command(&mut self, cmd: Command) {
        self.command = cmd;
    }

    /// Emergency stop: zero velocity *immediately*, ignoring acceleration
    /// limits.  Only use this for hard-limit / fault scenarios.
    pub fn force_stop(&mut self) {
        self.vel = 0;
        self.command = Command::Stop;
    }

    /// Current position in steps.
    #[inline]
    #[allow(dead_code)]
    pub fn position(&self) -> i32 {
        self.pos
    }

    /// Current velocity in steps/s.
    #[inline]
    #[allow(dead_code)]
    pub fn velocity(&self) -> i32 {
        self.vel
    }

    /// Run one iteration of the motor control loop.
    ///
    /// Call this as frequently as possible from the main loop.  Pass in the
    /// current timestamps so we don't need to read the timer twice.
    ///
    /// Returns the current position after the update.
    pub fn update(&mut self, now_ms: Millis, now_us: Micros) -> i32 {
        // 1. Decide what velocity we *want* based on the active command.
        let desired = self.compute_desired_velocity();

        // 2. Move the actual velocity toward the desired value, limited by
        //    MAX_A.
        self.apply_acceleration(now_ms, desired);

        // 3. If the velocity is non-zero, check whether it is time to emit
        //    another step pulse.
        self.generate_step(now_us);

        self.pos
    }

    // -- internal helpers ---------------------------------------------------

    /// Compute the velocity we would *like* to be moving at right now.
    ///
    /// For `Velocity` commands this is simply the requested value (clamped).
    /// For `GoTo` commands a trapezoidal profile is used: full speed when far
    /// from the target, decelerating along a √(2·a·d) curve when close.
    fn compute_desired_velocity(&self) -> i32 {
        match self.command {
            Command::Stop => 0,

            Command::Velocity(v) => v.clamp(-MAX_V, MAX_V),

            Command::GoTo(target) => {
                let error = target - self.pos; // positive ⇒ target is above us

                // Close enough *and* slow enough — consider ourselves there.
                if error.abs() < TOL && self.vel.abs() < TOL {
                    return 0;
                }

                let direction = error.signum(); // +1 or -1
                let abs_error = error.abs();

                // Braking distance at our current speed:
                //   d_brake = v² / (2 · a)
                // Use i64 to avoid overflow for large MAX_V values.
                let v_abs = self.vel.abs() as i64;
                let brake_dist = (v_abs * v_abs / (2 * MAX_A as i64)) as i32;

                if abs_error > brake_dist + TOL {
                    // Far enough from target — request full speed toward it.
                    direction * MAX_V
                } else {
                    // Close to target — request the velocity that would let us
                    // stop exactly at the target under constant deceleration:
                    //   v_ideal = √(2 · a · d)
                    let v_ideal = isqrt_u32(2 * MAX_A as u32 * abs_error as u32) as i32;
                    direction * v_ideal.min(MAX_V)
                }
            }
        }
    }

    /// Adjust `self.vel` toward `desired` at a rate of at most MAX_A steps/s².
    ///
    /// Uses millisecond resolution for the time delta, which gives:
    ///   max_change = MAX_A × dt_ms / 1000   [steps/s]
    ///
    /// With MAX_A = 4 800 and dt = 1 ms this is 4.8 → 4 steps/s per ms,
    /// which is smooth enough for practical purposes.
    fn apply_acceleration(&mut self, now_ms: Millis, desired: i32) {
        let dt_ms = now_ms.elapsed_since(self.last_accel);
        if dt_ms == 0 {
            return;
        }
        self.last_accel = now_ms;

        if self.vel == desired {
            return;
        }

        // Maximum allowed change this time-step.
        // Guard: at least 1 step/s change per tick to avoid getting stuck.
        let max_dv = ((MAX_A as i64 * dt_ms as i64) / 1000).max(1) as i32;

        self.vel = if desired > self.vel {
            (self.vel + max_dv).min(desired)
        } else {
            (self.vel - max_dv).max(desired)
        };
    }

    /// Emit a step pulse if enough time has elapsed since the last one.
    ///
    /// The required interval between steps is  1 000 000 / |vel|  µs.
    fn generate_step(&mut self, now_us: Micros) {
        if self.vel == 0 {
            return;
        }

        let abs_vel = self.vel.unsigned_abs();
        let step_interval_us = 1_000_000u32 / abs_vel;

        if now_us.elapsed_since(self.last_step) < step_interval_us {
            return;
        }

        // Direction pin: HIGH = positive / "up"
        if self.vel > 0 {
            let _ = self.dir_pin.set_high();
        } else {
            let _ = self.dir_pin.set_low();
        }
        self.delay.delay_us(PULSE_US);

        // Step pulse
        let _ = self.step_pin.set_high();
        self.delay.delay_us(PULSE_US);
        let _ = self.step_pin.set_low();

        self.pos += self.vel.signum();
        self.last_step = now_us;
    }
}

// ---------------------------------------------------------------------------
// Integer square-root (Newton's method)
// ---------------------------------------------------------------------------

/// Integer square root of `n` using Newton's method.
///
/// Returns the largest `x` such that `x * x <= n`.  Converges in ≤ 16
/// iterations for any `u32`.
fn isqrt_u32(n: u32) -> u32 {
    if n <= 1 {
        return n;
    }
    let mut x = n;
    let mut y = (x + 1) / 2;
    while y < x {
        x = y;
        y = (x + n / x) / 2;
    }
    x
}
