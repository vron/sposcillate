use arduino_hal::Delay;
use embedded_hal::{delay::DelayNs, digital::OutputPin};

use crate::timer::{self, MicroSeconds};

// Class to handle the interaction with the stepper engine and provide an easier interface for the code
pub struct Stepper<D, S, const MAX_V: i32, const MAX_A: i32, const DELAY: u32, const TOL: i32> {
    d: D,
    s: S,
    w: Delay,
    last_t: MicroSeconds,
    v: i32,
    pos: i32,
    target: StepperTarget,
}

// The type of targets we support for a stepper
enum StepperTarget {
    Stopped,
    Velocity(i32),
    Pos(i32),
}

impl<D, S, const MAX_V: i32, const MAX_A: i32, const DELAY: u32, const TOL: i32>
    Stepper<D, S, MAX_V, MAX_A, DELAY, TOL>
where
    D: OutputPin,
    S: OutputPin,
{
    pub fn new<E: OutputPin>(mut e: E, mut d: D, mut s: S) -> Self {
        let mut delay = Delay::new();
        let _ = s.set_high();
        let _ = d.set_high();
        // Enable the stepper driver so its ready for action
        let _ = e.set_low();
        delay.delay_us(20);
        Self {
            d,
            s,
            w: delay,
            v: 0,
            pos: 0,
            last_t: MicroSeconds::default(), //zero
            target: StepperTarget::Pos(0),
        }
    }

    // Abandon everything else and simply stop moving as soon as possible, should
    // typically never be used as part of normal operations but only as a last resort
    // to avoid physical damage
    pub fn force_stop(&mut self) {
        self.target = StepperTarget::Stopped;
    }

    pub fn set_target_pos(&mut self, p: i32) {
        self.target = StepperTarget::Pos(p)
    }

    pub fn set_target_vel(&mut self, v: i32) {
        self.target = StepperTarget::Velocity(v)
    }

    // Intended to be called in the main application loop to generate
    // a step if desired, return the current position of the stepper so
    // it can bbe synced to other code
    pub fn run(&mut self) -> i32 {
        match self.target {
            StepperTarget::Stopped => return self.pos, // Nothing to do, we are in stopped mode
            StepperTarget::Velocity(v) => {
                // So to reach the desired velocity we need to first check the delta
                // and make sure to account for if the direction is different
                let now = timer::micros();
                let dt: i32 = (now - self.last_t) as i32;
                let current_target_v = if self.v == v {
                    v
                } else {
                    // So we are accelerating in one direction or the other. We assume constant
                    // acceleration and thus calculation the desired velocity after this time step.
                    let tv = self.v + dt * MAX_A;
                    tv.max(-MAX_V).min(MAX_V)
                };
                self.vel_step(now, dt, current_target_v)
            }
            StepperTarget::Pos(x) => {
                let now = timer::micros();
                let dt = (now - self.last_t) as i32;
                // So the target is to reach the given position as soon as possible under the
                // limitations we have, it thus means that either we are there or we we need to
                // accelerate with the maximum acceleration until either we reach the maximum allowed
                // velocity in the given direction or we are so close to the stopping position that
                // we need to start slowing down already now.

                // If we are within tolerance of the position we consider outerselves done
                if (self.pos - x).abs() < TOL && self.v.abs() < TOL {
                    self.last_t = now;
                    self.v = 0;
                    self.pos = self.pos;
                    return self.pos;
                }

                // Else we need to check of we are to the right / left of the magic lines in the
                // v-x plane describing the ideal breaking shape:
                // x = 0.5*v^2/a_max
                let xo = self.pos - x;
                let a = if self.v >= 0 {
                    if xo < -self.v * self.v / 2 / MAX_A {
                        MAX_A
                    } else {
                        -MAX_A
                    }
                } else {
                    if xo < self.v * self.v / 2 / MAX_A {
                        MAX_A
                    } else {
                        -MAX_A
                    }
                };

                // so that acceleration was used at the last time where we had the information,
                // so update based on that.
                let current_target_v = {
                    // So we actually need to do some acceleration, do that up until max v
                    let tv = self.v + dt * a;
                    tv.max(-MAX_V).min(MAX_V)
                };
                self.vel_step(now, dt, current_target_v)
            }
        }
    }

    fn vel_step(&mut self, now: MicroSeconds, dt: i32, current_target_v: i32) -> i32 {
        // So target_v now contains the target velocity we desire here, check if the time
        // change is large enough for us to issue a step or not
        let desired_time_between = 1_000_000 / current_target_v;
        let dx = if dt > desired_time_between {
            // So we should issue a step, but we need to ensure that we are moving
            // in the right direction
            if self.v.signum() != current_target_v.signum() {
                // So we need to signal a direction change
                if current_target_v > 0 {
                    let _ = self.d.set_high();
                } else {
                    let _ = self.d.set_low();
                }
                self.w.delay_us(DELAY);
            }
            // Do the actual step
            let _ = self.s.set_high();
            self.w.delay_us(DELAY);
            let _ = self.s.set_low();
            current_target_v.signum()
        } else {
            0
        };
        self.last_t = now;
        self.v = current_target_v;
        self.pos += dx;
        self.pos
    }
}
