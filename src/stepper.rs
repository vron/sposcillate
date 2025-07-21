use arduino_hal::port::{Pin, PinOps};
use arduino_hal::Delay;
use embedded_hal::{delay::DelayNs, digital::OutputPin};

use crate::timer::{self, MicroSeconds};

/*


    let mut delay = Delay::new();

    en.set_low();
    delay.delay_us(100);
    //dir.set_high();
    delay.delay_us(10);

    loop {
        step.set_high();
        delay.delay_us(8);
        step.set_low();
        delay.delay_us(1_000_000 / 8000);
    }
*/

pub struct Stepper<E, D, S, const MAX_V: i32, const MAX_A: i32, const DELAY: u32> {
    e: E,
    d: D,
    s: S,
    w: Delay,
    last_t: MicroSeconds,
    v: i32,
    pos: i32,
    target: StepperTarget,
}

enum StepperTarget {
    Stopped,
    Velocity(i32),
    Pos(i32),
}

impl<E, D, S, const MAX_V: i32, const MAX_A: i32, const DELAY: u32>
    Stepper<E, D, S, MAX_V, MAX_A, DELAY>
where
    E: OutputPin,
    D: OutputPin,
    S: OutputPin,
{
    pub fn new(mut e: E, mut d: D, mut s: S) -> Self {
        let mut delay = Delay::new();
        let _ = s.set_high();
        let _ = d.set_high();
        // Enable the stepper driver so its ready for action
        let _ = e.set_low();
        delay.delay_us(20);
        Self {
            e,
            d,
            s,
            w: delay,
            v: 0,
            pos: 0,
            last_t: MicroSeconds::default(), //zero
            target: StepperTarget::Pos(0),
        }
    }

    // Intended to be called in the main application loop to generate
    // a step if desired
    pub fn run(&mut self) {
        match self.target {
            StepperTarget::Stopped => return, // Nothing to do, we are in stopped mode
            StepperTarget::Velocity(v) => {
                // So to reach the desired velocity we need to first check the delta
                // and make sure to account for if the direction is different
                let now = timer::micros();
                let dt = (now - self.last_t) as i32;
                let current_target_v = if self.v == v {
                    v
                } else {
                    // So we are accelerating in one direction or the other. We assume constant
                    // acceleration and thus calculation the desired velocity after this time step.
                    let dv = v - self.v;
                    let target_v = self.v + dt * MAX_A;
                    let target_v = if v > 0 && target_v > v {
                        v
                    } else if v < 0 && target_v < v {
                        v
                    } else {
                        target_v
                    };
                    target_v
                };
                // So target_v now contains the target velocity we desire here, check if the time
                // change is large enough for us to issue a step or not
                let desired_time_between = 1_000_000 / current_target_v;
                let dx = if dt > desired_time_between {
                    // So we should issue a step, but we need to ensure that we are moving
                    // in the right direction
                    if self.v.signum() != current_target_v.signum() {
                        // So we need to signala direction change
                        if current_target_v > 0 {
                            self.d.set_high();
                        } else {
                            self.d.set_low();
                        }
                        self.w.delay_us(DELAY);
                    }
                    // Do the actuall step
                    self.s.set_high();
                    self.w.delay_us(DELAY);
                    self.s.set_low();
                    current_target_v.signum()
                } else {
                    0
                };
                self.last_t = now;
                self.v = current_target_v;
                self.pos += dx;
            }
            StepperTarget::Pos(x) => {
                // So the target is to reach the given position as soon as possible under the
                // limitations we have, it thus means that either we are there or we we need to
                // accelerate with the maximum acceleration until either we reach the maximum allowed
                // velocity in the given direction or we are so close to the stopping position that
                // we need to start slowing down allready now.

                // Remember that even if we are where we should be we cannot just stop, if we have
                // a velocity we will overshoot since we are limited by the allowed acceleration.
                if x == self.pos && self.v == 0 {
                    return;
                }
            }
        }
    }

    // Abandon everything else and simply stop moving as soon as possible, should
    // typically never be used as part of normal operations but only as a last resort
    // to avoid physical damage
    pub fn force_stop(&mut self) {
        self.target = StepperTarget::Stopped;
    }
}
