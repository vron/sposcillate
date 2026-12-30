//! Plans the motor's speed: steady acceleration, and an exact stop on the target.
//!
//! The planner runs once per millisecond. Between its runs a timer sends the steps, and an
//! interrupt counts them and stops the timer on [`Order::stop_at`].

use crate::config::{ACCELERATION, MAX_SPEED, STEPS_PER_UNIT, STOP_ACCELERATION};

/// Below this the motor starts and stops at once, in steps per second.
const START_RATE: i32 = 200;
const RUNS_PER_SECOND: i32 = 1000;

/// The ways that are closed because a height switch is pressed.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Closed {
    pub up: bool,
    pub down: bool,
}

/// What the step timer does until the next run.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Order {
    pub up: bool,
    pub steps_per_second: u32,
    /// The timer stops by itself after the step that reaches this.
    pub stop_at: Option<i32>,
}

#[derive(Default)]
pub struct Planner {
    /// Steps per second, positive is up.
    rate: i32,
}

fn root(n: u32) -> u32 {
    n.isqrt()
}

impl Planner {
    pub fn is_moving(&self) -> bool {
        self.rate != 0
    }

    /// Forget the speed, after the motor was switched off.
    pub fn reset(&mut self) {
        self.rate = 0;
    }

    /// Where the motor would stand still if it braked now, in steps.
    pub fn nearest_stop(&self, position: i32, hard: bool) -> i32 {
        let a = steps(if hard {
            STOP_ACCELERATION
        } else {
            ACCELERATION
        });
        let distance = (i64::from(self.rate) * i64::from(self.rate) / i64::from(2 * a)) as i32;
        position + self.rate.signum() * distance
    }

    /// `position` and `target` in steps, `speed` in 0.01 mm per second. `None` means stand still.
    ///
    /// Whatever the target is, a closed way ends in the shortest braking, and never starts again.
    pub fn update(
        &mut self,
        position: i32,
        target: i32,
        speed: i32,
        hard: bool,
        closed: Closed,
    ) -> Option<Order> {
        let is_closed = |way: i32| way > 0 && closed.up || way < 0 && closed.down;
        if is_closed(self.rate) {
            let rate = self.rate.abs() - steps(STOP_ACCELERATION) / RUNS_PER_SECOND;
            if rate <= START_RATE {
                self.rate = 0;
                return None;
            }
            self.rate = rate * self.rate.signum();
            return Some(Order {
                up: self.rate > 0,
                steps_per_second: rate as u32,
                stop_at: None,
            });
        }
        if self.rate == 0 && is_closed(target - position) {
            return None;
        }
        let a = steps(if hard {
            STOP_ACCELERATION
        } else {
            ACCELERATION
        });
        let change = (a / RUNS_PER_SECOND).max(1);
        let max = steps(speed.clamp(1, MAX_SPEED)).max(START_RATE);
        let distance = target - position;
        if distance == 0 && self.rate.abs() <= START_RATE.max(change) * 2 {
            self.rate = 0;
            return None;
        }
        // The highest rate that still lets it stop on the target.
        let reach = i64::from(distance.unsigned_abs()) * 2 * i64::from(a);
        let limit = match u32::try_from(reach) {
            Ok(square) => (root(square) as i32).clamp(START_RATE, max),
            Err(_) => max,
        };
        let wanted = limit * distance.signum();
        let old = self.rate;
        let turns = old != 0 && old.signum() != distance.signum();
        self.rate = if turns {
            // Wrong way: brake first. The direction only changes at a standstill.
            let slower = old.abs() - change;
            if slower <= START_RATE {
                0
            } else {
                slower * old.signum()
            }
        } else if old == 0 {
            START_RATE.min(max) * distance.signum()
        } else if wanted.abs() > old.abs() {
            old.signum() * (old.abs() + change).min(wanted.abs())
        } else {
            // Following the braking curve may need a little more than `change`.
            old.signum() * (old.abs() - change * 3 / 2 - 1).max(wanted.abs())
        };
        if self.rate == 0 {
            return None;
        }
        // Too fast to stop on the target? Then pass it and come back.
        let can_stop = !turns && self.rate.abs() <= limit + limit / 4 + change;
        Some(Order {
            up: self.rate > 0,
            steps_per_second: self.rate.unsigned_abs(),
            stop_at: can_stop.then_some(target),
        })
    }
}

/// 0.01 mm to steps.
pub const fn steps(units: i32) -> i32 {
    units * STEPS_PER_UNIT
}

/// Steps to 0.01 mm, rounded to the nearest.
pub const fn units(steps: i32) -> i32 {
    (steps + STEPS_PER_UNIT / 2).div_euclid(STEPS_PER_UNIT)
}
