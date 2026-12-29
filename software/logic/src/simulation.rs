//! The user interface, the planner and a make-believe step timer, tested together.

use crate::config::*;
use crate::input::Press;
use crate::motion::{Order, Planner, steps, units};
use crate::screen::number;
use crate::ui::{Input, Output, Ui};

struct Machine {
    ui: Ui,
    planner: Planner,
    /// Steps. The height switches open at these.
    position: i32,
    low_switch: i32,
    high_switch: i32,
    order: Option<Order>,
    /// Part of a step, in millionths.
    phase: u64,
    last_up: bool,
    out: Option<Output>,
    fastest: u32,
}

impl Machine {
    fn new() -> Self {
        Self {
            ui: Ui::default(),
            planner: Planner::default(),
            position: 0,
            low_switch: steps(-5000),
            high_switch: steps(5000),
            order: None,
            phase: 0,
            last_up: true,
            out: None,
            fastest: 0,
        }
    }

    fn ms(&mut self, clicks: i32, press: Option<Press>) -> Output {
        // The timer's part since the last run.
        if let Some(o) = self.order {
            self.phase += u64::from(o.steps_per_second) * 1000;
            while self.phase >= 1_000_000 {
                self.phase -= 1_000_000;
                self.position += if o.up { 1 } else { -1 };
                if o.stop_at == Some(self.position) {
                    self.order = None;
                    self.phase = 0;
                    break;
                }
            }
        }
        let out = self.ui.update(Input {
            clicks,
            press,
            position: self.position,
            nearest_stop: self.planner.nearest_stop(self.position, true),
            is_moving: self.planner.is_moving(),
            at_low: self.position <= self.low_switch,
            at_high: self.position >= self.high_switch,
        });
        if out.set_zero {
            self.low_switch -= self.position;
            self.high_switch -= self.position;
            self.position = 0;
        }
        let before = self.order;
        let now = self
            .planner
            .update(self.position, out.target, out.speed, out.hard);
        if let Some(o) = now {
            assert!(o.steps_per_second <= steps(MAX_SPEED) as u32);
            if let Some(b) = before {
                assert!(b.up == o.up, "turned around without stopping");
                let change = (o.steps_per_second as i32 - b.steps_per_second as i32).abs();
                assert!(
                    change <= steps(STOP_ACCELERATION) / 1000 * 2,
                    "jerk of {change}"
                );
            }
            self.fastest = self.fastest.max(o.steps_per_second);
            self.last_up = o.up;
        }
        self.order = now;
        self.out = Some(out);
        out
    }

    fn wait(&mut self, ms: u32) {
        for _ in 0..ms {
            self.ms(0, None);
        }
    }

    fn press(&mut self, press: Press) {
        if press != Press::Down {
            self.ms(0, Some(Press::Down));
        }
        self.ms(0, Some(press));
    }

    fn turn(&mut self, clicks: i32, every_ms: u32) {
        for _ in 0..clicks.abs() {
            self.wait(every_ms - 1);
            self.ms(clicks.signum(), None);
        }
    }

    fn start(&mut self) {
        self.press(Press::Short);
        self.press(Press::Hold);
    }
}

#[test]
fn one_click_moves_a_tenth_of_a_millimetre() {
    let mut m = Machine::new();
    m.turn(1, 100);
    m.wait(500);
    assert_eq!(m.position, steps(10));
    assert_eq!(m.out.unwrap().digits, number(' ', 10));
    m.turn(-3, 100);
    m.wait(500);
    assert_eq!(m.position, steps(-20));
}

#[test]
fn fast_turning_moves_further_and_stops_exactly() {
    let mut m = Machine::new();
    m.turn(20, 20);
    m.wait(20_000);
    assert_eq!(m.position, steps(10 + 19 * 100));
    assert_eq!(m.fastest, steps(MOVE_SPEED) as u32);
    assert!(!m.planner.is_moving());
}

#[test]
fn turning_back_does_not_wait_for_the_old_target() {
    let mut m = Machine::new();
    m.turn(20, 20);
    m.wait(1000);
    let here = m.position;
    m.turn(-1, 100);
    m.wait(5000);
    assert!(
        (m.position - here).abs() < steps(100),
        "{} {here}",
        m.position
    );
}

#[test]
fn oscillates_between_the_turning_points() {
    let mut m = Machine::new();
    m.start();
    let (mut low, mut high, mut turns, mut up) = (0, 0, 0, true);
    for _ in 0..60_000 {
        m.ms(0, None);
        low = low.min(m.position);
        high = high.max(m.position);
        if m.last_up != up {
            up = m.last_up;
            turns += 1;
        }
    }
    assert_eq!((low, high), (steps(START_LOW), steps(START_HIGH)));
    // 25 mm at 2 mm/s, and a little for turning.
    assert_eq!(turns, 4);
    assert_eq!(m.fastest, steps(START_SPEED) as u32);
}

#[test]
fn any_press_stops_the_oscillation_at_once() {
    let mut m = Machine::new();
    m.start();
    m.wait(3000);
    let here = m.position;
    m.press(Press::Down);
    m.wait(200);
    assert!(!m.planner.is_moving());
    assert!(
        m.position - here < steps(10),
        "went on for {} units",
        units(m.position - here)
    );
    let here = m.position;
    m.ms(0, Some(Press::Short)); // letting go
    m.wait(3000);
    assert_eq!(m.position, here);
    // Letting go doesn't turn the page.
    assert_eq!(m.out.unwrap().digits, number(' ', units(here)));
}

#[test]
fn a_height_switch_stops_the_motor_but_lets_it_back() {
    let mut m = Machine::new();
    m.high_switch = steps(300);
    m.turn(20, 20);
    m.wait(5000);
    let over = m.position - m.high_switch;
    assert!(
        (0..=steps(15)).contains(&over),
        "{} units over",
        units(over)
    );
    m.turn(1, 100);
    m.wait(1000);
    assert_eq!(m.position - m.high_switch, over);
    m.turn(-5, 100);
    m.wait(1000);
    assert!(m.position < m.high_switch);
}

#[test]
fn oscillation_turns_at_a_height_switch() {
    let mut m = Machine::new();
    m.turn(50, 50);
    m.wait(5000);
    m.high_switch = steps(1000);
    m.low_switch = steps(200);
    assert_eq!(m.position, steps(500));
    m.start();
    let (mut low, mut high) = (i32::MAX, 0);
    for _ in 0..30_000 {
        m.ms(0, None);
        low = low.min(m.position);
        high = high.max(m.position);
    }
    assert!(
        (steps(1000)..steps(1015)).contains(&high),
        "{}",
        units(high)
    );
    assert!((steps(185)..=steps(200)).contains(&low), "{}", units(low));
}

#[test]
fn zero_is_set_only_when_still() {
    let mut m = Machine::new();
    m.turn(5, 100);
    m.press(Press::Hold);
    m.wait(1000);
    assert_eq!(m.position, steps(50));
    m.press(Press::Hold);
    assert_eq!(m.position, 0);
    m.wait(1000);
    assert_eq!(m.position, 0);
}

#[test]
fn turning_points_keep_their_distance() {
    let mut m = Machine::new();
    m.press(Press::Short);
    m.turn(100, 10);
    assert_eq!(m.out.unwrap().digits, number('L', START_HIGH - MIN_STROKE));
    assert_eq!(m.position, 0);
}

#[test]
fn speed_changes_while_it_oscillates() {
    let mut m = Machine::new();
    m.start();
    m.turn(20, 100);
    m.wait(2000);
    assert_eq!(m.fastest, steps(MAX_SPEED) as u32);
}
