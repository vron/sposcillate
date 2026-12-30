//! Everything that depends on the machine or on taste. Change it here.

// ---- The machine

/// Steps the card sends per motor turn. The old driver must be set to the same.
pub const STEPS_PER_MOTOR_TURN: i32 = 200 * MICROSTEPS;
pub const MICROSTEPS: i32 = 8;
/// NMRV030 worm gearbox.
pub const GEAR_RATIO: i32 = 10;
/// One turn of the lift shaft moves the spindle this far.
pub const UM_PER_SHAFT_TURN: i32 = 2000;
/// Turn this around if the spindle goes down when it should go up.
pub const UP_IS_DIR_HIGH: bool = true;

/// Heights are counted in units of 0.01 mm.
pub const STEPS_PER_UNIT: i32 = STEPS_PER_MOTOR_TURN * GEAR_RATIO / (UM_PER_SHAFT_TURN / 10);
pub const UNITS_PER_MM: i32 = 100;

// ---- Height switches
// The machine's switches conduct until they are pressed (its owner, 2026-12-30). See `t` in software/README.md for a test.

/// `true` if a switch connects its wire to 0 V until it is pressed (normally closed).
/// Then a broken wire also stops the motor.
pub const LOW_AND_HIGH_CLOSED_UNTIL_PRESSED: bool = true;
pub const EMERGENCY_CLOSED_UNTIL_PRESSED: bool = true;
pub const SWITCH_STEADY_MS: u32 = 5;

// ---- Motion, in units of 0.01 mm

/// 2 shaft turns per second. The motor has little force left above this.
pub const MAX_SPEED: i32 = 400;
/// Speed when the knob moves the spindle.
pub const MOVE_SPEED: i32 = 300;
/// Per second, every second.
pub const ACCELERATION: i32 = 800;
/// Used when a height switch is reached.
pub const STOP_ACCELERATION: i32 = 4000;

// ---- Oscillation

pub const START_LOW: i32 = 0;
pub const START_HIGH: i32 = 2500;
pub const START_SPEED: i32 = 200;
pub const MIN_SPEED: i32 = 25;
pub const SPEED_PER_CLICK: i32 = 25;
/// The turning points are at least this far apart.
pub const MIN_STROKE: i32 = 100;

// ---- Knob

pub const UNITS_PER_CLICK: i32 = 10;
/// While the knob is turned fast.
pub const UNITS_PER_FAST_CLICK: i32 = 100;
/// The knob has 20 clicks per turn and may be turned once per second, which is 50 ms per click.
pub const FAST_CLICK_MS: u32 = 70;
pub const HOLD_MS: u32 = 1000;
/// `false` if clockwise counts down.
pub const CLOCKWISE_IS_UP: bool = true;

// ---- Motor current
// The sense resistors on the card limit it to 3.06 A rms, whatever is written here.

/// While moving, in mA rms. 2 A gives an estimated 7 to 12 Nm at the lift shaft, and less near the
/// top speed; the lift needs about 6. The card doesn't notice lost steps. The printed adapter
/// has not been tested, so raise this with care.
pub const RUN_MA: u32 = 2000;
/// Standing still. The machine's own lift screw holds the spindle, also with the motor off.
pub const HOLD_MA: u32 = 600;
/// Quiet mode below this speed, stronger mode above. In 0.01 mm per second. The change gives a jerk
/// if the motor turns faster than some tens of turns per minute; this is 30.
pub const QUIET_BELOW: i32 = 10;

// ---- Supply, in mV

/// Below this the motor stays off, for example when only USB is connected.
pub const SUPPLY_MIN_MV: u32 = 40_000;
/// The supply is set too high: 48 V is right, and 50 V the limit.
pub const SUPPLY_MAX_MV: u32 = 51_000;
/// While the motor moves, since it may push the voltage up when it brakes.
pub const SUPPLY_MAX_MOVING_MV: u32 = 56_000;

// ---- Display

/// 0 to 7.
pub const BRIGHTNESS: u8 = 2;
/// Which register each digit has, from the left.
pub const DIGIT_REGISTERS: [u8; 6] = [2, 1, 0, 5, 4, 3];
/// `true` if the digits stand on their head.
pub const DISPLAY_UPSIDE_DOWN: bool = false;
