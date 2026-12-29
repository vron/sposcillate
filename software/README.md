# Firmware

Runs on the processor of the [card](../hardware/card/README.md), an STM32F072. Written in Rust with [Embassy](https://embassy.dev).

**Status: it builds and it is tested on a computer, also in an emulated processor. It has never run on a real card**, since none has been made yet.
What the knob and the display do is provisional, see [below](#using-it).

## Load it

You need a computer and a USB-C cable. Nothing else is needed on the card, since the chip's own loader does the work.

1. Install [Rust](https://rustup.rs) and `dfu-util` (Mac: `brew install dfu-util`, Debian or Ubuntu: `apt install dfu-util`).
   The right Rust version is fetched by itself, from [rust-toolchain.toml](rust-toolchain.toml).
2. **Unplug the machine from the mains.** USB alone powers the processor. The display is dark without the 48 V.
3. Connect the USB cable to the card, and run in this folder:

   ```sh
   cargo run --release
   ```

4. When it asks: hold BOOT, press and release RESET, let go of BOOT.
5. A green lamp on the card blinks once per second: the firmware runs. Take the cable out.

Windows needs the WinUSB driver for the chip's loader before `dfu-util` finds it; [Zadig](https://zadig.akeo.ie) installs it.

## Settings to check on the machine

They are all in [logic/src/config.rs](logic/src/config.rs). Change, then load again.

| Setting | How to check |
|---|---|
| `LOW_AND_HIGH_CLOSED_UNTIL_PRESSED`, `EMERGENCY_CLOSED_UNTIL_PRESSED` | See the test below |
| `UP_IS_DIR_HIGH` | Turn the knob clockwise. If the spindle goes down, change it |
| `RUN_MA` | Motor current, 2,000 mA at first. Raise it if the motor loses steps. The card's limit is 3,060 mA |
| `DISPLAY_UPSIDE_DOWN` | If the digits stand on their head |
| `START_LOW`, `START_HIGH`, `START_SPEED` | Oscillation when the power comes on |

### Test of the height switches

Hold the knob in while the 48 V comes on. The motor stays off, and the display shows `t` and one
place per switch: low, high, emergency low, emergency high.

- **A dash**: the switch connects its wire to 0 V.
- **A digit**, 1 to 4: the wire is open.

Press each switch by hand. `t ----` when nothing is pressed means that the switches are closed until pressed, and the settings
are right as they are. If a digit goes away when you press its switch, set that pair to `false`. A digit that never changes is a
broken wire. End the test by switching the power off.

## Using it

**Provisional, for the first tests.** All of it is in [logic/src/ui.rs](logic/src/ui.rs).

| Page | Display | Turning the knob |
|---|---|---|
| Height, in mm | `  12.50` | Moves the spindle, 0.1 mm per click, 1 mm when turned fast |
| Lower turning point | `L  0.00` | Sets it |
| Upper turning point | `U 25.00` | Sets it |
| Speed, in mm/s | `S  2.00` | Sets it |

- **Short press**: next page.
- **Hold one second** on the height page: the present height becomes zero.
- **Hold one second** on another page: oscillation starts. Turning then changes the speed, and any press stops it.

The height is zero wherever the spindle stands when the power comes on, and nothing is remembered when it goes off.

The upper and lower height switches stop the motor, which can then go back the other way. The oscillation turns around on them.
An emergency switch turns the motor off until the power has been off.

| Display | Meaning |
|---|---|
| `LO U` | The 48 V is missing or below 40 V. Goes away by itself |
| `HI U` | More than 53 V. Turn the supply down to 48 V |
| `Err  1` | The motor driver doesn't answer |
| `Err  2` | Short circuit in the motor or its cable |
| `Err  3` | The motor driver is too hot |
| `Err  4` | The motor driver lost its power and started again |
| `LOC  L`, `LOC  H` | The lower or upper emergency switch was reached |

An emergency switch that is still pressed keeps the motor off after a restart too, and the worm gear can't be turned by hand
from the shaft. To get away: loosen the threaded rod in the oak block that presses the switch, drive the spindle back with the
knob, and set the rod as it was. Find out why the ordinary height switch didn't stop it before that.

## Build and test

```sh
cargo test-logic         # the rules and a simulated lift, on your computer
cargo build --release    # the firmware
```

| Where | What |
|---|---|
| `logic/` | Everything that can be tested without the card: motion, user interface, driver settings |
| `src/` | The pins, the step timer, the display and the driver chip |
| `chip-test/` | Runs the finished firmware in an emulated processor with a simulated card around it |

For the last one, install [Renode](https://renode.io) and run `chip-test/run.py`. It checks what the display shows, how many steps are sent and how fast, the
height switches, the driver's settings and what happens on errors. It takes a few minutes. It says nothing about voltages, noise and the motor.

A 3-wire debug probe (ST-Link or similar) can be used through the holes marked J7, for example with [probe-rs](https://probe.rs).

## With the old driver

If the driver on the card fails, a JMC 2DM542-06 can take over, see [the card](../hardware/card/README.md#if-the-driver-on-the-card-fails). Load
this instead:

```sh
cargo run --release --features old-driver
```

Set the old driver's switches to 1,600 steps per turn and a current that suits the motor, at most 3 A rms (4.2 A peak).

## How it works

- Every millisecond the firmware reads the switches, the knob and the supply, asks the user interface where the spindle
  should be, and gives the step timer a speed. Steps are made by the timer, so they are even.
- 80 steps move the spindle 0.01 mm. The top speed is 4 mm/s, two turns of the lift shaft per second.
- A watchdog restarts the chip if the firmware hangs. The motor driver is off during a restart.
