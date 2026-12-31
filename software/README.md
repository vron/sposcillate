# Firmware

Runs on the processor of the [card](../hardware/card/README.md), an STM32F072. Written in Rust with [Embassy](https://embassy.dev).

**Status: it builds and it is tested on a computer, also in an emulated processor. It has never run on a real card**, since none has been made yet.
What the knob and the display do is provisional, see [below](#using-it).

## Load it

You need a computer and a USB-C cable, C to C or A to C. No programmer: the chip's own loader does the work.

1. Install [Rust](https://rustup.rs) and `dfu-util` (Mac: `brew install dfu-util`, Debian or Ubuntu: `apt install dfu-util`).
   The right Rust version is fetched by itself, from [rust-toolchain.toml](rust-toolchain.toml).
2. Put the cable in the socket on the left side of the box. The box stays closed, and the mains may be on or off.
   USB alone powers the processor, but the display is dark without the 48 V.
3. In this folder:

   ```sh
   cargo run --release
   ```

The card switches the motor off, shows `LOAd`, takes the new firmware and starts it. A green lamp on the card blinks once per second when
it runs. The height and the settings stay as they were.

**The first time, and if the firmware on the card doesn't run,** the card can't start its loader by itself. Unplug the mains, take the lid off, and connect USB.
Run the same command, hold BOOT, press and release RESET, and let go of BOOT.

If the computer doesn't find the card in its loader, try another USB port or a USB hub; ST knows of computers that need it.

On Windows, `flash.sh` doesn't run: build with `cargo build --release` and give the commands in it by hand. Windows also needs the WinUSB driver before `dfu-util` finds the card, both for *Sposcillate* and for the chip's loader (*STM32 BOOTLOADER*);
[Zadig](https://zadig.akeo.ie) installs it.

## See what it does

The same cable carries messages, also while the machine runs. The card shows up as a serial port, at any speed. On a Mac or Linux:

```sh
./watch.sh
```

```
Sposcillate 0.4.0. Last start: power on.
   12.4 s  48.0 V  at 0.000 mm  motor on  driver 80000000
   13.1 s  48.1 V  at 0.012 mm, going to 0.500  motor on  driver 00140000
   20.7 s  47.9 V  at 0.500 mm  motor off: emergency switch high  [high]  [emergency high]  driver 80000000
```

A line comes once per second, five times per second while the motor turns, and at once when something changes. Switches that are pressed
stand in brackets. The last number is the driver chip's own status, the register DRV_STATUS in its data sheet.
`(not sure)` after the height is the display's `?`, see [below](#the-height-is-remembered). `NOT SAVED` means that the chip's memory failed.
"Last start" tells if the firmware hung or had a fault, and then in which line.

- **Keep the lid on while the mains is connected.** The supply has open 230 V terminals.
- The computer and the card share 0 V. The supply keeps that apart from the mains, so this is safe, but motor noise can break the
  connection. A laptop on battery is best, or a USB isolator.
- Nothing you send can move the motor. The only request the card obeys is to load firmware.

## Settings to check on the machine

They are all in [logic/src/config.rs](logic/src/config.rs). Change, then load again.

| Setting | How to check |
|---|---|
| `LOW_AND_HIGH_CLOSED_UNTIL_PRESSED`, `EMERGENCY_CLOSED_UNTIL_PRESSED` | See the test below |
| `UP_IS_DIR_HIGH` | Turn the knob clockwise. If the spindle goes down, change it |
| `RUN_MA` | Motor current, 2,000 mA at first. Raise it if the motor loses steps. The card's limit is 3,060 mA |
| `DISPLAY_UPSIDE_DOWN` | If the digits stand on their head |
| `START_LOW`, `START_HIGH`, `START_SPEED` | Oscillation on a new card. After that it remembers yours |

### Test of the height switches

Unplug USB first, and wait until the lamps on the card are out: the test only starts if the knob is held in when the processor starts, and USB alone keeps it running.
Then hold the knob in while the 48 V comes on. The motor stays off, and the display shows `t` and one
place per switch: low, high, emergency low, emergency high.

- **A dash**: the switch connects its wire to 0 V.
- **A digit**, 1 to 4: the wire is open.

Press each switch by hand. `t ----` when nothing is pressed means that the switches are closed until pressed, and the settings
are right as they are. The machine's switches work like that. If a digit goes away when you press its switch, set that pair to `false`. A digit that never changes is a
broken wire. End the test by switching the power off.

## Using it

**Provisional, for the first tests.** All of it is in [logic/src/ui.rs](logic/src/ui.rs).

| Page | Display | Turning the knob |
|---|---|---|
| Height, in mm | `  12.50` | Moves the spindle, 0.1 mm per click, 1 mm when turned fast |
| Lower turning point | `L  0.00` | Sets it |
| Upper turning point | `U 25.00` | Sets it |
| Speed, in mm/s | `S  2.00` | Sets it |
| Check of the height | `CHEC` | Nothing |

- **Any press while the spindle moves** stops it.
- **Short press**: next page.
- **Hold one second** on the height page: the present height becomes zero.
- **Hold one second** on the check page: the [check](#check-the-height) starts, and the spindle moves.
- **Hold one second** on another page: oscillation starts. Turning then changes the speed.

### The height is remembered

The height, the turning points, the speed and the place of the lower switch are saved when the spindle has stood still for a second, and when the power goes. Nothing moves by itself when the power comes back.

**A `?` before the height means: check it before you trust it.** It shows

- on a new card, until you set the zero
- when the motor was switched off while the spindle moved, by the red stop, a power failure or an error. The height is then normally right within a few hundredths of a millimetre, but nobody has measured that yet
- when the firmware had no chance to save during a movement. The height can then be wrong by the whole movement.

A new zero or a check takes it away.

**The card counts the steps that it sends. It can't see the spindle.** If the motor has lost steps, or somebody has turned the lift shaft with the power off, the height is wrong **without** a `?`. A check finds that too.

### Check the height

**The spindle goes all the way down to the lower height switch**, so make sure that nothing is in the way. Go to `CHEC` and hold the knob for a second. It goes down, measures slowly where the switch opens, and comes
back. A press stops it.

- **The first time** it only remembers where the switch is, so set the zero and do this once when the machine is new.
- **Later** it corrects the height, and shows by how much for three seconds: `d -0.03`. A large number means lost steps, or that the switch or its rod has moved. In the second case set the zero again, and check once more.
- `CHEC E`: the switch wasn't found or didn't let go, or there is nothing to compare with. Set the zero first, then check.

If you set the zero while a `?` shows, the place of the switch is forgotten. Do a check afterwards, to learn it again.

The upper and lower height switches stop the motor within 0.25 mm, whatever the knob does, and it can then only go back the other way. The oscillation turns around on them, and
ends if there is no way back. If both wires are open, nothing moves.
An emergency switch turns the motor off until the power has been off.

| Display | Meaning |
|---|---|
| `LO U` | The 48 V is missing or below 40 V. Goes away by itself |
| `LOAd` | New firmware is being loaded |
| `HI U` | More than 51 V (56 V while moving). Turn the supply down to 48 V |
| `Err  1` | The motor driver doesn't answer |
| `Err  2` | Short circuit in the motor or its cable. If there is none, see [below](#if-the-motor-driver-misbehaves) |
| `Err  3` | The motor driver is too hot |
| `Err  4` | The motor driver lost its power and started again |
| `Err  5` | The motor driver switched the motor off by itself, for example because of its own gate supply |
| `LOC  L`, `LOC  H` | The lower or upper emergency switch was reached |

An emergency switch that is still pressed keeps the motor off after a restart too. To get away: loosen the threaded rod in the oak block that presses the
switch, drive the spindle back with the knob, and set the rod as it was. Find out why the ordinary height switch didn't stop it before that.

### If the motor driver misbehaves

Neither is expected. Both are settings of the driver chip, in `settings()` in [logic/src/tmc.rs](logic/src/tmc.rs). Change one, then load again.

- **`Err  2` without a short circuit.** Measure for a short first, with the power off: between the four motor wires and 0 V, and in the motor plug. If there is none, let the chip wait longer before it looks:
  in register `0x09`, SHORT_CONF, add `1 << 18` (`shortdelay`).
- **The motor hums, or its current is wrong, when it stands still or turns slowly.** Shorten the time during which the chip ignores the current after switching (`TBL`): in register `0x6C`, CHOPCONF, change
  `0x0001_00C5` to `0x0000_80C5`, and if that isn't enough to `0x0000_00C5`. The test further down in the file and the chip test expect the old value, so change it there too.

## Build and test

```sh
cargo test-logic         # the rules and a simulated lift, on your computer
cargo build --release    # the firmware
```

| Where | What |
|---|---|
| `logic/` | Everything that can be tested without the card: motion, user interface, driver settings |
| `src/` | The pins, the step timer, the display, the driver chip and USB |
| `chip-test/` | Runs the finished firmware in an emulated processor with a simulated card around it |

For the last one, install [Renode](https://renode.io) **1.16.0** (newer ones, up to 1.17.1, don't work) and run `chip-test/run.py`. It checks what the display shows, the way into the loader, how many steps are sent and how fast, the
height switches also while the knob is turned, the driver's settings, what is remembered when the power goes, also in the middle of a movement, and what happens on errors. It takes ten minutes or so. It says nothing about voltages, noise and the motor, and
the USB messages have not been tried on a real chip.

A debug probe is not needed. If you want one, for example an ST-Link with [probe-rs](https://probe.rs), solder wires to the holes marked SWD (J7) and
work with the mains unplugged. Stopping the processor stops the steps, and the watchdog restarts the card 0.2 s later.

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
- The limit at the height switches is in the planner (`logic/src/motion.rs`), below the user interface, so a new interface can't get past it.
- 80 steps move the spindle 0.01 mm. The top speed is 4 mm/s, two turns of the lift shaft per second.
- USB has lower priority than the steps. The card's USB code runs whether or not a cable is connected.
- The height is kept in the last 16 KB of the chip's own flash, see [logic/src/memory.rs](logic/src/memory.rs). Before a movement it writes that the height is about to change, so a start without a proper save shows the `?`.
  The chip is made for 10,000 erasures of each page, which is enough for about 3 million movements.
- The 48 V is measured every millisecond, at the capacitors on the card. Two values in a row below 40 V switch the motor off, and then the height is saved. That takes about 1 ms, and the capacitors last for an estimated 100 ms or more, see [power_loss.py](../hardware/card/simulation/power_loss.py).
- A watchdog restarts the chip if the firmware hangs. The motor driver is off during a restart.
