# Sposcillate

Raises and lowers the spindle of an SCM woodworking machine with a motor. It moves the spindle to a set height, or steadily
up and down (oscillation). One knob and one display on the front of the machine control it.

![The box on the machine](mechanical/pictures/closed.png)

## Status

**Designed, not built yet.** Everything needed to order, print and build it is here, but nothing has been tried in reality. An independent review on 2026-12-30 led to several changes. Last updated 2026-12-30.

| Part | State |
|---|---|
| [Box, lid, adapter, plywood](mechanical/README.md) | First versions, ready for test prints. Not printed yet |
| [Parts to buy](hardware/bom.csv) | Listed |
| [Assembly](mechanical/assembly.md) | Written from the model, not tried |
| [Circuit card](hardware/card/README.md) | Schematic, board and order files for JLCPCB. Passes KiCad's checks. Never made |
| [Firmware](software/README.md) | Tested on a computer and in an emulated processor. What the knob and display do is provisional |

Still open: the outline of the plywood, and the [list of things to measure](mechanical/README.md#before-you-print) on the machine, the gearbox and the display. **Don't print the box before that.** The card doesn't depend on any of it.

## Building one

1. Read [hardware](hardware/README.md) and order what is in the [parts list](hardware/bom.csv).
2. Order the [card](hardware/card/README.md) from JLCPCB.
3. Go through the [list of things to measure](mechanical/README.md#before-you-print), then [print and mill](mechanical/README.md) the parts.
4. [Solder the knob on the card and wires to the display, and test it](hardware/card/README.md#solder-the-knob-and-wires-to-the-display).
5. Follow the [assembly](mechanical/assembly.md), which ends with the first start.

## How it works

```mermaid
flowchart LR
  mains[230 V] --> switch[Mains switch] --> psu[48 V supply]
  psu --> card[Card: processor<br/>and motor driver]
  knob[Knob] --> card
  limits[Height switches] --> card
  card --> display[Display]
  card --> motor[Stepper motor]
  motor --> gear[Worm gearbox 10:1] --> adapter[Printed adapter] --> shaft[Lift shaft<br/>2 mm per turn]
```

Everything sits in one printed box, let into a plywood front on the machine. The card hangs in the lid. The box has no fan, only air slots.

## Where things are

| Folder | What it holds |
|---|---|
| [hardware/](hardware/README.md) | The components with their sizes, the parts list, measurements and photos of the machine |
| [hardware/card/](hardware/card/README.md) | The circuit card |
| [mechanical/](mechanical/README.md) | What to print and mill, and the assembly steps |
| [model/](model/README.md) | The scripts that make the 3D model, the files to print and a viewer to turn, cut and measure in |
| [docs/references/](docs/references/README.md) | Manuals and drawings |
| [software/](software/README.md) | The firmware, in Rust: how to load, test and use it |

The old firmware, for an Arduino Nano, is in the history, for example in the branch `rewrite`.

## Safety

The box holds 230 V, and the motor can move the spindle without warning. Unplug the machine before opening it. The height
switches are read by the firmware, so they are not an emergency stop. The machine's red stop button cuts its incoming mains, so it stops the lift too,
but only if the lift's mains is [taken after the button](mechanical/assembly.md#6-mains).

## License

The firmware is under MIT or Apache 2.0, as stated in [Cargo.toml](software/Cargo.toml). The MIT text is in [LICENSE-MIT](LICENSE-MIT).
