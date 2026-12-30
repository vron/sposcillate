# 3D model

The machine's front, the drive, the box, the card and the wires, built by script with
[build123d](https://build123d.readthedocs.io).

```sh
./build           # everything, about half a minute
./build --quick   # only the viewer
```

It needs [uv](https://docs.astral.sh/uv/), which fetches Python and the packages by itself. The results land in `out/`,
and what is printed and milled in [mechanical](../mechanical/README.md), which is in git:

| File | Use |
|---|---|
| `viewer.html` | Open in a browser: turn, cut, measure, hide parts. One file, works without a network |
| `sposcillate.step` | The whole model with names and colours, for Onshape, Fusion, FreeCAD and the like |
| `../mechanical/stl/*.stl` | The printed parts, lying on the print bed |
| `../mechanical/*.dxf` | The plywood, the gearbox plate and the holes in the white plate, in 2D |
| `report.md` | Sizes of the printed parts, and parts that run into each other |

The build fails if a shape is broken or if two parts collide.

## Changing something

| File | Holds |
|---|---|
| `dimensions.py` | Every size, and whether it is measured, from a drawing, estimated or our own draft. Start here |
| `parts.py` | Machine, gearbox, motor, supply, printed parts, screws |
| `board.py`, `card.py` | The card, read from the KiCad board, with the display and the knob |
| `wires.py` | Cables and wires, as points along their route |
| `assembly.py` | The list of parts: name, group, colour, source, and which ones are printed |
| `viewer.py`, `viewer_template.html` | The viewer. The cut and the measuring follow the one in [trebodar](https://github.com/vron/trebodar) |

Axes, seen from the front of the machine: x to the right, y into the machine, z up. The origin is on the lift shaft's
axis, at the front face of the white plate.

## The box and the drive

Everything sits in one box, let into the plywood, which is milled down to 5 mm behind it and to 10 mm under the gearbox. The
gearbox decides the depth: it is 63 mm deep and lies on those 10 mm, so the box's front is 59.5 mm in front of the plywood.
The 10 mm leave room for the shaft adapter's transition. The box has a round hole in its back where the gearbox lies on the wood.
An aluminium disc in the wood's back carries the gearbox's four countersunk screws, so box, gearbox, motor and supply are put together on the bench. Six M5
screws from inside the box then hold it all on the white plate, in threads cut there. The holes have play, so the lift shaft centres the unit.

The motor points down from the gearbox, with the supply standing to the left of both. There are 25 mm below the supply, because its wires come in from that end.
The box is 211 mm wide and 247.8 mm high, just inside the owner's 250 mm printer. If the gearbox is up to 0.6 mm larger upwards it still fits; beyond that the box can grow
2 mm, or its floor can move up a little. The card carries the 80 mm knob, straight below the display, which is screwed to the lid by itself. The knob's rim
is 1.2 mm from the lid (the button travels 0.8), so that a knock on it lands on the lid and not on the encoder's solder joints. It hangs on the front panel in front of
the supply, so parts on its back must stay under 22 mm.

The **lid** has a frame that sits inside the box's walls. Seven countersunk M3 x 8 screws go into it from the sides
and the bottom, so none is seen from the front. No mains goes to it. Three cables do: 48 V, the motor and the height switches. Each ends in
a screw terminal block that pulls off the card's lower edge as a whole, with 2, 4 and 8 poles, so they can't be mixed up. Make these cables
about 15 cm longer than drawn, so that the lid can be turned over before the blocks are pulled off. Always switch off first: a
motor plug pulled under power can destroy the driver.

**Ribs** on the inside stiffen the walls and the lid (`SIDE_RIBS` and `front_panel`). They are 8 mm high where nothing is behind, and 2 to 3.4 mm beside the supply, the motor and
the gearbox. In front of the gearbox there is no room for any. A linear calculation with solid plastic, pushing with 50 N in one place at a time and the box's back held still, gave:

| Pushed at | Without wall ribs, mm | With, mm |
|---|---|---|
| Box, front edge of the left wall, middle | 6.0 | 3.7 |
| Box, front edge of the right wall, middle | 7.7 | 3.9 |
| Box, front edge of the top wall, middle | 5.3 | 1.9 |
| Box, front edge of the bottom, middle | 10.7 | 3.2 |
| Lid, middle | 2.4 | 1.1 |
| Lid, by the knob | 0.95 | 0.57 |
| Lid, over the gearbox | 0.65 | 0.61 |

The lid is off in the first four, so the closed box is stiffer still. The ribs add about 9 % plastic to the box and 10 % to the lid. A real print is softer than these numbers, so
only compare them with each other. "Without" for the lid means its first, sparser grid.

The **mains switch** is a Marquardt 1935.3112, which cuts both L and N. It sits in the box's right side, below the motor, and
needs about 35 mm behind the wall. Where its tabs sit is a guess.

The card's **USB-C socket** is reached through a 14 × 8 mm opening in the box's left side, so firmware can be loaded and debug
messages read with the box closed. The card sits 2.5 mm from that wall for this reason. The build stops if the socket isn't at that edge.

**Cooling** is by convection, without a fan: air comes in through slots in the bottom and leaves through slots high up on the
left side and beside the motor on the right. The gearbox blocks the air above the motor. The side slots slope outwards and down so that dust doesn't fall in. Two rough estimates give 30 to 40 °C above the room at 46 W (oscillating)
and 45 to 55 °C at 77 W (6 Nm at 2 turns per second), so print in ASA. A 70 °C thermal switch in the emergency switch circuit stops the motor. There is no dust filter: blow the slots clean now and then.

The **shaft adapter** goes from the lift shaft (18 mm, with a cross pin) into the gearbox's 14 mm hole. The thin end takes about
12 MPa in shear at 6 Nm, the torque measured at the lift shaft, and about 30 MPa at 15 Nm, roughly what the motor can give at
standstill. Bambu's carbon fibre nylon (PAHT-CF) takes 47 MPa in tension across the layers when dry, and less in shear, so limit
the motor current. An M5 bolt through it squeezes the layers together. Print it standing on its wide end, without support.

## The card

`board.py` reads the KiCad board, [hardware/card](../hardware/card/README.md), directly, so KiCad isn't needed. Every part becomes a plain
block with its true outline and place. Its height comes from the list in `card.py`; the build stops if a new kind of part is
missing there. It also stops if the card's size, screw holes or knob have moved, since the lid is drawn for them. The wires end
at the plugs' pins, wherever the board has them.

## How far to trust it

- The **shaft adapter** and the **motor sleeve** (8 to 11 mm) are first versions. The motor's shaft is
  completely round, so the sleeve is glued on over a small filed flat. At the motor's 2 Nm the glue carries about 1 MPa. Measure the gearbox's holes and key
  slots, and print short test pieces, first.
- The gearbox is from the shop's drawing. Its depth, 63 mm, is from another maker's NMRV030. Measure it when it arrives.
- The **printed parts** are rough versions. They have not been printed. The build fails if one is larger than the owner's
  printer, 250 × 250 mm.
- The **plywood** is 18 mm, milled down behind the box. Its outline is only a guess.
- The machine around the lift shaft is partly read from photos. Click a part in the viewer to see its source.
- Screws are drawn without thread.
