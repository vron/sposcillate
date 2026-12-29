# 3D model

The machine's front, the drive, the box, the card and the wires, built by script with
[build123d](https://build123d.readthedocs.io).

```sh
./build           # everything, about ten seconds
./build --quick   # only the viewer
```

It needs [uv](https://docs.astral.sh/uv/), which fetches Python and the packages by itself. The results land in `out/`:

| File | Use |
|---|---|
| `viewer.html` | Open in a browser: turn, cut, measure, hide parts. One file, works without a network |
| `sposcillate.step` | The whole model with names and colours, for Onshape, Fusion, FreeCAD and the like |
| `stl/*.stl` | The printed parts, lying on the print bed |
| `report.md` | Sizes of the printed parts, and parts that run into each other |

The build fails if a shape is broken or if two parts collide.

## Changing something

| File | Holds |
|---|---|
| `dimensions.py` | Every size, and whether it is measured, from a drawing, estimated or our own draft. Start here |
| `parts.py` | Machine, gearbox, motor, supply, printed parts, screws |
| `card.py` | The card, the display and the knob |
| `wires.py` | Cables and wires, as points along their route |
| `assembly.py` | The list of parts: name, group, colour, source, and which ones are printed |
| `viewer.py`, `viewer_template.html` | The viewer. The cut and the measuring follow the one in [trebodar](https://github.com/vron/trebodar) |

Axes, seen from the front of the machine: x to the right, y into the machine, z up. The origin is on the lift shaft's
axis, at the front face of the white plate.

## How far the drive sticks out

The NMRV030 has a hole through it instead of a shaft, so it can sit right in front of the lift shaft: its round face lies on
the plywood, milled down to 5 mm. It is 63 mm deep, which puts the front of the hood 54.5 mm in front of the plywood. A metal
adapter goes from the lift shaft (18 mm, with a cross pin) into the gearbox's 14 mm hole.

## The card

There is no KiCad board for this card yet, so the card is a mock-up from the placement draft: true sizes, simple shapes.
When there is a board, set `KICAD_PCB` in `card.py`. The build then has KiCad (`kicad-cli`) export it with its components,
and the box, the wires, the display and the knob stay. The board's front in KiCad is the side with the display. The
wires end where the mock-up has its plugs, so check those points in `wires.py`.

## How far to trust it

- The **shaft adapter** between the lift shaft and the gearbox, and the **sleeve** from the 8 mm motor shaft to the gearbox's
  11 mm hole, are placeholders, not designs.
- The gearbox is from the shop's drawing. Its depth, 63 mm, is from another maker's NMRV030. Measure it when it arrives.
- The **printed parts** are rough versions. They have not been printed. The build fails if one is larger than the owner's
  printer, 250 × 250 mm.
- The **plywood** is 18 mm, milled down to 5 mm behind the box and the drive. Its outline is only a guess.
- The machine around the lift shaft is partly read from photos. Click a part in the viewer to see its source.
- Screws are drawn without thread.
