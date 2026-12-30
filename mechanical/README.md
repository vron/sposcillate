# Mechanical

What to print and mill. How to put it together is in [assembly.md](assembly.md).

![The box without its lid](pictures/open.png)

Everything here is made by the scripts in [model](../model/README.md). Change a size there and run `model/build`; don't edit these files.

**Nothing has been printed or tried yet.** Do the [checks before printing](#before-you-print) first.

## Before you print

Correct `model/dimensions.py` where something differs, and run `model/build`. Take off the machine's white cover, the old control box and the old drive first.

| Measure | Expected | In `dimensions.py` | Why |
|---|---|---|---|
| **Machine** | | | |
| Free height above the middle of the lift shaft | At least 45 mm | `BOX_Z` | The box reaches 43.6 mm up. It can't go lower, because the gearbox fills it |
| The bare white plate: cut-outs and bolts, mostly behind the old control box | Steel at all [six screws](white-plate-holes.dxf) | `PLATE_SCREWS` in `parts.py` | They are placed after a photo |
| Left edge of the large opening, from the lift shaft | 32 mm to the right | `front_plate` in `parts.py` | Two screws and the mains cable stand close to it |
| The half-round opening with a bolt, low on the plate | x −108 to −57, z −226 and down | `half_round` in `parts.py` | The plywood leaves it free |
| The plate's round hole and side lobes | 48 mm | `PLATE_HOLE_D` | The adapter turns in it |
| Place and size of the red stop button's plate | 110 mm right of the shaft | `emergency_stop` in `parts.py` | Opening in the plywood |
| How far one can reach behind the plate | | | For the two cables |
| Height switches: contact with nothing pressed | Closed | | The heat guard needs it |
| Does the spindle stay up by itself, and is there a height clamp? | Stays; none | | The gearbox doesn't hold it |
| 230 V for the lift, with the red stop button pressed | Dead, both L and N | | The button cuts the machine's incoming mains. The lift must be connected after it |
| Which supply feeds the lift today, and from where | LRS-150F-48 | | The one seen in the machine's opening looks like another type |
| **Gearbox** | | | |
| Between its two round faces | 63 mm | `GB_FACE_D` | Box and lid |
| Across the body, and from the output hole to the top | 80 mm; 40 mm | `GB_W`, `GB_FAR` | The box fits up to 40.5 mm above the hole |
| Output hole and key slot | 14 mm; 5 mm wide, 9.3 mm from the middle | `GB_OUT_D`, `GB_KEY_W`, `GB_KEY_TOP` | Shaft adapter |
| Input hole and key slot | 11 mm; 4 mm wide | `GB_IN_D`, `GB_IN_KEY_W` | Sleeve |
| Depth of the input hole | More than 20 mm | | Whether the motor fits |
| M6 threads in the round face | 65 mm apart, 11 mm deep | `GB_BOLT_CIRCLE`, `GB_BOLT_DEEP` | The four gearbox screws |
| Thickness of the motor flange, here and on the motor | 6.5 mm; 9 mm | | Length of the M4 screws |
| **Other** | | | |
| Display, its holes and outline | 84 × 20 mm; 90 × 26 mm | `DISPLAY_HOLES` | Lid and card |
| The plywood's real thickness | 18 mm | `WOOD_T` | How deep to mill |

If the input hole is 8 mm, the sleeve isn't needed.

## Printed parts

The files lie the right way up on the bed. The box needs a printer with at least 250 × 250 mm. The settings are suggestions.

| File | Size on the bed, mm | Material | How it lies | Settings |
|---|---|---|---|---|
| [box](stl/box.stl) | 211 × 248 × 70 | ASA | Back down | 4 walls, 20 % infill. Support only in the hole for the mains switch |
| [front-panel](stl/front-panel.stl) | 211 × 248 × 13 | ASA | Front down | 4 walls, 20 % infill, no support |
| [knob](stl/knob.stl) | 80 × 80 × 18 | PETG or ASA | Face down | 4 walls, no support |
| [shaft-adapter](stl/shaft-adapter.stl) | 37 × 37 × 90 | Carbon fibre nylon, such as Bambu PAHT-CF | Standing on its wide end | Solid, with a brim and no support. Dry the filament first |
| [motor-sleeve](stl/motor-sleeve.stl) | 13 × 11 × 18 | Same as the adapter | Standing | Solid |
| [centring-ring](stl/centring-ring.stl) | 48 × 48 × 26 | Anything | Wide end down | A tool for drilling the white plate, not part of the machine |

- ASA, flame-retardant if you can get it. Rough estimates put the inside 30 to 40 °C above the room while oscillating and 45 to 55 °C at the hardest use, which
  is where PETG starts to soften. Not PLA at all. A 70 °C thermal switch stops the motor if it gets too hot.
- First print the sleeve, and cut the adapter in the slicer to test only its two ends. They have to fit the gearbox and the lift shaft.
- The shaft adapter carries the whole load. It is strong enough at the 6 Nm measured on the machine, but tight if the motor stalls
  at full current. Limit the motor current, or have the part made in metal. The numbers are in [model](../model/README.md).
- The M3 screws cut their own thread in 2.6 mm holes. No inserts.

## Plywood

[plywood.dxf](plywood.dxf) is in mm and seen from the front, with zero at the lift shaft's middle. The plywood is 18 mm.

| Layer | What to do |
|---|---|
| `POCKET_13_DEEP` | Mill 13 mm down from the front, so that **5.0 mm** is left. The box sits here |
| `ISLAND_8_DEEP` | Inside that pocket, a round island milled only 8 mm down, so that **10.0 mm** is left. The gearbox lies on it, and this decides how it meets the lift shaft |
| `FROM_THE_BACK_5_DEEP` | From the other side: a round pocket for the [gearbox plate](#gearbox-plate), which must lie flush. Turn the drawing over |
| `SUPPLY_SCREWS_15_DEEP` | Two 10 mm pockets, 2 mm deeper than the big pocket, so 3 mm is left. Room for the heads of the supply's screws |
| `HOLES_THROUGH` | Lift shaft 48 mm, gearbox 4 × 6.6, mounting screws 6 × 6, two of 30 for the cable glands' nuts and one of 20 for the earth screw |
| `OPENING_THROUGH` | For the emergency stop, and a half-round one at the lower edge. Read from a photo, so measure them |
| `OUTLINE_GUESS` | The outline is not decided. Fit it to the machine |

Plywood is seldom exactly 18 mm. What matters is what is left, not how deep you mill. Mill the 48 mm hole and the back's round pocket
in the same position as the rest, for example with two locating pins.

## Gearbox plate

[gearbox-plate.dxf](gearbox-plate.dxf): a disc of 5 mm aluminium, 80 mm across, with a 48 mm hole and four 6.6 mm holes countersunk for M6. It lies in the
plywood's back and carries the gearbox's screws, so that the gearbox can be fastened on the bench. Any shop that cuts aluminium can make it.

## White plate

[white-plate-holes.dxf](white-plate-holes.dxf), seen from the front: seven M5 threads (drill 4.2) and two 12 mm holes with rubber grommets. The milled plywood is the
drilling template; the [centring ring](stl/centring-ring.stl) puts it in the right place on the lift shaft.
