# Mechanical

What to print and mill. How to put it together is in [assembly.md](assembly.md).

![The box without its lid](pictures/open.png)

Everything here is made by the scripts in [model](../model/README.md). Change a size there and run `model/build`; don't edit these files.

**Nothing has been printed or tried yet.** Do the [checks before printing](#before-you-print) first.

## Before you print

The gearbox's sizes come from drawings of similar ones. Measure the real one, and correct `model/dimensions.py` if it differs.

| Measure | Expected | In `dimensions.py` | Affects |
|---|---|---|---|
| Gearbox, between its two round faces | 63 mm | `GB_FACE_D` | Box and lid |
| Gearbox, output hole and key slot | 14 mm; 5 mm wide, 9.3 mm from the middle | `GB_OUT_D`, `GB_KEY_W`, `GB_KEY_TOP` | Shaft adapter |
| Gearbox, input hole and key slot | 11 mm; 4 mm wide | `GB_IN_D`, `GB_IN_KEY_W` | Sleeve |
| Gearbox, depth of the input hole | More than 20 mm | | Whether the motor fits |
| Display, its holes and outline | 84 × 20 mm; 90 × 26 mm | `DISPLAY_HOLES` | Lid and card |

If the input hole is 8 mm, the sleeve isn't needed.

## Printed parts

The files lie the right way up on the bed. The box needs a printer with at least 250 × 250 mm. The settings are suggestions.

| File | Size on the bed, mm | Material | How it lies | Settings |
|---|---|---|---|---|
| [box](stl/box.stl) | 186 × 248 × 70 | PETG or ASA | Back down | 4 walls, 20 % infill. Support only in the hole for the mains switch |
| [front-panel](stl/front-panel.stl) | 186 × 248 × 13 | PETG or ASA | Front down | 4 walls, 20 % infill, no support |
| [knob](stl/knob.stl) | 80 × 80 × 18 | PETG or ASA | Face down | 4 walls, no support |
| [shaft-adapter](stl/shaft-adapter.stl) | 37 × 37 × 90 | Carbon fibre nylon, such as Bambu PAHT-CF | Standing on its wide end | Solid, with a brim and no support. Dry the filament first |
| [motor-sleeve](stl/motor-sleeve.stl) | 13 × 11 × 18 | Same as the adapter | Standing | Solid |

- Not PLA: the inside can get about 45 °C warmer than the room.
- First print the sleeve, and cut the adapter in the slicer to test only its two ends. They have to fit the gearbox and the lift shaft.
- The shaft adapter carries the whole load. It is strong enough at the 6 Nm measured on the machine, but tight if the motor stalls
  at full current. Limit the motor current, or have the part made in metal. The numbers are in [model](../model/README.md).
- The M3 screws cut their own thread in 2.6 mm holes. No inserts.

## Plywood

[plywood.dxf](plywood.dxf) is in mm and seen from the front, with zero at the lift shaft's middle. The plywood is 18 mm.

| Layer | What to do |
|---|---|
| `POCKET_13_DEEP` | Mill 13 mm down from the front, so that 5 mm is left. The box sits here |
| `ISLAND_8_DEEP` | Inside that pocket, mill only 8 mm down, so that 10 mm is left. The gearbox lies on it |
| `SUPPLY_SCREWS_15_DEEP` | Two 10 mm pockets, 2 mm deeper than the big pocket, so 3 mm is left. Room for the heads of the supply's screws |
| `HOLES_THROUGH` | Lift shaft 48 mm, gearbox 4 × 6.6, box 6 × 5.5, mains cable 9 and height switch cable 7 |
| `OPENING_THROUGH` | For the emergency stop. Read from a photo, so measure it |
| `OUTLINE_GUESS` | The outline is not decided. Fit it to the machine |

The white steel plate behind needs the same small holes. Use the milled plywood as a drilling template.
