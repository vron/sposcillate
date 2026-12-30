"""Build everything: `./build` (or `uv run build.py`). About half a minute. Results land in out/, the STL files in ../mechanical/stl/:

viewer.html        the model in a browser: turn, cut, measure. One file, works without a network
sposcillate.step   the whole model with names and colours, for Onshape, Fusion, FreeCAD ...
plywood.dxf        the plywood in 2D for the router, in ../mechanical/
*.stl              the printed parts, lying on the print bed. They are in git: commit them with the change
report.md          sizes of the printed parts, and parts that run into each other

Exit code 1 if a shape is broken, two parts collide or a printed part is larger than the printer.
"""
import argparse
import sys
import time
from itertools import combinations
from pathlib import Path

from build123d import Circle, Color, Compound, ExportDXF, Unit, Rot, Pos, export_step, export_stl

import assembly
import dimensions as d
import parts
import viewer

HERE = Path(__file__).parent
STL = HERE.parent / "mechanical" / "stl"


IGNORE = 5      # mm³: a ring 0.04 mm wider than its recess is not a collision


def touches(p, q):
    return all(min(u1, v1) - max(u0, v0) > 0.01 for u0, u1, v0, v1 in zip(p[0], p[1], q[0], q[1]))


def threads(a, b):
    """Screws are drawn as plain shanks, so they overlap the smaller holes they cut their thread in."""
    pair = {a.group, b.group}
    screw = a if a.group == "Screws" else b
    other = b if screw is a else a
    return "Screws" in pair and (other.stl is not None and screw.name.startswith("M3") or
                                 other.name.startswith("Supply LRS") and screw.name.startswith("M3 x 5") or
                                 other.name.startswith("Gearbox NMRV") and screw.name.startswith(("M4", "M6 x")) or
                                 other.name == "White front plate" and screw.name.startswith("M5 x"))


def check(items):
    broken = [i.name for i in items if not i.shape.is_valid or i.shape.volume <= 0]
    hits = []
    boxes = {i.name: (tuple(i.shape.bounding_box().min), tuple(i.shape.bounding_box().max)) for i in items}
    for a, b in combinations(items, 2):
        if touches(boxes[a.name], boxes[b.name]):
            common = a.shape & b.shape
            v = sum(s.volume for s in common.solids()) if common is not None else 0
            if v > IGNORE and not threads(a, b):
                hits.append((a.name, b.name, v))
    return broken, hits


def on_bed(item):
    s = Rot(*item.bed) * item.shape
    b = s.bounding_box()
    return Pos(-(b.min.X + b.max.X) / 2, -(b.min.Y + b.max.Y) / 2, -b.min.Z) * s


def step(items, path):
    groups = {}
    for i in items:
        s = i.shape if len(i.shape.solids()) > 1 else i.shape.solids()[0]
        s.label, s.color = i.name, Color(i.colour)
        groups.setdefault(i.group, []).append(s)
    export_step(Compound(label="Sposcillate", children=[Compound(label=g, children=c) for g, c in groups.items()]), path)


def plywood(path):
    """Outline, pockets and holes, seen from the front, in mm from the lift shaft. One layer per depth."""
    x = ExportDXF(unit=Unit.MM)
    cut, (x0, x1), (z0, z1), g = d.WOOD_T - d.WOOD_POCKET_T, d.BOX_X, d.BOX_Z, d.WALL + 0.5
    for layer, shapes in {
        "OUTLINE_GUESS": [parts.rect(-210, 200, -260, 45)],
        "OPENING_THROUGH": [parts.rect(74, 146, -38, 34), Pos(-82, -252) * Circle(25.5)],
        f"POCKET_{cut:.0f}_DEEP": [parts.rect(x0 - g, x1 + g, z0 - g, min(z1 + g, 45))],
        f"ISLAND_{d.WOOD_T - d.GB_PAD_T:.0f}_DEEP": [Circle(d.GB_PAD_D / 2) & parts.rect(-60, 60, -60, d.GB_PAD_TOP)],
        f"SUPPLY_SCREWS_{cut + d.PSU_RECESS_DEEP:.0f}_DEEP": [Pos(a, b) * Circle(d.PSU_RECESS_D / 2) for a, b in parts.psu_holes()],
        "HOLES_THROUGH": [Pos(a, b) * Circle(dia / 2) for a, b, dia in [(0, 0, d.PLATE_HOLE_D), *((*b, 6.6) for b in parts.BOLTS), *parts.wood_holes()]],
        f"FROM_THE_BACK_{d.GB_PLATE_T:.0f}_DEEP": [Circle(d.GB_PLATE_D / 2 + 0.2)],
    }.items():
        x.add_layer(layer)
        for s in shapes:
            x.add_shape(s, layer=layer)
    x.write(str(path))


def steel(path):
    """The holes in the white plate, and the aluminium disc behind the gearbox."""
    for name, layers in {
        "white-plate-holes.dxf": {"TAP_M5_DRILL_4.2": [h for h in parts.steel_holes() if h[2] < 5], "DRILL_12": [h for h in parts.steel_holes() if h[2] > 5],
                                  "LIFT_SHAFT_HOLE_IS_THERE": [(0, 0, d.PLATE_HOLE_D)]},
        "gearbox-plate.dxf": {"CUT": [(0, 0, d.GB_PLATE_D), (0, 0, d.PLATE_HOLE_D), *((*b, 6.6) for b in parts.BOLTS)],
                              "COUNTERSINK_90_DEG": [(*b, 12.6) for b in parts.BOLTS]},
    }.items():
        x = ExportDXF(unit=Unit.MM)
        for layer, circles in layers.items():
            x.add_layer(layer)
            for a, b, dia in circles:
                x.add_shape(Pos(a, b) * Circle(dia / 2), layer=layer)
        x.write(str(path / name))


def main():
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument("--out", type=Path, default=HERE / "out")
    a.add_argument("--quick", action="store_true", help="only the viewer, without checks, STEP and STL")
    arg = a.parse_args()
    out, t = arg.out, time.time()
    out.mkdir(parents=True, exist_ok=True)
    STL.mkdir(parents=True, exist_ok=True)
    items = assembly.items()
    viewer.write(items, out / "viewer.html")
    if arg.quick:
        print(f"{len(items)} parts, {time.time() - t:.0f} s: {out / 'viewer.html'}")
        return 0
    step(items, out / "sposcillate.step")
    lines = ["# Model report", "", "| Printed part | Size on the bed, mm | Volume, cm³ |", "|---|---|---|"]
    too_big = []
    for i in items:
        if i.stl:
            s = on_bed(i)
            export_stl(s, STL / f"{i.stl}.stl", tolerance=0.05, angular_tolerance=0.2)
            b = s.bounding_box().size
            if max(b.X, b.Y, b.Z) > d.PRINTER:
                too_big.append(i.name)
            lines.append(f"| {i.name} | {b.X:.1f} × {b.Y:.1f} × {b.Z:.1f} | {s.volume / 1000:.0f} |")
    plywood(STL.parent / "plywood.dxf")
    steel(STL.parent)
    export_stl(Rot(90, 0, 0) * Pos(0, d.GB_PAD_T, 0) * parts.centring_ring(), STL / "centring-ring.stl", tolerance=0.05, angular_tolerance=0.2)
    broken, hits = check(items)
    lines += [""] + [f"{n} does not fit the printer ({d.PRINTER:.0f} mm)." for n in too_big]
    lines += [f"{len(items)} parts. Broken shapes: {', '.join(broken) or 'none'}.", ""]
    lines += [f"- {x} runs into {y}: {v:.0f} mm³" for x, y, v in hits] or ["No parts run into each other."]
    (out / "report.md").write_text("\n".join(lines) + "\n")
    print("\n".join(lines[2:]))
    print(f"{time.time() - t:.0f} s, files in {out}")
    return 1 if broken or hits or too_big else 0


if __name__ == "__main__":
    sys.exit(main())
