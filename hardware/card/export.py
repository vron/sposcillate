#!/usr/bin/env python3
"""Checks the card and makes the files that JLCPCB imports. Needs KiCad 9, nothing else.

    python3 export.py

Writes to jlcpcb/:
    gerbers.zip     the bare board
    bom.csv         which part goes where, with JLCPCB's part numbers
    placement.csv   where each part sits and how it is turned
and schematic.pdf and the two pictures beside this file.
"""
import csv
import math
import re
import shutil
import subprocess
import sys
import tempfile
import zipfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
NAME = "sposcillate-card"
SCH, PCB, OUT = HERE / f"{NAME}.kicad_sch", HERE / f"{NAME}.kicad_pcb", HERE / "jlcpcb"
MAC = "/Applications/KiCad/KiCad.app/Contents/MacOS/kicad-cli"
CLI = shutil.which("kicad-cli") or MAC
LAYERS = "F.Cu,In1.Cu,In2.Cu,B.Cu,F.Mask,B.Mask,F.Paste,B.Paste,F.SilkS,B.SilkS,Edge.Cuts"

# JLCPCB counts some packages' turn from another side than KiCad does. Compared pad by pad with JLCPCB's
# own footprints (EasyEDA's library) on 2026-12-30.
TURN = [("IR_PQFN-8", 270), ("LQFP-", 270), ("TQFP-", 270), ("SOIC-", 270), ("Texas_HSOP-8", 270),
        ("SOT-23-5", 270), ("SOT-23-6", 270), ("SOT-23", 180)]
# This one part lies the other way round in their library than other diodes do.
TURN_PART = {"C209597": 180}
# Their USB socket has its middle this much further in from the card's edge, in mm.
USB_IN = 1.5


def kicad(*args):
    return subprocess.run([CLI, *map(str, args)], check=True, capture_output=True, text=True).stdout


def check(kind, file, *extra):
    """Stops here if KiCad finds an error."""
    with tempfile.TemporaryDirectory() as tmp:
        report = Path(tmp) / "report.txt"
        done = subprocess.run([CLI, kind, "erc" if kind == "sch" else "drc", *extra, "--severity-error",
                               "--exit-code-violations", "-o", str(report), str(file)], capture_output=True, text=True)
        if done.returncode:
            sys.exit(f"{file.name} has errors:\n" + (report.read_text() if report.exists() else done.stderr))
    print(f"{file.name}: no errors")


def natural(ref):
    return [int(p) if p.isdigit() else p for p in re.split(r"(\d+)", ref)]


def main():
    check("sch", SCH)
    check("pcb", PCB, "--schematic-parity")
    OUT.mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory() as tmp:
        tmp = Path(tmp)
        board = tmp / "board"
        board.mkdir()
        kicad("pcb", "export", "gerbers", "--layers", LAYERS, "--subtract-soldermask", "-o", f"{board}/", PCB)
        kicad("pcb", "export", "drill", "--excellon-separate-th", "-o", f"{board}/", PCB)
        with zipfile.ZipFile(OUT / "gerbers.zip", "w", zipfile.ZIP_DEFLATED) as z:
            for f in sorted(board.iterdir()):
                if f.suffix != ".gbrjob":
                    z.writestr(zipfile.ZipInfo(f.name, (2026, 1, 1, 0, 0, 0)), f.read_bytes(), zipfile.ZIP_DEFLATED)

        kicad("sch", "export", "bom", "--fields", "Reference,Value,Footprint,LCSC,MPN", "--labels", "ref,value,fp,lcsc,mpn",
              "--ref-range-delimiter", "", "-o", tmp / "bom.csv", SCH)
        groups, factory, number = {}, set(), {}
        for row in csv.DictReader(open(tmp / "bom.csv", newline="")):
            if row["lcsc"]:                                 # the rest is soldered by hand, or no part at all
                refs = row["ref"].split(",")
                factory.update(refs)
                number.update(dict.fromkeys(refs, row["lcsc"]))
                group = groups.setdefault((row["lcsc"], row["fp"].split(":")[-1], row["mpn"]), ([], []))
                group[0].append(row["value"])
                group[1].extend(refs)
        with open(OUT / "bom.csv", "w", newline="") as f:
            w = csv.writer(f, lineterminator="\n")
            w.writerow(["Comment", "Designator", "Footprint", "JLCPCB Part #", "Manufacturer Part"])
            for (lcsc, fp, mpn), (values, refs) in sorted(groups.items(), key=lambda g: natural(min(g[1][1], key=natural))):
                w.writerow([" / ".join(sorted(set(values))), ",".join(sorted(set(refs), key=natural)), fp, lcsc, mpn])

        kicad("pcb", "export", "pos", "--format", "csv", "--units", "mm", "--side", "both", "-o", tmp / "pos.csv", PCB)
        placed = set()
        with open(OUT / "placement.csv", "w", newline="") as f:
            w = csv.writer(f, lineterminator="\n")
            w.writerow(["Designator", "Mid X", "Mid Y", "Layer", "Rotation"])
            for row in sorted(csv.DictReader(open(tmp / "pos.csv", newline="")), key=lambda r: natural(r["Ref"])):
                if row["Ref"] not in factory:
                    continue
                turn = float(row["Rot"])
                if row["Side"] == "bottom":                 # JLCPCB looks at the part from the back
                    turn = 180 - turn
                turn += next((t for start, t in TURN if row["Package"].startswith(start)), 0)
                turn += TURN_PART.get(number[row["Ref"]], 0)
                x = float(row["PosX"])
                if row["Package"].startswith("USB_C_Receptacle_HRO"):
                    assert float(row["Rot"]) in (90, -90), "USB_IN is only worked out for a side edge"
                    x += math.copysign(USB_IN, float(row["Rot"]))
                w.writerow([row["Ref"], f'{x:.3f}mm', f'{float(row["PosY"]):.3f}mm',
                            row["Side"].capitalize(), f"{turn % 360:g}"])
                placed.add(row["Ref"])
    if placed != factory:
        sys.exit(f"In only one of the lists: {sorted(placed ^ factory)}")

    kicad("sch", "export", "pdf", "-o", HERE / "schematic.pdf", SCH)
    for side, file in (("bottom", "back.png"), ("top", "front.png")):
        kicad("pcb", "render", "--side", side, "--background", "opaque", "-w", 1600, "-h", 1500, "-o", HERE / file, PCB)
    print(f"{len(placed)} parts, {len(groups)} different ones. Files are in {OUT.name}/")


if __name__ == "__main__":
    main()
