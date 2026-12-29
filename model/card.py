"""The circuit card.

Until the card is drawn in KiCad this is a mock-up from the placement draft: true sizes, simple shapes.
Once there is a KiCad board, set KICAD_PCB to it: KiCad then exports the board with its components and
everything else in the model (box, wires, display, knob) stays as it is.
"""
import shutil
import subprocess
from pathlib import Path

from build123d import Align, Box, Circle, Cylinder, Pos, Rectangle, RectangleRounded, Rot, extrude, import_step

import dimensions as d

KICAD_PCB: Path | None = None       # e.g. Path(__file__).parent.parent / "hardware/card/card.kicad_pcb"
MAC_KICAD = "/Applications/KiCad/KiCad.app/Contents/MacOS/kicad-cli"

GREEN, BLACK, CHIP, METAL, CAN = "#2f8f4e", "#26282b", "#33363b", "#b9bdc2", "#3b4a63"
# name, x, y, width, height (seen from the BACK, as in the draft), depth, colour, shape (a number: a plug with that many wires)
BACK = [
    ("48 V in", 87, 64, 13, 12, 12, GREEN, 2), ("Fuse", 74, 12.5, 12, 11, 4, "#d9c9a3", "box"),
    ("Motor plug", 87, 30, 13, 22, 12, GREEN, 4),
    ("Driver TMC5160A", 33, 48, 14, 12, 2, CHIP, "box"), ("Current sense resistors", 33, 61.5, 14, 7, 2, CHIP, "box"),
    ("Capacitor 1", 69, 66, 17, 17, 27, CAN, "can"), ("Capacitor 2", 51, 66, 17, 17, 27, CAN, "can"),
    ("Overvoltage guard", 29, 70, 20, 12, 3, CHIP, "box"), ("5 V and 3.3 V supply", 60, 25, 18, 16, 5, CHIP, "box"),
    ("STM32", 18, 34, 12, 12, 2, CHIP, "box"), ("Height switches plug", 9, 0, 32, 11, 11, GREEN, 8),
    ("Old driver plug (bypass)", 45, 0, 26, 11, 11, GREEN, 6),
    ("Switch filters", 12, 14, 24, 6, 2, CHIP, "box"), ("Signal buffer", 59, 12.5, 14, 8, 2, CHIP, "box"),
    ("USB-C", 0, 36, 9, 10, 4, METAL, "box"), ("Boot and reset buttons", 1, 14, 8, 14, 3, METAL, "box"),
]
TRANSISTORS = (50, 42, 34, 22, 2)

# card frame: x right and y up seen from the front, z towards the viewer, z = 0 at the card's front face
PLACE = Pos(d.CARD_X, d.CARD_FRONT_Y, d.CARD_Z) * Rot(90, 0, 0)
LOW = (Align.MIN, Align.MIN, Align.MIN)


def world(x, y, z):
    """A point on the card in the machine's axes."""
    return (d.CARD_X + x, d.CARD_FRONT_Y - z, d.CARD_Z + y)


def _behind(x, y, w, h, depth):
    """A block on the back of the card; x as seen from the back, as in the draft."""
    return Pos(d.CARD_W - x - w, y, -d.CARD_T - depth) * Box(w, h, depth, align=LOW)


def board():
    b = extrude(Pos(d.CARD_W / 2, d.CARD_H / 2) * RectangleRounded(d.CARD_W, d.CARD_H, 2), -d.CARD_T)
    for x, y in d.CARD_HOLES + d.DISPLAY_HOLES:
        b -= Pos(x, y) * Cylinder(1.6, 10)
    kx, ky = d.KNOB                                         # knob footprint from the Bourns datasheet
    for x, y in [(-2.5, -7.5), (0, -7.5), (2.5, -7.5), (-2.5, 7), (2.5, 7)]:
        b -= Pos(kx + x, ky + y) * Cylinder(0.5, 10)
    for x in (-6.4, 6.4):
        b -= Pos(kx + x, ky) * Box(1.4, 2.2, 10)
    for i in range(4):                                      # display pins
        b -= Pos(d.CARD_W - 7.4, d.DISPLAY_Y - 3.81 + 2.54 * i) * Cylinder(0.5, 10)
    return b


def mock_components():
    out = [("Board", board(), "#1f6b45")]
    for n, x, y, w, h, depth, colour, shape in BACK:
        s = _behind(x, y, w, h, depth)
        if shape == "can":
            s = Pos(d.CARD_W - x - w / 2, y + h / 2, -d.CARD_T) * (
                Pos(0, 0, -1) * Box(w, h, 2) + Pos(0, 0, -depth / 2) * Cylinder(w / 2 - 0.5, depth))
        elif isinstance(shape, int):                      # screw openings on the side the wires come from
            left, n_w = x > 80, shape
            step = (h if left else w) / n_w
            for i in range(n_w):
                at = (d.CARD_W - x - w, y + step * (i + .5)) if left else (d.CARD_W - x - w + step * (i + .5), y)
                s -= Pos(*at, -d.CARD_T - depth / 2) * (Box(14, 2.8, 4) if left else Box(2.8, 12, 4))
        out.append((n, s, colour))
    x, y, w, h, depth = TRANSISTORS
    for i in range(8):
        out.append((f"Motor transistor {i + 1}", _behind(x + 1.5 + 8.2 * (i % 4), y + 3 + 10 * (i // 4), 6, 6, depth), CHIP))
    return out


def kicad_cli():
    exe = shutil.which("kicad-cli") or (MAC_KICAD if Path(MAC_KICAD).exists() else None)
    if not exe:
        raise SystemExit("KiCad is needed to export the card: https://www.kicad.org/download/")
    return exe


def from_kicad(pcb: Path, out: Path):
    """Export a KiCad board with its components and return it as (name, shape, colour) in the card frame."""
    out.mkdir(parents=True, exist_ok=True)
    step = out / (pcb.stem + ".step")
    log = subprocess.run([kicad_cli(), "pcb", "export", "step", "--force", "--subst-models", "-o", step, pcb],
                         check=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True).stdout
    for line in log.splitlines():                           # KiCad leaves a component out without failing
        if "Could not add" in line:
            print("KiCad:", line)
    leaves = []

    def walk(s):
        if s.children:
            for c in s.children:
                walk(c)
        elif s.solids():
            leaves.append(s)
    walk(import_step(step))

    def area(s):
        b = s.bounding_box().size
        return b.X * b.Y
    b = max(leaves, key=area)                               # the bare board gives the origin
    lo, hi = b.bounding_box().min, b.bounding_box().max
    move = Pos(-lo.X, -lo.Y, -hi.Z)

    def colour(s):
        c = s.color
        return "#%02x%02x%02x" % tuple(round(255 * v) for v in tuple(c)[:3]) if c else METAL

    return [("Board" if s is b else s.label or "part", move * s, "#1f6b45" if s is b else colour(s)) for s in leaves]


def components(out: Path):
    parts = from_kicad(KICAD_PCB, out) if KICAD_PCB else mock_components()
    return [(n, PLACE * s, c) for n, s, c in parts]


def front_parts():
    """What the owner solders on the front: the display module and the knob."""
    y = d.DISPLAY_Y
    module = extrude(Pos(d.CARD_W / 2, y, 3) * Rectangle(90, 26), 1.6)
    for hx, hy in d.DISPLAY_HOLES:
        module -= Pos(hx, hy, 3) * Cylinder(1.6, 10)
    digits = Pos(d.CARD_W / 2, y, 4.6 + 4) * Box(76, 19, 8)
    seg = None
    for i in range(6):                                      # six lit eights, 0.2 into the face
        c = Pos(d.CARD_W / 2 - 31.75 + 12.7 * i, y, d.DISPLAY_FACE - 0.1)
        eight = Rectangle(7.6, 14.2) - Pos(0, 3.4) * Rectangle(4.6, 5) - Pos(0, -3.4) * Rectangle(4.6, 5)
        s = c * extrude(eight, 0.1)
        digits -= s
        seg = s if seg is None else seg + s
    pins = None
    for i in range(4):
        p = Pos(d.CARD_W - 7.4, y - 3.81 + 2.54 * i, 0.5) * Box(0.6, 0.6, 8)
        pins = p if pins is None else pins + p
    module -= pins
    kx, ky = d.KNOB
    K = Pos(kx, ky)
    body = K * Pos(0, 0, 3.25) * Box(11.8, 12, 6.5)
    for px, py in [(-2.5, -7.5), (0, -7.5), (2.5, -7.5), (-2.5, 7), (2.5, 7)]:
        body += K * Pos(px, py, -0.6) * Box(0.8, 0.6, 5)
    thread = K * Pos(0, 0, 10) * Cylinder(3.5, 7)
    shaft = K * (Pos(0, 0, 20) * Cylinder(3, 13) - Pos(3 + 1.5, 0, 21.5) * Box(6, 8, 10.01))
    cap = K * Pos(0, 0, 15) * extrude(Circle(17), 14) - shaft
    out = [("Display module", module, "#23415f"), ("Digits", digits, "#15171a"), ("Lit segments", seg, "#4aa3ff"),
           ("Display pins", pins, "#c9a94e"), ("Knob encoder", body, "#8f969e"), ("Knob thread", thread, METAL),
           ("Knob shaft", shaft, METAL), ("Knob cap", cap, "#3a3d42")]
    return [(n, PLACE * s, c) for n, s, c in out]
