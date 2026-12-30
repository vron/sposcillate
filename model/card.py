"""The circuit card, read from the KiCad board: every part is a block of its true size, at its true place."""
from math import cos, pi, sin
from pathlib import Path

from build123d import Align, Axis, Box, Circle, Compound, Cylinder, Pos, Rectangle, RectangleRounded, Rot, chamfer, extrude

import board
import dimensions as d

PCB = Path(__file__).parent.parent / "hardware" / "card" / "sposcillate-card.kicad_pcb"

GREEN, CHIP, METAL, CAN, TAN = "#2f8f4e", "#33363b", "#b9bdc2", "#3b4a63", "#c9b38a"
# height above the card and colour, by the start of the footprint's name. The plugs are from the maker's drawings
HEIGHTS = {
    "KEFA_KF2EDGR-5.08": (15.1, "#1d5c33"), "KEFA_KF2EDGR-3.5": (11.1, "#1d5c33"), "CP_Elec_16x17.5": (d.CAPACITOR_H, CAN),
    "C_0603": (0.9, TAN), "C_0805": (1.4, TAN), "C_1206": (1.8, TAN), "C_1210": (2.7, TAN), "R_0603": (0.5, CHIP), "R_2512": (0.7, CHIP),
    "D_SMC": (2.6, CHIP), "D_SOD-123": (1.3, CHIP), "LED_0805": (1.0, "#8fd694"), "SOT-23": (1.4, CHIP), "SOIC-8": (1.75, CHIP),
    "Texas_HSOP-8": (1.7, CHIP), "LQFP-48": (1.6, CHIP), "TQFP-48": (1.2, CHIP), "IR_PQFN-8": (0.9, CHIP), "D_SOD-323": (1.1, CHIP), "L_Sunlord": (4.5, CHIP),
    "Fuse_0805": (1.1, "#d9c9a3"), "Fuseholder": (4.0, "#d9c9a3"), "USB_C": (3.3, METAL), "SW_Push": (2.0, METAL),
}
FRONT = ("Bourns_PEC11H",)                                  # soldered by hand on the front, drawn below
EMPTY = ("Display_wires", "PinHeader", "MountingHole", "TestPoint")          # nothing is fitted
TOGETHER = {"R": "Resistors", "C": "Small capacitors"}      # one line each in the viewer's list
PLUGS = {"J1": ("48 V plug", 10.0), "J2": ("Motor plug", 10.0), "J3": ("Height switches plug", 9.0)}     # and how far it sticks out
SIZE, PARTS = board.read(PCB)

# card frame: x right and y up seen from the front, z towards the viewer, z = 0 at the card's front face
PLACE = Pos(d.CARD_X, d.CARD_FRONT_Y, d.CARD_Z) * Rot(90, 0, 0)
DISPLAY_PLACE = Pos(d.DISPLAY_X, d.DISPLAY_BOARD_Y, d.DISPLAY_Z) * Rot(90, 0, 0)     # from the front of the display's board, behind the digits' middle
LOW = (Align.MIN, Align.MIN, Align.MIN)


def world(x, y, z):
    """A point on the card in the machine's axes."""
    return (d.CARD_X + x, d.CARD_FRONT_Y - z, d.CARD_Z + y)


def check():
    """The box is drawn for these places. Stop if the board has moved away from them."""
    holes = {(round(p[1], 1), round(p[2], 1)) for f in PARTS for p in f["pads"] if p[3] == 3.2}
    knob = next(f["at"] for f in PARTS if f["kind"].startswith(FRONT[0]))
    if SIZE != (d.CARD_W, d.CARD_H) or holes != set(d.CARD_HOLES) or max(abs(a - b) for a, b in zip(knob, d.KNOB)) > 0.05:
        raise SystemExit(f"The KiCad board and dimensions.py differ: size {SIZE}, screw holes {sorted(holes)}, knob {knob}")
    gap = d.CARD_FRONT_Y - d.DISPLAY_BOARD_Y - d.DISPLAY_BOARD[2]
    if gap < d.DISPLAY_GAP_MIN:
        raise SystemExit(f"Only {gap:.1f} mm between the display and the card")


def bare_board():
    b = extrude(Pos(d.CARD_W / 2, d.CARD_H / 2) * RectangleRounded(d.CARD_W, d.CARD_H, 2), -d.CARD_T)
    for f in PARTS:
        for _, x, y, w, h in f["pads"]:
            if w:
                b -= Pos(x, y) * (Cylinder(w / 2, 10) if w == h else Box(w, h, 10))
    (x, y), (w, h) = d.WIRE_OPENING
    return b - Pos(x, y) * Box(w, h, 10)


def display_pads():
    """Where the display's wires are soldered on the card's back."""
    f = next(f for f in PARTS if f["kind"].startswith("Display_wires"))
    return [world(p[1], p[2], -d.CARD_T) for p in f["pads"] if p[0]]


def _block(x0, x1, y0, y1, height):
    return Pos(x0, y0, -d.CARD_T - height) * Box(x1 - x0, y1 - y0, height, align=LOW)


def plug_ends(ref):
    """Where a plug's wires end, in the machine's axes, in the order of its pins: 5 mm inside the loose half."""
    f = next(f for f in PARTS if f["ref"] == ref)
    return [world(p[1], 5 - PLUGS[ref][1], -d.CARD_T - _height(f)[0] / 2) for p in f["pads"]]


def usb():
    """Middle of the USB-C socket's mouth, in the machine's y and z. It must face the box's left side."""
    f = next(f for f in PARTS if f["ref"] == "J5")
    x0, x1, y0, y1 = f["box"]
    if not -1.5 < x0 < 0.5:
        raise SystemExit(f"The USB-C socket must sit at the card's left edge, but it starts at x {x0:.1f}")
    _, y, z = world(0, (y0 + y1) / 2, -d.CARD_T - _height(f)[0] / 2)
    return y, z


def _height(f):
    for kind, h in HEIGHTS.items():
        if f["kind"].startswith(kind):
            return h
    raise SystemExit(f"{f['ref']}: no height for {f['kind']} in card.py")


def components():
    check()
    out, many = [("Board", bare_board(), "#1f6b45")], {}
    for f in PARTS:
        if f["kind"].startswith(FRONT + EMPTY):
            continue
        height, colour = _height(f)
        x0, x1, y0, y1 = f["box"]
        s = _block(x0, x1, y0, y1, height)
        letter = f["ref"][0]
        if f["kind"].startswith("CP_"):
            x, y = f["at"]
            s = Pos(x, y, -d.CARD_T) * (Pos(0, 0, -1) * Box(x1 - x0, y1 - y0, 2) + Pos(0, 0, -height / 2) * Cylinder(8, height))
        elif letter in TOGETHER:
            many.setdefault(letter, []).append(s)
            continue
        if f["ref"] in PLUGS:                               # the loose half pulls off downwards with its wires
            name, sticks_out = PLUGS[f["ref"]]
            out.append((f"{name}, socket on the card", s, colour))
            s = _block(x0, x1, -sticks_out, 0, height)
            for p in f["pads"]:
                s -= Pos(p[1], -sticks_out, -d.CARD_T - height / 2) * Box(2.6, 12, 4)
            out.append((f"{name}, pull-off part", s, GREEN))
        else:
            out.append((f"{f['ref']} {f['value']}", s, colour))
    out += [(f"{TOGETHER[k]} ({len(v)})", Compound(children=v), HEIGHTS["R_0603" if k == "R" else "C_0603"][1]) for k, v in many.items()]
    return [(n, PLACE * s, c) for n, s, c in out]


def front_parts():
    """What the owner solders on the front: the display module and the knob."""
    (w, h, t), (sx, sz) = d.DISPLAY_BOARD, d.DISPLAY_SHIFT
    module = extrude(Pos(sx, sz, -t) * Rectangle(w, h), t)
    for hx, hz in d.DISPLAY_HOLES:
        module -= Pos(hx - d.DISPLAY_X, hz - d.DISPLAY_Z, 0) * Cylinder(1.6, 10)
    digits = Pos(0, 0, d.DIGITS[2] / 2) * Box(*d.DIGITS)
    seg = None
    for i in range(6):                                      # six lit eights, 0.2 into the face
        c = Pos(-31.75 + 12.7 * i, 0, d.DIGITS[2] - 0.1)
        eight = Rectangle(7.6, 14.2) - Pos(0, 3.4) * Rectangle(4.6, 5) - Pos(0, -3.4) * Rectangle(4.6, 5)
        s = c * extrude(eight, 0.1)
        digits -= s
        seg = s if seg is None else seg + s
    pins = None
    for i in range(4):
        p = Pos(-42.4, -3.81 + 2.54 * i, -1.2) * Box(0.6, 0.6, 3)
        pins = p if pins is None else pins + p
    module -= pins
    K = Pos(*d.KNOB)
    body = K * Pos(0, 0, 3.25) * Box(11.8, 12, 6.5)
    for px, py in [(-2.5, -7.5), (0, -7.5), (2.5, -7.5), (-2.5, 7), (2.5, 7)]:
        body += K * Pos(px, py, -0.6) * Box(0.8, 0.6, 5)
    thread = K * Pos(0, 0, 10) * Cylinder(3.5, 7)
    shaft = K * (Pos(0, 0, 20) * Cylinder(3, 13) - Pos(3 + 1.5, 0, 21.5) * Box(6, 8, 10.01))
    out = [("Display module", module, "#23415f"), ("Digits", digits, "#15171a"), ("Lit segments", seg, "#4aa3ff"),
           ("Display pins", pins, "#c9a94e")]
    out = [(n, DISPLAY_PLACE * s, c) for n, s, c in out]
    return out + [(n, PLACE * s, c) for n, s, c in
                  [("Knob encoder", body, "#8f969e"), ("Knob thread", thread, METAL), ("Knob shaft", shaft, METAL)]]


def knob():
    """Printed knob with grip grooves; pushes on the encoder's shaft, 6 mm with a flat."""
    z0 = d.CARD_BEHIND + 2                                 # 2 mm from the panel, so that it can be pushed
    r = d.KNOB_D / 2
    k = chamfer(extrude(Pos(0, 0, z0) * Circle(r), d.KNOB_H).edges().sort_by(Axis.Z)[-1], 1.5)
    k += Pos(0, 0, z0 - 2 + d.KNOB_RIM_GAP) * extrude(Circle(r) - Circle(r - 4), 2 - d.KNOB_RIM_GAP)      # the rim rests on the lid before the shaft tips
    for i in range(40):
        a = 2 * pi * i / 40
        k -= Pos((r + 1.2) * cos(a), (r + 1.2) * sin(a), z0 + d.KNOB_H / 2) * Cylinder(2, d.KNOB_H + 5)
    hollow = Pos(0, 0, z0 - 1) * extrude(Circle(r - 4) - Circle(8), d.KNOB_H - 2)       # light: a 3 mm face, a rim, a hub, six ribs
    for i in range(3):
        hollow -= Pos(0, 0, z0 + d.KNOB_H / 2) * Rot(0, 0, 60 * i) * Box(2 * r, 2, 2 * d.KNOB_H)
    k -= hollow
    k -= Pos(0, 0, 21) * (Cylinder(3.05, 13) & Pos(-1.45, 0, 0) * Box(6, 8, 13))      # flat 1.55 from the middle
    k -= Pos(0, 0, 15) * Cylinder(3.6, 3.0)
    return PLACE * Pos(*d.KNOB) * k
