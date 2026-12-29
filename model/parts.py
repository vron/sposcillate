"""Shapes of everything but the card and the wires, already in the machine's axes."""
from math import cos, radians, sin

from build123d import (Align, Axis, Box, Circle, Cylinder, Plane, Polygon, Pos, Rectangle, RectangleRounded,
                       RegularPolygon, Rot, chamfer, extrude, loft)

import dimensions as d

IN = Rot(-90, 0, 0)          # turns local z into the machine's +y (into the machine); local y becomes -z
BOLTS = [(sx * d.GB_BOLT_CIRCLE / 2 * cos(radians(45)), sz * d.GB_BOLT_CIRCLE / 2 * cos(radians(45)))
         for sx in (-1, 1) for sz in (-1, 1)]


def cyl_y(dia, y0, y1, x=0.0, z=0.0):
    return Pos(x, (y0 + y1) / 2, z) * IN * Cylinder(dia / 2, abs(y1 - y0))


def box(x0, x1, y0, y1, z0, z1):
    return Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * Box(abs(x1 - x0), abs(y1 - y0), abs(z1 - z0))


# ---------------------------------------------------------------- the machine
def front_plate():
    p = box(-210, 200, 0, d.PLATE_T, -260, 45) - cyl_y(d.PLATE_HOLE_D, -5, 10)
    for s in (-1, 1):
        lobe = cyl_y(2 * d.PLATE_LOBE_R, -5, 10, s * d.PLATE_LOBE_X)
        p -= lobe + box(0, s * d.PLATE_LOBE_X, -5, 10, -d.PLATE_LOBE_R, d.PLATE_LOBE_R)
    # the large opening's near corner, read from a photo at about 1 mm per pixel
    opening = Plane.XZ * Polygon((52, -55), (108, -52), (260, 17), (260, -238), (52, -238), align=None)
    p -= extrude(opening, 20, both=True)
    return p - plate_holes(-1, 10)


def inner_plate():
    p = box(-60, 60, d.INNER_PLATE_Y, d.INNER_PLATE_Y + 3, -40, 40) - cyl_y(d.SHAFT_D + 6, 20, 50)
    return p


def inner_screws():
    s = None
    for sx in (-1, 1):
        x, y = sx * d.INNER_SCREW_X, d.INNER_PLATE_Y
        one = cyl_y(12, y - 1.5, y, x) + (cyl_y(8.5, y - 6.5, y - 1.5, x) - extrude(
            Pos(x, y - 6.5, 0) * IN * RegularPolygon(2.3, 6), 3))
        s = one if s is None else s + one
    return s


def lift_shaft():
    s = cyl_y(d.SHAFT_D, d.SHAFT_END_Y, 70)
    s = chamfer(s.edges().sort_by(Axis.Y)[0], 1)
    return s - _pin(d.PIN_D)


def _pin(dia, extra=0.0):
    r = d.SHAFT_D / 2
    length = 2 * r + d.PIN_OUT + extra
    y = d.SHAFT_END_Y + d.PIN_FROM_END + d.PIN_D / 2
    # along local x from the far side of the shaft (flush) to PIN_OUT outside it
    p = Pos((length - 2 * r) / 2, 0, 0) * Rot(0, 90, 0) * Cylinder(dia / 2, length)
    return Pos(0, y, 0) * Rot(0, -d.PIN_ANGLE, 0) * p


def lift_pin():
    return _pin(d.PIN_D)


def emergency_stop():
    x, z = 110, -2
    plate = box(x - 32, x + 32, -2, 0, z - 32, z + 32)
    return plate + cyl_y(30, -20, -2, x, z), cyl_y(40, -38, -20, x, z)


# ---------------------------------------------------------------- the drive
def gearbox():
    f, h = d.FLANGE_Y, d.GB_SQ / 2
    flange = Pos(0, f, 0) * Rot(90, 0, 0) * extrude(RectangleRounded(60, 60, 4), d.GB_FLANGE_T)
    neck = loft([Pos(0, f - d.GB_FLANGE_T, 0) * Rot(90, 0, 0) * Circle(29.9), Pos(0, f - 15.4, 0) * Rot(90, 0, 0) * Circle(29)])
    round_ = cyl_y(d.GB_ROUND_D, f - 15.4, f - 39)
    side = Polygon((38.5, -h), (99.5, -h), (99.5, 3.3), (77.3, h), (38.5, h), align=None)     # from flange, height
    block = Pos(-h, f, 0) * Rot(0, 0, 0) * extrude(Plane((0, 0, 0), x_dir=(0, -1, 0), z_dir=(1, 0, 0)) * side, 2 * h)
    my = f - d.GB_MOTOR_AXIS
    arm = box(-d.GB_AXIS_TO_MOTOR, -h, my - h, my + h, -h, h)          # towards the motor, to the left
    body = flange + neck + round_ + block + arm + cyl_y(d.GB_RING_D, f + d.GB_RING_H, f)
    for x, z in BOLTS:
        body -= cyl_y(d.GB_BOLT_D, f - d.GB_FLANGE_T - 1, f + 1, x, z)
        body -= cyl_y(9.5, f - d.GB_FLANGE_T, f - 38.4, x, z)          # room for the bolt heads
    M = Pos(-d.GB_AXIS_TO_MOTOR, my, 0) * Rot(0, 90, 0)
    low = (Align.CENTER, Align.CENTER, Align.MIN)
    body -= M * Cylinder(d.GB_RECESS_D / 2, d.GB_RECESS_L, align=low)
    body -= M * Cylinder(d.GB_BORE_D / 2, d.GB_BORE_L, align=low)
    for sx in (-1, 1):
        for sy in (-1, 1):
            body -= M * Pos(sx * d.M_HOLES / 2, sy * d.M_HOLES / 2, 0) * Cylinder(1.65, 12, align=low)
    return body


def gearbox_shaft():
    f = d.FLANGE_Y
    end = f + d.GB_SHAFT_L - d.GB_SHAFT_CUT
    s = cyl_y(d.GB_SHAFT_D, f + d.GB_RING_H, end)
    s = chamfer(s.edges().sort_by(Axis.Y)[-1], 0.6)
    s -= cyl_y(3.3, f + d.GB_SHAFT_L - 12, f + d.GB_SHAFT_L + 1)
    return s - gearbox_key()


def gearbox_key():
    y1 = d.FLANGE_Y + d.GB_SHAFT_L - 3
    y0, w = y1 - d.GB_KEY_L, d.GB_KEY_W
    k = box(-w / 2, w / 2, y0 + w / 2, y1 - w / 2, 4, d.GB_KEY_TOP)
    for y in (y0 + w / 2, y1 - w / 2):
        k += Pos(0, y, (4 + d.GB_KEY_TOP) / 2) * Cylinder(w / 2, d.GB_KEY_TOP - 4)
    end = d.FLANGE_Y + d.GB_SHAFT_L - d.GB_SHAFT_CUT
    return k & box(-10, 10, d.FLANGE_Y, end, 0, 20)


def _motor_frame():
    """Local z along the motor's shaft, z = 0 at the mounting face."""
    return Pos(-d.GB_AXIS_TO_MOTOR, d.FLANGE_Y - d.GB_MOTOR_AXIS, 0) * Rot(0, 90, 0)


def motor():
    M = _motor_frame()
    low, high = (Align.CENTER, Align.CENTER, Align.MIN), (Align.CENTER, Align.CENTER, Align.MAX)
    prof = RectangleRounded(d.M_SQ, d.M_SQ, 5)
    front = extrude(prof, -9)
    back = Pos(0, 0, -d.M_LEN) * extrude(prof, 16)
    stack = Pos(0, 0, -9) * extrude(chamfer(Rectangle(d.M_SQ, d.M_SQ).vertices(), 6), -(d.M_LEN - 25))
    metal = front + back + Cylinder(d.M_RING_D / 2, d.M_RING_H, align=low)
    for sx in (-1, 1):
        for sy in (-1, 1):
            at = Pos(sx * d.M_HOLES / 2, sy * d.M_HOLES / 2)
            metal -= at * Cylinder(2.6, 200)
            stack -= at * Cylinder(5, 200)
    shaft = Pos(0, 0, d.M_RING_H) * Cylinder(d.M_SHAFT_D / 2, d.M_SHAFT_L - d.M_RING_H, align=low)
    return M * metal, M * stack, M * shaft


def coupling_placeholder():
    """NOT a design: only the room there is for it, with holes for the two shafts, the key and the pin."""
    y0, y1 = d.FLANGE_Y + d.GB_RING_H + 0.5, 24.0
    c = cyl_y(d.COUPLING_D, y0, y1)
    mid = d.SHAFT_END_Y - d.SHAFT_GAP / 2
    c -= cyl_y(d.GB_SHAFT_D, y0 - 1, mid) + cyl_y(d.SHAFT_D + 0.4, mid, y1 + 1)
    c -= box(-2.5, 2.5, y0 - 1, mid, 0, d.GB_KEY_TOP + 0.2)
    y = d.SHAFT_END_Y + d.PIN_FROM_END
    slot = box(-15.1, 15.1, y - 1, y1 + 1, -2.6, 2.6)
    return c - Rot(0, -d.PIN_ANGLE, 0) * slot


# ---------------------------------------------------------------- what goes through wood and plate
PLATE_SCREWS = [(-180.0, -56.0), (-80.0, -65.0), (-80.0, -222.0), (30.0, -60.0), (25.0, -222.0)]    # hold the box
CABLE_HOLES = {"mains": (-160.0, -55.0, 9.0), "switches": (6.0, -223.0, 7.0)}      # x, z, diameter: into the machine
MOTOR_HOLE = (-86.0, -27.0, 11.0)                          # x, y, diameter: motor wires from the hood to the box


def plate_holes(y0, y1):
    s = None
    for x, z, dia in [(*b, d.M5_CLEAR_D) for b in BOLTS + PLATE_SCREWS] + list(CABLE_HOLES.values()):
        c = cyl_y(dia, y0, y1, x, z)
        s = c if s is None else s + c
    return s


def plywood():
    """Same outline as the plate drawn behind it; its real outline is not decided."""
    w = box(-210, 200, d.WOOD_FRONT_Y, 0, -260, 45)
    (x0, x1), (z0, z1), g = d.BOX_X, d.BOX_Z, d.WALL + 0.5
    w -= box(x0 - g, x1 + g, d.WOOD_FRONT_Y - 1, -d.WOOD_POCKET_T, z0 - g, z1 + g)
    w -= cyl_y(d.PLATE_HOLE_D + 3, -30, 5)                 # clears the gearbox's centring ring too
    w -= box(110 - 36, 110 + 36, -30, 5, -38, 34)          # emergency stop
    return w - plate_holes(-30, 5)


# ---------------------------------------------------------------- printed parts
def spacer():
    """Fills the gap between plywood and gearbox flange; the four M5 bolts go right through it."""
    y0, y1 = d.FLANGE_Y, d.WOOD_FRONT_Y
    s = Pos(0, y0, 0) * IN * extrude(RectangleRounded(d.GB_SQ, d.GB_SQ, 4), y1 - y0)
    s -= cyl_y(d.GB_RING_D + 0.4, y0 - 1, y1 + 1)
    for x, z in BOLTS:
        s -= cyl_y(d.M5_CLEAR_D, y0 - 1, y1 + 1, x, z)
    return s


def _tabs():
    """Wood screws that hold the hood: (x, z, direction outwards)."""
    (x0, x1), w = d.HOOD_X, d.HOOD_WALL
    return [(x, z, s) for x, s in ((x0 - w, -1), (x1 + w, 1)) for z in (-24.0, 25.0)]


def hood():
    (x0, x1), (z0, z1), w = d.HOOD_X, d.HOOD_Z, d.HOOD_WALL
    y0, y1 = d.HOOD_IN_Y, d.WOOD_FRONT_Y
    cx, cz, lx, lz = (x0 + x1) / 2, (z0 + z1) / 2, x1 - x0, z1 - z0
    outer = extrude(Pos(cx, y1, cz) * Rot(90, 0, 0) * RectangleRounded(lx + 2 * w, lz + 2 * w, 5), y1 - y0 + w)
    h = outer - extrude(Pos(cx, y1 + 1, cz) * Rot(90, 0, 0) * RectangleRounded(lx, lz, 2.6), y1 + 1 - y0)
    r, t = d.RIB_H, d.RIB_W / 2
    for x in (x0 + lx * k / 4 for k in (1, 2, 3)):         # along the top, the largest side
        h += box(x - t, x + t, y0 - 0.5, y1, z1 - r, z1 + 0.5)
    for x, z, s in _tabs():                                # each tab grows out at 45 degrees, so it prints without support
        prof = Polygon((0, y1), (14 * s, y1), (14 * s, y1 - 4), (0, y1 - 18), align=None)
        h += Pos(x - 0.5 * s, 0, z) * extrude(prof, 8, both=True)
        h -= cyl_y(4.5, y1 - 30, y1 + 1, x + 7.5 * s, z) + cyl_y(9, y1 - 30, y1 - 4, x + 7.5 * s, z)
    x, y, dia = MOTOR_HOLE
    return h - Pos(x, y, z0) * Cylinder(dia / 2, 12)


def posts():
    (x0, x1), (z0, z1), p = d.BOX_X, d.BOX_Z, d.POST
    return [(x, z) for x in (x0 + p / 2, x1 - p / 2) for z in (z0 + p / 2, z1 - p / 2)]


def _psu(x, z):
    """From along the supply (from the terminal end) and across it to the machine's x and z."""
    return d.PSU_X + z, d.PSU_Z + d.PSU_L - x


def _psu_holes():
    return [_psu(d.PSU_HOLE_FROM_END + i * d.PSU_HOLE_PITCH, d.PSU_HOLE_FROM_SIDE) for i in (0, 1)]


def _outline(grow, r):
    (x0, x1), (z0, z1) = d.BOX_X, d.BOX_Z
    return Pos((x0 + x1) / 2, 0, (z0 + z1) / 2) * Rot(90, 0, 0) * RectangleRounded(x1 - x0 + 2 * grow, z1 - z0 + 2 * grow, r)


def box_body():
    w, back, front = d.WALL, d.BOX_BACK_Y, d.PANEL_IN_Y
    b = Pos(0, back, 0) * extrude(_outline(w, 6), back - front) - Pos(0, d.BOX_IN_Y, 0) * extrude(_outline(0, 3), 200)
    for x, z in posts():
        h = d.POST / 2
        b += box(x - h, x + h, d.BOX_IN_Y, front, z - h, z + h) & Pos(0, d.BOX_IN_Y, 0) * extrude(_outline(0.5, 3), 200)
        b -= cyl_y(d.M3_PRINT_D, front - 1, front + 12, x, z)
    b -= plate_holes(d.BOX_IN_Y - 1, back + 1)
    for x, z in _psu_holes():                              # countersunk from behind, the box lies flat on the wood
        b -= cyl_y(d.M3_CLEAR_D, d.BOX_IN_Y - 1, back + 1, x, z)
        b -= loft([Pos(x, back + .01, z) * Rot(90, 0, 0) * Circle(3.2), Pos(x, back - 1.6, z) * Rot(90, 0, 0) * Circle(1.7)])
    x, y, dia = MOTOR_HOLE
    return b - Pos(x, y, d.BOX_Z[1]) * Cylinder(dia / 2, 12)


def front_panel():
    (bx0, bx1), (bz0, bz1) = d.BOX_X, d.BOX_Z
    y0, y1, t = d.PANEL_OUT_Y, d.PANEL_IN_Y, d.RIB_W / 2
    p = Pos(0, y1, 0) * extrude(_outline(d.WALL, 6), d.WALL)

    def at(x, y):
        return d.CARD_X + x, d.CARD_Z + y
    # ribs: a frame just inside the box's walls, and a grid over the supply and around the card
    rim, e, post = 0.4, y1 + d.RIB_H, d.POST + 0.6
    ribs = [(bx0 + post, bx1 - post, z, z + s * d.RIB_W) for z, s in ((bz0 + rim, 1), (bz1 - rim, -1))]
    ribs += [(x, x + s * d.RIB_W, bz0 + post, bz1 - post) for x, s in ((bx0 + rim, 1), (bx1 - rim, -1))]
    ribs += [(x - t, x + t, bz0 + 1, bz1 - 1) for x in (-142.0, -92.0)]
    mid, top = d.CARD_Z + 46.0, d.CARD_Z + 96.0
    ribs += [(bx0 + 1, bx1 - 1, z - t, z + t) for z in (mid, top)]
    ribs += [(x - t, x + t, a, b) for x in (-26.0, 18.0) for a, b in ((bz0 + 1, mid), (top, bz1 - 1))]
    for a, b, c, f in ribs:
        p += box(a, b, y1 - 0.5, e, c, f)
    bosses = [(at(*h), d.CARD_FRONT_Y) for h in d.CARD_HOLES] + [(at(*h), d.CARD_FRONT_Y - 4.6) for h in d.DISPLAY_HOLES]
    for (x, z), end in bosses:
        p += cyl_y(7 if end == d.CARD_FRONT_Y else 6, y1, end, x, z)
    x, z = at(d.CARD_W / 2, d.DISPLAY_Y)
    p -= box(x - 38.4, x + 38.4, y0 - 1, y1 + 10, z - 9.9, z + 9.9)
    x, z = at(*d.KNOB)
    p -= cyl_y(7.6, y0 - 1, y1 + 1, x, z)
    for (x, z), end in bosses:
        p -= cyl_y(d.M3_PRINT_D, y0 + 1, end + 1, x, z)
    for x, z in posts():
        p -= cyl_y(d.M3_CLEAR_D, y0 - 1, y1 + 1, x, z)
    return p


# ---------------------------------------------------------------- bought parts
PSU_TERMINALS = ["L", "N", "earth", "-V 1", "-V 2", "+V 1", "+V 2"]     # upwards in the box


def psu_terminal(name):
    """Where the wire ends, in front of the screw."""
    x, z = _psu(7, 16 + 10 * PSU_TERMINALS.index(name))
    return x, d.BOX_IN_Y - 14, z


def supply():
    """Drawn lying down with the terminals to the left, then stood up with the terminals at the top."""
    y1 = 0.0
    y0 = y1 - d.PSU_H
    case = box(0, d.PSU_L, y0, y1, 0, d.PSU_W)
    case -= box(-1, 13, y0 - 1, y1 - 1.5, 4, d.PSU_W - 4)          # the open terminal end
    for i in range(12):                                            # the mesh, hinted at
        for j in range(5):
            case -= Pos(28 + 10.5 * i, y0, 17 + 15 * j) * IN * Cylinder(3, 1.6)
    for i in (0, 1):
        case -= cyl_y(2.5, y1 - 3, y1 + 1, d.PSU_HOLE_FROM_END + i * d.PSU_HOLE_PITCH, d.PSU_HOLE_FROM_SIDE)
    block = box(1.5, 13, y1 - 12, y1 - 1.5, 9, 83)
    for i in range(8):
        block += box(1.5, 13, y1 - 17, y1 - 12, 10.2 + 10 * i, 11.8 + 10 * i)
    screws = None
    for i in range(7):
        s = cyl_y(6, y1 - 13.2, y1 - 12, 7, 16 + 10 * i)
        screws = s if screws is None else screws + s
    stand = Pos(d.PSU_X, d.BOX_IN_Y, d.PSU_Z + d.PSU_L) * Rot(0, 90, 0)
    return stand * case, stand * block, stand * screws


# ---------------------------------------------------------------- screws (plain shanks, no thread)
def _socket_screw(dia, length, head_d, head_h, key):
    """Head on top of z = 0, shank down."""
    s = extrude(Circle(head_d / 2), head_h) + extrude(Circle(dia / 2), -length)
    return s - Pos(0, 0, head_h) * extrude(RegularPolygon(key / 2 / cos(radians(30)), 6), -head_h * .6)


FRONT = Rot(90, 0, 0)        # local z out of the machine, towards the viewer


def screws():
    out = []
    for i, (x, z) in enumerate(BOLTS):
        y = d.FLANGE_Y - d.GB_FLANGE_T
        out.append((f"M5 x 60 gearbox bolt {i + 1}", Pos(x, y, z) * FRONT * _socket_screw(5, 60, 8.5, 5, 4)))
        nut = extrude(RegularPolygon(4 / cos(radians(30)), 6) - Circle(2.5), 4.7)
        out.append((f"M5 nut {i + 1}", Pos(x, d.PLATE_T, z) * IN * nut))
    for i, (x, z) in enumerate(PLATE_SCREWS):
        out.append((f"M5 x 20 box screw {i + 1}", Pos(x, d.BOX_IN_Y, z) * FRONT * _socket_screw(5, 20, 8.5, 5, 4)))
        nut = extrude(RegularPolygon(4 / cos(radians(30)), 6) - Circle(2.5), 4.7)
        out.append((f"M5 nut {i + 5}", Pos(x, d.PLATE_T, z) * IN * nut))
    for i, (x, z) in enumerate(posts()):
        out.append((f"M3 x 10 panel screw {i + 1}", Pos(x, d.PANEL_OUT_Y, z) * FRONT * _socket_screw(3, 10, 5.5, 3, 2.5)))
    for i, (x, z, s) in enumerate(_tabs()):
        at = Pos(x + 7.5 * s, d.WOOD_FRONT_Y - 4, z) * FRONT
        out.append((f"4 x 16 wood screw {i + 1}", at * _socket_screw(4, 16, 8, 2.5, 3)))
    for i, (cx, cy) in enumerate(d.CARD_HOLES):
        y = d.CARD_FRONT_Y + d.CARD_T
        out.append((f"M3 x 6 card screw {i + 1}", Pos(d.CARD_X + cx, y, d.CARD_Z + cy) * IN * _socket_screw(3, 6, 5.5, 3, 2.5)))
    for i, (cx, cy) in enumerate(d.DISPLAY_HOLES):
        y = d.CARD_FRONT_Y + d.CARD_T
        out.append((f"M3 x 12 display screw {i + 1}", Pos(d.CARD_X + cx, y, d.CARD_Z + cy) * IN * _socket_screw(3, 12, 5.5, 3, 2.5)))
    for sx in (-1, 1):
        for sz in (-1, 1):
            at = Pos(-d.GB_AXIS_TO_MOTOR - 9, d.FLANGE_Y - d.GB_MOTOR_AXIS + sx * d.M_HOLES / 2, sz * d.M_HOLES / 2)
            out.append((f"M4 x 16 motor screw {len(out)}", at * Rot(0, -90, 0) * _socket_screw(4, 16, 7, 4, 3)))
    return out
