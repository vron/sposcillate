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
    for x, z in BOLTS + PLATE_SCREWS:                       # new holes to drill
        p -= cyl_y(d.M5_CLEAR_D, -1, 10, x, z)
    return p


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
    s = cyl_y(d.GB_SHAFT_D, f + d.GB_RING_H, f + d.GB_SHAFT_L)
    s = chamfer(s.edges().sort_by(Axis.Y)[-1], 0.6)
    s -= cyl_y(3.3, f + d.GB_SHAFT_L - 12, f + d.GB_SHAFT_L + 1)
    return s - gearbox_key()


def gearbox_key():
    y1 = d.FLANGE_Y + d.GB_SHAFT_L - 3
    y0, w = y1 - d.GB_KEY_L, d.GB_KEY_W
    k = box(-w / 2, w / 2, y0 + w / 2, y1 - w / 2, 4, d.GB_KEY_TOP)
    for y in (y0 + w / 2, y1 - w / 2):
        k += Pos(0, y, (4 + d.GB_KEY_TOP) / 2) * Cylinder(w / 2, d.GB_KEY_TOP - 4)
    return k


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


# ---------------------------------------------------------------- printed parts
def spacer():
    """Between the box's back wall and the gearbox flange; the four M5 bolts go right through it."""
    y0, y1 = d.FLANGE_Y, -d.WALL
    s = Pos(0, y0, 0) * IN * extrude(RectangleRounded(d.GB_SQ, d.GB_SQ, 4), y1 - y0)
    s -= cyl_y(d.GB_RING_D + 0.4, y0 - 1, y1 + 1)
    for x, z in BOLTS:
        s -= cyl_y(d.M5_CLEAR_D, y0 - 1, y1 + 1, x, z)
    return s


PLATE_SCREWS = [(-180.0, 18.0), (-180.0, -122.0)]           # hold the box's left end to the white plate
GLANDS = {"mains": (-181.0, -60.0), "switches": (-30.0, -60.0)}     # x, y of the holes in the box's bottom


def posts():
    (x0, x1), (z0, z1), p = d.BOX_X, d.BOX_Z, d.POST
    return [(x, z) for x in (x0 + p / 2, x1 - p / 2) for z in (z0 + p / 2, z1 - p / 2)]


def _psu_holes():
    return [(d.PSU_X + d.PSU_HOLE_FROM_END + i * d.PSU_HOLE_PITCH, d.PSU_Z + d.PSU_HOLE_FROM_SIDE) for i in (0, 1)]


def _outline(grow, r):
    (x0, x1), (z0, z1) = d.BOX_X, d.BOX_Z
    return Pos((x0 + x1) / 2, 0, (z0 + z1) / 2) * Rot(90, 0, 0) * RectangleRounded(x1 - x0 + 2 * grow, z1 - z0 + 2 * grow, r)


def box_body():
    w, depth = d.WALL, -d.PANEL_IN_Y
    b = extrude(_outline(w, 6), depth) - Pos(0, -w, 0) * extrude(_outline(0, 3), depth)
    for x, z in posts():
        h = d.POST / 2
        b += (box(x - h, x + h, -w, -depth, z - h, z + h) & Pos(0, -w, 0) * extrude(_outline(0.5, 3), depth))
        b -= cyl_y(d.M3_PRINT_D, -depth - 1, -depth + 12, x, z)
    b -= cyl_y(d.GB_RING_D + 0.4, -w - 1, 1)
    for x, z in BOLTS + PLATE_SCREWS:
        b -= cyl_y(d.M5_CLEAR_D, -w - 1, 1, x, z)
    for x, z in _psu_holes():                              # countersunk from behind, the box lies flat on the plate
        b -= cyl_y(d.M3_CLEAR_D, -w - 1, 1, x, z)
        b -= loft([Pos(x, 0.01, z) * Rot(90, 0, 0) * Circle(3.2), Pos(x, -1.6, z) * Rot(90, 0, 0) * Circle(1.7)])
    for (x, y), dia in zip(GLANDS.values(), (16.4, 12.4)):
        b -= Pos(x, y, d.BOX_Z[0]) * Cylinder(dia / 2, 12)
    return b


def front_panel():
    p = Pos(0, d.PANEL_IN_Y, 0) * extrude(_outline(d.WALL, 6), d.WALL)
    y0, y1 = d.PANEL_OUT_Y, d.PANEL_IN_Y

    def at(x, y):
        return d.CARD_X + x, d.CARD_Z + y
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
    i = PSU_TERMINALS.index(name)
    return (d.PSU_X + 7, -d.WALL - 14, d.PSU_Z + 16 + 10 * i)


def supply():
    x0, z0, y1 = d.PSU_X, d.PSU_Z, -d.WALL
    y0 = y1 - d.PSU_H
    case = box(x0, x0 + d.PSU_L, y0, y1, z0, z0 + d.PSU_W)
    case -= box(x0 - 1, x0 + 13, y0 - 1, y1 - 1.5, z0 + 4, z0 + d.PSU_W - 4)     # the open terminal end
    for i in range(12):                                                          # the mesh, hinted at
        for j in range(5):
            case -= Pos(x0 + 28 + 10.5 * i, y0, z0 + 17 + 15 * j) * IN * Cylinder(3, 1.6)
    for x, z in _psu_holes():
        case -= cyl_y(2.5, y1 - 3, y1 + 1, x, z)
    block = box(x0 + 1.5, x0 + 13, y1 - 12, y1 - 1.5, z0 + 9, z0 + 83)
    for i in range(8):
        block += box(x0 + 1.5, x0 + 13, y1 - 17, y1 - 12, z0 + 10.2 + 10 * i, z0 + 11.8 + 10 * i)
    screws = None
    for t in PSU_TERMINALS:
        x, y, z = psu_terminal(t)
        s = cyl_y(6, y + 0.8, y + 2, x, z)
        screws = s if screws is None else screws + s
    return case, block, screws


def gland(name, dia):
    x, y = GLANDS[name]
    z = d.BOX_Z[0]
    G = Pos(x, y, z)
    g = G * (Pos(0, 0, 0) * Cylinder(dia / 2, 14) + Pos(0, 0, 2) * extrude(RegularPolygon(dia * .68, 6), 4)
             + Pos(0, 0, -d.WALL - 5) * extrude(RegularPolygon(dia * .68, 6), 5)
             + Pos(0, 0, -d.WALL - 11) * Cylinder(dia * .55, 12))
    return g - G * Cylinder(dia * .25 if name == "switches" else 4, 80)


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
        out.append((f"M5 x 16 box screw {i + 1}", Pos(x, -d.WALL, z) * FRONT * _socket_screw(5, 16, 8.5, 5, 4)))
        nut = extrude(RegularPolygon(4 / cos(radians(30)), 6) - Circle(2.5), 4.7)
        out.append((f"M5 nut {i + 5}", Pos(x, d.PLATE_T, z) * IN * nut))
    for i, (x, z) in enumerate(posts()):
        out.append((f"M3 x 10 panel screw {i + 1}", Pos(x, d.PANEL_OUT_Y, z) * FRONT * _socket_screw(3, 10, 5.5, 3, 2.5)))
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
