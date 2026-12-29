"""Shapes of everything but the card and the wires, already in the machine's axes."""
from math import cos, radians, sin

from build123d import (Align, Axis, Box, Circle, Cone, Cylinder, Plane, Polygon, Pos, Rectangle, RectangleRounded,
                       RegularPolygon, Rot, chamfer, extrude, loft)

import dimensions as d

IN = Rot(-90, 0, 0)          # turns local z into the machine's +y (into the machine); local y becomes -z
BOLTS = [(d.GB_BOLT_CIRCLE / 2 * x, d.GB_BOLT_CIRCLE / 2 * z) for x, z in ((0, 1), (1, 0), (0, -1), (-1, 0))]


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
    """Simplified casting: ribs and slots in the feet are left out."""
    m, h, w = d.GB_MID_Y, d.GB_FEET_D / 2, d.GB_W / 2
    body = box(-w + 4, w - 4, m - h + 3, m + h - 3, -d.GB_NEAR + 3, d.GB_FAR - 3)
    for x0, x1 in ((-w, -w + 21), (w - 21, w)):            # the four feet
        for z0, z1 in ((-d.GB_NEAR, -d.GB_NEAR + 18), (d.GB_FAR - 18, d.GB_FAR)):
            body += box(x0, x1, m - h, m + h, z0, z1)
    body += cyl_y(d.GB_FACE_RING_D, d.GB_BACK_Y, d.GB_FRONT_Y)
    for x, z in BOLTS:
        body += cyl_y(10, d.GB_BACK_Y, d.GB_FRONT_Y, x, z)
    body -= cyl_y(45, d.GB_BACK_Y - 2, d.GB_BACK_Y + 1) + cyl_y(45, d.GB_FRONT_Y - 1, d.GB_FRONT_Y + 2)
    for x, z in BOLTS:
        body -= cyl_y(5, d.GB_BACK_Y - d.GB_BOLT_DEEP, d.GB_BACK_Y + 1, x, z)
        body -= cyl_y(5, d.GB_FRONT_Y - 1, d.GB_FRONT_Y + d.GB_BOLT_DEEP, x, z)
    M, low = _motor_frame(), (Align.CENTER, Align.CENTER, Align.MIN)
    body += M * extrude(RectangleRounded(d.GB_FLANGE_SQ, d.GB_FLANGE_SQ, 3), d.GB_FLANGE_T)
    body += M * Cylinder(24, 20, align=low)
    body -= M * Cylinder(d.GB_RECESS_D / 2, 4, align=low) + M * Cylinder(d.GB_IN_D / 2, 32, align=low)
    body -= M * Pos(-3.7, 0, 0) * Box(7.4, d.GB_IN_KEY_W, 32, align=low)
    for sx in (-1, 1):
        for sy in (-1, 1):
            body -= M * Pos(sx * d.M_HOLES / 2, sy * d.M_HOLES / 2, 0) * Cylinder(1.65, 12, align=low)
    return body - cyl_y(20, d.GB_FRONT_Y - 1, d.GB_BACK_Y + 1)


def _key_slot(y0, y1, grow=0.0):
    w = d.GB_KEY_W / 2 + grow
    return box(-w, w, y0, y1, 0, d.GB_KEY_TOP - 0.3 + grow)


def gearbox_hollow_shaft():
    y0, y1 = d.GB_FRONT_Y, d.GB_BACK_Y
    return cyl_y(20, y0, y1) - cyl_y(d.GB_OUT_D, y0 - 1, y1 + 1) - box(-2.5, 2.5, y0 - 1, y1 + 1, 0, d.GB_KEY_TOP)


def motor_sleeve():
    """To be glued on the 8 mm motor shaft; the key is part of it. Local -x is up in the machine."""
    M, low = _motor_frame(), (Align.CENTER, Align.CENTER, Align.MIN)
    s = Cylinder(d.GB_IN_D / 2 - 0.05, d.SLEEVE_L, align=low) + Pos(-3.6, 0, 0) * Box(7, d.GB_IN_KEY_W - 0.1, d.SLEEVE_L, align=low)
    return M * Pos(0, 0, 2) * (s - Cylinder(d.M_SHAFT_D / 2 + 0.05, 60))


def _motor_frame():
    """Local z along the motor's shaft, z = 0 at the mounting face."""
    return Pos(-d.GB_AXIS_TO_MOTOR, d.GB_MID_Y, -d.GB_WORM_OFFSET) * Rot(0, 90, 0)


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


def adapter():
    """Keyed end in the gearbox, sleeve over the lift shaft and its pin. Printed standing on the sleeve."""
    y0, web = d.GB_BACK_Y + 0.5, d.SHAFT_END_Y - 0.4
    k = d.STUB_KEY_W / 2
    a = cyl_y(d.STUB_D, d.STUB_END_Y, y0) + box(-k, k, d.STUB_END_Y, y0, 0, d.STUB_KEY_TOP)
    a += loft([Pos(0, y0, 0) * IN * Circle(d.ADAPTER_NECK_D / 2), Pos(0, 0, 0) * IN * Circle(d.ADAPTER_D / 2)])
    a += cyl_y(d.ADAPTER_D, 0, d.ADAPTER_END_Y) - cyl_y(d.ADAPTER_BORE, web, d.ADAPTER_END_Y + 1)
    a -= cyl_y(d.STUB_BOLT_D, d.STUB_END_Y - 1, web + 1)
    a -= Pos(0, web - 3, 0) * IN * Cone(2.75, 5.75, 3.001, align=(Align.CENTER, Align.CENTER, Align.MIN))
    y, w, r = d.SHAFT_END_Y + d.PIN_FROM_END, d.ADAPTER_SLOT_W / 2, d.ADAPTER_SLOT_R
    return a - Rot(0, -d.PIN_ANGLE, 0) * box(-r, r, y - 1, d.ADAPTER_END_Y + 1, -w, w)


# ---------------------------------------------------------------- what goes through wood and plate
PLATE_SCREWS = [(-155.0, 20.0), (53.0, 20.0), (53.0, -44.0), (-160.0, -72.0), (-118.0, -155.0)]     # hold the box
CABLE_HOLES = {"mains": (56.5, -72.0, 9.0), "switches": (-140.0, -155.0, 7.0)}      # x, z, diameter: into the machine


def plate_holes(y0, y1):
    s = None
    for x, z, dia in [(*b, 6.6) for b in BOLTS] + [(*b, d.M5_CLEAR_D) for b in PLATE_SCREWS] + list(CABLE_HOLES.values()):
        c = cyl_y(dia, y0, y1, x, z)
        s = c if s is None else s + c
    return s


def plywood():
    """Same outline as the plate drawn behind it; its real outline is not decided."""
    w = box(-210, 200, d.WOOD_FRONT_Y, 0, -260, 45)
    (x0, x1), (z0, z1), g = d.BOX_X, d.BOX_Z, d.WALL + 0.5
    w -= box(x0 - g, x1 + g, d.WOOD_FRONT_Y - 1, -d.WOOD_POCKET_T, z0 - g, z1 + g)
    f = d.FILTER_SQ / 2 + 2                                # room for the dust filter and the air beside the box
    w -= box(-203, x0, d.WOOD_FRONT_Y - 1, -d.WOOD_POCKET_T, d.FAN_Z - f, d.FAN_Z + f)
    w += box(-42, 42, -d.GB_PAD_T, -d.WOOD_POCKET_T, -d.GB_NEAR - 1, d.BOX_Z[1] - 0.5)      # thicker under the gearbox
    w -= cyl_y(d.PLATE_HOLE_D, -30, 5)
    w -= box(110 - 36, 110 + 36, -30, 5, -38, 34)          # emergency stop
    return w - plate_holes(-30, 5)


# ---------------------------------------------------------------- printed parts
def posts():
    (x0, x1), (z0, z1), p = d.BOX_X, d.BOX_Z, d.POST
    return [(x, z) for x in (x0 + p / 2, x1 - p / 2) for z in (z0 + p / 2, z1 - p / 2)]


def _psu(x, z):
    """From along the supply (from the terminal end) and across it to the machine's x and z."""
    return d.PSU_X + d.PSU_L - x, d.PSU_Z + d.PSU_W - z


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
    side = Pos(d.BOX_X[0] - w / 2, d.FAN_Y, d.FAN_Z) * Rot(0, 90, 0)
    b -= side * Cylinder(d.FAN_OPEN_D / 2, w + 2)
    for x, y in fan_holes():
        b -= side * Pos(x, y) * Cylinder(2.2, w + 2)
    n = int((d.SLOT_X[1] - d.SLOT_X[0]) // d.SLOT_PITCH)
    for i in range(n + 1):
        x = d.SLOT_X[0] + i * d.SLOT_PITCH
        b -= box(x - d.SLOT_W / 2, x + d.SLOT_W / 2, *d.SLOT_Y, d.BOX_Z[0] - w - 1, d.BOX_Z[0] + 1)
    (x0, x1), (z0, z1) = d.BACK_OPENING
    return b - box(x0, x1, d.BOX_IN_Y - 0.01, back + 1, z0, z1)


def front_panel():
    (bx0, bx1), (bz0, bz1) = d.BOX_X, d.BOX_Z
    y0, y1, t = d.PANEL_OUT_Y, d.PANEL_IN_Y, d.RIB_W / 2
    p = Pos(0, y1, 0) * extrude(_outline(d.WALL, 6), d.WALL)

    def at(x, y):
        return d.CARD_X + x, d.CARD_Z + y
    # ribs: a frame just inside the box's walls, and a grid over the supply and around the card
    rim, e, post = 0.4, y1 + d.RIB_H, d.POST + 0.6
    ribs = [(bx0 + post, bx1 - post, bz0 + rim, bz0 + rim + d.RIB_W), (bx0 + post, -46.0, bz1 - rim - d.RIB_W, bz1 - rim)]
    f = d.FAN_SQ / 2 + 1.5
    ribs += [(bx0 + rim, bx0 + rim + d.RIB_W, a, b) for a, b in ((bz0 + post, d.FAN_Z - f), (d.FAN_Z + f, bz1 - post))]
    ribs += [
        (bx1 - rim - d.RIB_W, bx1 - rim, d.SW_Z + d.SW_BEZEL_H / 2 + 2, bz1 - post)]
    mid = d.CARD_Z + 46.0
    ribs += [(bx0 + 1, bx1 - 1, mid - t, mid + t)]
    ribs += [(x - t, x + t, bz0 + 1, mid) for x in (d.CARD_X + 36, d.CARD_X + 80, -20.0, 22.0)]
    ribs += [(x - t, x + t, mid, -63.0) for x in (-20.0, 22.0)]      # none in front of motor and gearbox
    for a, b, c, f in ribs:
        p += box(a, b, y1 - 0.5, e, c, f)
    bosses = [(at(*h), d.CARD_FRONT_Y) for h in d.CARD_HOLES] + [(h, d.CARD_FRONT_Y - 4.6) for h in d.DISPLAY_HOLES]
    for (x, z), end in bosses:
        p += cyl_y(7 if end == d.CARD_FRONT_Y else 6, y1, end, x, z)
    x, z = d.SW_X, d.SW_Z
    p -= box(x - d.SW_CUT_W / 2, x + d.SW_CUT_W / 2, y0 - 1, y1 + 10, z - d.SW_CUT_H / 2, z + d.SW_CUT_H / 2)
    x, z = d.DISPLAY_X, d.DISPLAY_Z
    p -= box(x - 38.4, x + 38.4, y0 - 1, y1 + 10, z - 9.9, z + 9.9)
    x, z = at(*d.KNOB)
    p -= cyl_y(7.6, y0 - 1, y1 + 1, x, z)
    for (x, z), end in bosses:
        p -= cyl_y(d.M3_PRINT_D, y0 + 1, end + 1, x, z)
    for x, z in posts():
        p -= cyl_y(d.M3_CLEAR_D, y0 - 1, y1 + 1, x, z)
    return p


# ---------------------------------------------------------------- bought parts
PSU_TERMINALS = ["L", "N", "earth", "-V 1", "-V 2", "+V 1", "+V 2"]     # downwards in the box


def psu_terminal(name):
    """Where the wire ends, in front of the screw."""
    x, z = _psu(7, 16 + 10 * PSU_TERMINALS.index(name))
    return x, d.BOX_IN_Y - 14, z


def supply():
    """Drawn lying down with the terminals to the left, then turned so that they are to the right."""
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
    stand = Pos(d.PSU_X + d.PSU_L, d.BOX_IN_Y, d.PSU_Z + d.PSU_W) * Rot(0, 180, 0)
    return stand * case, stand * block, stand * screws


def fan_holes():
    return [(sx * d.FAN_HOLES / 2, sy * d.FAN_HOLES / 2) for sx in (-1, 1) for sy in (-1, 1)]


def fan():
    """Frame, rotor and the filter outside. Local z into the box, from its inner wall."""
    F, low, high = Pos(d.BOX_X[0], d.FAN_Y, d.FAN_Z) * Rot(0, 90, 0), (Align.CENTER, Align.CENTER, Align.MIN), (Align.CENTER, Align.CENTER, Align.MAX)
    frame = extrude(RectangleRounded(d.FAN_SQ, d.FAN_SQ, 4), d.FAN_T) - Cylinder(d.FAN_OPEN_D / 2, 99)
    rotor = Pos(0, 0, 2) * Cylinder(13, d.FAN_T - 3, align=low)
    for i in range(7):
        rotor += Rot(0, 0, i * 360 / 7) * Pos(18.5, 0, d.FAN_T / 2) * Rot(35, 0, 0) * Box(17, 11, 1.2)
    filt = Pos(0, 0, -d.WALL) * extrude(RectangleRounded(d.FILTER_SQ, d.FILTER_SQ, 4), -d.FILTER_T)
    for i in range(-3, 4):                                 # grille
        filt -= Pos(0, 8 * i, -d.WALL - d.FILTER_T) * Box(54, 4, 6)
    for x, y in fan_holes():
        frame -= Pos(x, y) * Cylinder(2.2, 99)
        filt -= Pos(x, y, -d.WALL) * Cylinder(2.2, 9) + Pos(x, y, -d.WALL - 2) * Cylinder(3.8, 20, align=high)
    return F * frame, F * rotor, F * filt


def mains_switch():
    x, z, y = d.SW_X, d.SW_Z, d.PANEL_OUT_Y
    w, h = d.SW_BEZEL_W / 2, d.SW_BEZEL_H / 2
    body = box(x - w, x + w, y - 3, y, z - h, z + h) - box(x - 8, x + 8, y - 4, y - 1, z - 13, z + 13)
    body += box(x - 10.9, x + 10.9, y - 0.5, y + d.SW_DEPTH, z - 15, z + 15)
    rocker = extrude(Plane((x, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0)) * Polygon(
        (y - 1, z - 12.8), (y - 3.5, z - 12.8), (y - 4, z), (y - 7, z + 12.8), (y - 1, z + 12.8), align=None), 7.8, both=True)
    tabs = None
    for tx, tz in switch_tabs():
        t = box(tx - 3.15, tx + 3.15, y + d.SW_DEPTH, y + d.SW_DEPTH + d.SW_TAB, tz - 0.4, tz + 0.4)
        tabs = t if tabs is None else tabs + t
    return body, rocker, tabs


def switch_tabs():
    """In L, in N, out L, out N."""
    return [(d.SW_X + sx * d.SW_TAB_X, d.SW_Z + sz * d.SW_TAB_Z) for sz in (1, -1) for sx in (1, -1)]


# ---------------------------------------------------------------- screws (plain shanks, no thread)
def _socket_screw(dia, length, head_d, head_h, key):
    """Head on top of z = 0, shank down."""
    s = extrude(Circle(head_d / 2), head_h) + extrude(Circle(dia / 2), -length)
    return s - Pos(0, 0, head_h) * extrude(RegularPolygon(key / 2 / cos(radians(30)), 6), -head_h * .6)


FRONT = Rot(90, 0, 0)        # local z out of the machine, towards the viewer


def screws():
    out = []
    for i, (x, z) in enumerate(BOLTS):                     # from inside the machine into the gearbox
        out.append((f"M6 x 25 gearbox screw {i + 1}", Pos(x, d.PLATE_T + 1.6, z) * IN * _socket_screw(6, 25, 10, 6, 5)))
        out.append((f"M6 washer {i + 1}", cyl_y(12, d.PLATE_T, d.PLATE_T + 1.6, x, z) - cyl_y(6, 0, 9, x, z)))
    for i, (x, z) in enumerate(PLATE_SCREWS):
        out.append((f"M5 x 20 box screw {i + 1}", Pos(x, d.BOX_IN_Y, z) * FRONT * _socket_screw(5, 20, 8.5, 5, 4)))
        nut = extrude(RegularPolygon(4 / cos(radians(30)), 6) - Circle(2.5), 4.7)
        out.append((f"M5 nut {i + 1}", Pos(x, d.PLATE_T, z) * IN * nut))
    for i, (x, z) in enumerate(posts()):
        out.append((f"M3 x 10 panel screw {i + 1}", Pos(x, d.PANEL_OUT_Y, z) * FRONT * _socket_screw(3, 10, 5.5, 3, 2.5)))
    head = extrude(Circle(4.8), -0.2) + Pos(0, 0, -3) * Cone(2.5, 4.8, 2.8, align=(Align.CENTER, Align.CENTER, Align.MIN))
    y = d.SHAFT_END_Y - 0.5
    out.append(("M5 x 70 countersunk bolt through the adapter", Pos(0, y, 0) * IN * (head + extrude(Circle(2.5), -70))))
    out.append(("M5 washer in the gearbox", cyl_y(10, d.STUB_END_Y - 1, d.STUB_END_Y) - cyl_y(5, -90, 0)))
    nut = extrude(RegularPolygon(4 / cos(radians(30)), 6) - Circle(2.5), -4.7)
    out.append(("M5 nut in the gearbox", Pos(0, d.STUB_END_Y - 1, 0) * IN * nut))
    F = Pos(d.BOX_X[0], d.FAN_Y, d.FAN_Z) * Rot(0, 90, 0)
    for i, (x, y) in enumerate(fan_holes()):
        out.append((f"M4 x 25 fan screw {i + 1}", F * Pos(x, y, -d.WALL - 2) * Rot(180, 0, 0) * _socket_screw(4, 25, 7, 4, 3)))
        nut = extrude(RegularPolygon(3.5 / cos(radians(30)), 6) - Circle(2), 3.2)
        out.append((f"M4 nut {i + 1}", F * Pos(x, y, d.FAN_T) * nut))
    for i, (cx, cy) in enumerate(d.CARD_HOLES):
        y = d.CARD_FRONT_Y + d.CARD_T
        out.append((f"M3 x 6 card screw {i + 1}", Pos(d.CARD_X + cx, y, d.CARD_Z + cy) * IN * _socket_screw(3, 6, 5.5, 3, 2.5)))
    for i, (cx, cy) in enumerate(d.DISPLAY_HOLES):
        y = d.CARD_FRONT_Y - 3
        out.append((f"M3 x 6 display screw {i + 1}", Pos(cx, y, cy) * IN * _socket_screw(3, 6, 5.5, 3, 2.5)))
    for sx in (-1, 1):
        for sz in (-1, 1):
            at = Pos(-d.GB_AXIS_TO_MOTOR - 9, d.GB_MID_Y + sx * d.M_HOLES / 2, sz * d.M_HOLES / 2 - d.GB_WORM_OFFSET)
            out.append((f"M4 x 16 motor screw {len(out)}", at * Rot(0, -90, 0) * _socket_screw(4, 16, 7, 4, 3)))
    return out
