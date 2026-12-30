"""Shapes of everything but the card and the wires, already in the machine's axes."""
from math import cos, radians, sin

from build123d import (Align, Axis, Box, Circle, Cone, Cylinder, Plane, Polygon, Pos, Rectangle, RectangleRounded,
                       RegularPolygon, Rot, chamfer, extrude, loft)

import card
import dimensions as d

TURN = Rot(0, -90, 0)        # the drive is drawn with the motor to the left, then turned so that it points down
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
    # the large opening's near corner, read from a photo, +-5 mm
    opening = Plane.XZ * Polygon((32, -55), (65, -55), (260, 18), (260, -245), (32, -245), align=None)
    p -= extrude(opening, 20, both=True) + half_round(-5, 10)
    return p - holes(steel_holes(), -1, 10)


def half_round(y0, y1):
    """An opening with a bolt in it, low on the plate; read from a photo. The wood leaves it free."""
    return cyl_y(51, y0, y1, -82, -252) + box(-107.5, -56.5, y0, y1, -262, -252)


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
    M, low = _motor_frame(False), (Align.CENTER, Align.CENTER, Align.MIN)
    body += M * extrude(RectangleRounded(d.GB_FLANGE_SQ, d.GB_FLANGE_SQ, 3), d.GB_FLANGE_T)
    body += M * Cylinder(24, 20, align=low)
    body -= M * Cylinder(d.GB_RECESS_D / 2, 4, align=low) + M * Cylinder(d.GB_IN_D / 2, 32, align=low)
    body -= M * Pos(-3.7, 0, 0) * Box(7.4, d.GB_IN_KEY_W, 32, align=low)
    for sx in (-1, 1):
        for sy in (-1, 1):
            body -= M * Pos(sx * d.M_HOLES / 2, sy * d.M_HOLES / 2, 0) * Cylinder(1.65, 12, align=low)
    return TURN * (body - cyl_y(20, d.GB_FRONT_Y - 1, d.GB_BACK_Y + 1))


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


def _motor_frame(turned=True):
    """Local z along the motor's shaft, z = 0 at the mounting face."""
    f = Pos(-d.GB_AXIS_TO_MOTOR, d.GB_MID_Y, -d.GB_WORM_OFFSET) * Rot(0, 90, 0)
    return TURN * f if turned else f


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
    y0, web = d.GB_BACK_Y + 0.5, d.SHAFT_END_Y - d.ADAPTER_GAP
    k = d.STUB_KEY_W / 2
    a = cyl_y(d.STUB_D, d.STUB_END_Y, y0) + box(-k, k, d.STUB_END_Y, y0, 0, d.STUB_KEY_TOP)
    a += loft([Pos(0, y0, 0) * IN * Circle(d.ADAPTER_NECK_D / 2), Pos(0, 0, 0) * IN * Circle(d.ADAPTER_D / 2)])
    a += cyl_y(d.ADAPTER_D, 0, d.ADAPTER_END_Y) - cyl_y(d.ADAPTER_BORE, web, d.ADAPTER_END_Y + 1)
    a -= cyl_y(d.STUB_BOLT_D, d.STUB_END_Y - 1, web + 1)
    a -= Pos(0, web - 3, 0) * IN * Cone(2.75, 5.75, 3.001, align=(Align.CENTER, Align.CENTER, Align.MIN))
    y, w, r = d.SHAFT_END_Y + d.PIN_FROM_END, d.ADAPTER_SLOT_W / 2, d.ADAPTER_SLOT_R
    return a - Rot(0, -d.PIN_ANGLE, 0) * box(-r, r, y - 1, d.ADAPTER_END_Y + 1, -w, w)


# ---------------------------------------------------------------- what goes through wood and plate
PLATE_SCREWS = [(-128.0, 24.0), (-60.0, 20.0), (-21.0, -68.0), (-21.0, -148.0), (-134.0, -189.0), (18.0, -190.0)]     # hold everything
CABLE_HOLES = {"mains": (8.0, -158.0), "switches": (-21.0, -100.0)}      # x, z: from inside the machine
EARTH = (-24.0, -180.0)                                                  # earth screw in the white plate


def steel_holes():
    """x, z, diameter in the white plate. The gearbox is not screwed to it."""
    return [(*p, d.M5_TAP_D) for p in [*PLATE_SCREWS, EARTH]] + [(*p, d.CABLE_STEEL_D) for p in CABLE_HOLES.values()]


def wood_holes():
    return [(*p, d.M5_CLEAR_D) for p in PLATE_SCREWS] + [(*p, d.GLAND_WOOD_D) for p in CABLE_HOLES.values()] + [(*EARTH, d.EARTH_HOLE_D)]


def box_holes():
    return [(*p, d.M5_CLEAR_D) for p in PLATE_SCREWS] + [(*p, d.GLAND_D) for p in CABLE_HOLES.values()] + [(*EARTH, d.EARTH_HOLE_D)]


def rect(x0, x1, y0, y1):
    return Pos((x0 + x1) / 2, (y0 + y1) / 2) * Rectangle(x1 - x0, y1 - y0)


def holes(places, y0, y1):
    s = None
    for x, z, dia in places:
        c = cyl_y(dia, y0, y1, x, z)
        s = c if s is None else s + c
    return s


def plywood():
    """Same outline as the plate drawn behind it; its real outline is not decided."""
    w = box(-210, 200, d.WOOD_FRONT_Y, 0, -260, 45)
    (x0, x1), (z0, z1), g = d.BOX_X, d.BOX_Z, d.WALL + 0.5
    w -= box(x0 - g, x1 + g, d.WOOD_FRONT_Y - 1, -d.WOOD_POCKET_T, z0 - g, z1 + g)
    w += cyl_y(d.GB_PAD_D, -d.GB_PAD_T, -d.WOOD_POCKET_T) & box(-60, 60, -30, 5, -60, d.GB_PAD_TOP)      # thicker under the gearbox
    w -= cyl_y(d.GB_PLATE_D + 0.4, -d.GB_PLATE_T, 1) + holes([(*b, 6.6) for b in BOLTS], -30, 5) + half_round(-30, 5)
    for x, z in psu_holes():                              # room for the heads of the supply's screws
        w -= cyl_y(d.PSU_RECESS_D, -d.WOOD_POCKET_T - 1, -d.WOOD_POCKET_T + d.PSU_RECESS_DEEP, x, z)
    w -= cyl_y(d.PLATE_HOLE_D, -30, 5)
    w -= box(110 - 36, 110 + 36, -30, 5, -38, 34)          # emergency stop
    return w - holes(wood_holes(), -30, 5)


def gearbox_plate():
    """Aluminium disc in the wood's back. The gearbox's screws are countersunk in it, so nothing sticks out towards the white plate."""
    p = cyl_y(d.GB_PLATE_D, -d.GB_PLATE_T, 0) - cyl_y(d.PLATE_HOLE_D, -30, 5)
    for x, z in BOLTS:
        p -= cyl_y(6.6, -30, 5, x, z) + Pos(x, 0.01, z) * Rot(90, 0, 0) * Cone(6.3, 3.3, 3.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
    return p


# ---------------------------------------------------------------- printed parts
def lid_screws():
    """For each lid screw: its place on the outside of the box, with local z out of the box, and its block's size."""
    (x0, x1), (z0, z1), w, y = d.BOX_X, d.BOX_Z, d.WALL, d.LID_SCREW_Y
    walls = {"left": lambda s: Pos(x0 - w, y, s) * Rot(0, -90, 0), "right": lambda s: Pos(x1 + w, y, s) * Rot(0, 90, 0),
             "bottom": lambda s: Pos(s, y, z0 - w) * Rot(180, 0, 0)}
    return [(walls[wall](s), size) for wall, s, size in d.LID_SCREWS]


def _psu(x, z):
    """From along the supply (from the terminal end) and across it (from the side with the voltage screw) to the machine's x and z."""
    return d.PSU_X + d.PSU_W - z, d.PSU_Z + x


def psu_holes():
    return [_psu(d.PSU_HOLE_FROM_END + i * d.PSU_HOLE_PITCH, d.PSU_HOLE_FROM_SIDE) for i in (0, 1)]


def _outline(grow, r):
    (x0, x1), (z0, z1) = d.BOX_X, d.BOX_Z
    return Pos((x0 + x1) / 2, 0, (z0 + z1) / 2) * Rot(90, 0, 0) * RectangleRounded(x1 - x0 + 2 * grow, z1 - z0 + 2 * grow, r)


def _along_y(profile, y0, y1):
    """A profile drawn in x and z, from y0 to y1."""
    return extrude(Plane((0, (y0 + y1) / 2, 0), x_dir=(1, 0, 0), z_dir=(0, -1, 0)) * profile, (y1 - y0) / 2, both=True)


def side_ribs():
    (x0, x1), (z0, z1), t = d.BOX_X, d.BOX_Z, d.RIB_W / 2
    s = None
    for wall, places, h in d.SIDE_RIBS:
        for c in places:
            a, b, e, f = {"left": (x0 - 1, x0 + h, c - t, c + t), "right": (x1 - h, x1 + 1, c - t, c + t),
                          "top": (c - t, c + t, z1 - h, z1 + 1), "bottom": (c - t, c + t, z0 - 1, z0 + h)}[wall]
            r = box(a, b, d.SIDE_RIB_END_Y, d.BOX_IN_Y + 1, e, f)
            s = r if s is None else s + r
    return s


def box_body():
    w, back, front = d.WALL, d.BOX_BACK_Y, d.PANEL_IN_Y
    b = Pos(0, back, 0) * extrude(_outline(w, 6), back - front) - Pos(0, d.BOX_IN_Y, 0) * extrude(_outline(0, 3), 200)
    b += side_ribs()
    for at, _ in lid_screws():                             # countersunk, flush with the box
        b -= at * (Cylinder(d.M3_CLEAR_D / 2, 9) + Pos(0, 0, -0.85) * Cone(1.6, 3.3, 1.72))
    b -= holes(box_holes(), d.BOX_IN_Y - 1, back + 1)
    for x, z in psu_holes():                              # countersunk from behind, the box lies flat on the wood
        b -= cyl_y(d.M3_CLEAR_D, d.BOX_IN_Y - 1, back + 1, x, z)
        b -= loft([Pos(x, back + .01, z) * Rot(90, 0, 0) * Circle(3.2), Pos(x, back - 1.6, z) * Rot(90, 0, 0) * Circle(1.7)])
    (x0, x1), (y0, y1), t = d.SLOT_BOTTOM_X, d.SLOT_Y, d.SLOT_W / 2
    for i in range(int((x1 - x0) / d.SLOT_PITCH) + 1):
        x = x1 - i * d.SLOT_PITCH
        b -= box(x - t, x + t, y0, y1, d.BOX_Z[0] - w - 1, d.BOX_Z[0] + 1)
    o = w + 1
    for wall, out, (z0, z1) in ((d.BOX_X[0], -1, d.SLOT_LEFT_Z), (d.BOX_X[1], 1, d.SLOT_RIGHT_Z)):
        for i in range(int((z1 - z0) / d.SLOT_PITCH) + 1):
            z = z0 + i * d.SLOT_PITCH
            prof = Polygon((wall - out, z - t + 1), (wall - out, z + t + 1), (wall + out * o, z + t - o), (wall + out * o, z - t - o), align=None)
            b -= _along_y(prof, y0, y1)
    b -= box(d.BOX_X[1] - 1, d.BOX_X[1] + w + 1, d.SW_Y - d.SW_CUT_W / 2, d.SW_Y + d.SW_CUT_W / 2,
             d.SW_Z - d.SW_CUT_H / 2, d.SW_Z + d.SW_CUT_H / 2)
    y, z = card.usb()
    side = Pos(d.BOX_X[0], y, z) * Rot(0, -90, 0) * extrude(RectangleRounded(d.USB_W, d.USB_H, 2), d.WALL + 1, both=True)
    b -= side
    b -= Pos(d.BOX_X[0] - w, y, z) * Rot(0, -90, 0) * extrude(RectangleRounded(d.USB_W + 4, d.USB_H + 4, 3), d.USB_RELIEF, both=True)
    return b - (cyl_y(d.BACK_OPENING_D, d.BOX_IN_Y - 0.01, back + 1) & box(-60, 60, -30, 5, -60, d.BOX_Z[1]))


def front_panel():
    (bx0, bx1), (bz0, bz1) = d.BOX_X, d.BOX_Z
    y0, y1, t = d.PANEL_OUT_Y, d.PANEL_IN_Y, d.RIB_W / 2
    p = Pos(0, y1, 0) * extrude(_outline(d.WALL, 6), d.WALL)

    def at(x, y):
        return d.CARD_X + x, d.CARD_Z + y
    # a frame that goes inside the box's walls and takes the screws, and a grid over the supply and around the card
    rim, w = d.LID_GAP, d.RIB_W
    low, mid = bz0 + 34.0, d.CARD_Z - 8.0                  # none in front of motor and gearbox, there is no room
    ribs = [(bx0 + 2, bx1 - 2, bz0 + rim, bz0 + rim + w), (bx0 + 2, -44.0, bz1 - rim - w, bz1 - rim),
            (bx0 + rim, bx0 + rim + w, bz0 + 2, bz1 - 2), (bx1 - rim - w, bx1 - rim, bz0 + 2, -64.0),
            (bx1 - rim - w, bx1 - rim, -48.0, bz1 - 2)]
    ribs = [(*r, d.RIB_H) for r in ribs]

    def across(z, a, b, h):
        ribs.append((a, b, z - t, z + t, h))

    def upright(x, a, b, h):
        ribs.append((x - t, x + t, a, b, h))
    left, right = bx0 + 1, bx1 - 1
    for z in (mid, low):                                   # below the card
        across(z, left, right, d.RIB_HIGH)
    for x in (-107.0, -71.0, -35.0, 1.0, 30.0):
        upright(x, bz0 + 1, mid, d.RIB_HIGH)
    across(0.0, left, -44.0, d.RIB_HIGH)                   # above the card, left of the gearbox
    for x in (-118.0, -93.0, -68.0):
        upright(x, -38.0, bz1 - 1, d.RIB_HIGH)
    x, z = at(*d.KNOB)                                     # in front of the card: around the knob, below the display
    across(z + 37.5, left, -10.0, d.RIB_H)
    across(z, left, x - 10, d.RIB_H)
    across(z, x + 10, -34.0, d.RIB_H)
    for dx in (-21.5, 21.5):
        upright(x + dx, mid, z + 37.5, d.RIB_H)
    for x in (-34.0, -10.0):                               # between the card and the motor
        upright(x, mid, -43.0, d.RIB_HIGH)
    for z in (-75.0, -98.0, -121.0):                       # in front of the motor
        across(z, -34.0, right, d.RIB_LOW)
    for x in (12.0, 36.0):
        upright(x, mid, -66.0, d.RIB_LOW)
    for a, b, c, f, h in ribs:
        p += box(a, b, y1 - 0.5, y1 + h, c, f)
    inside = Pos(0, y1 + 20, 0) * extrude(_outline(-rim, 3), 21)
    for wall, s, size in d.LID_SCREWS:
        h, a = size / 2, y1 - 0.5
        c = d.LID_SCREW_Y + (4.0 if size > 8 else 3.0)
        p += {"left": lambda: box(bx0, bx0 + size, a, c, s - h, s + h), "right": lambda: box(bx1 - size, bx1, a, c, s - h, s + h),
              "bottom": lambda: box(s - h, s + h, a, c, bz0, bz0 + size)}[wall]() & inside
    bosses = [(at(*h), d.CARD_FRONT_Y) for h in d.CARD_HOLES] + [(h, d.DISPLAY_BOARD_Y) for h in d.DISPLAY_HOLES]
    for (x, z), end in bosses:
        p += cyl_y(7 if end == d.CARD_FRONT_Y else 6, y1, end, x, z)
    x, z = d.DISPLAY_X, d.DISPLAY_Z
    w, h = d.DIGITS[0] / 2 + d.DIGITS_PLAY, d.DIGITS[1] / 2 + d.DIGITS_PLAY
    p -= box(x - w, x + w, y0 - 1, y1 + 10, z - h, z + h)
    x, z = at(*d.KNOB)
    p -= cyl_y(7.6, y0 - 1, y1 + 1, x, z)
    for (x, z), end in bosses:
        p -= cyl_y(d.M3_PRINT_D, y0 + 1, end + 1, x, z)
    for at, _ in lid_screws():
        p -= at * Pos(0, 0, -d.WALL - 5) * Cylinder(d.M3_PRINT_D / 2, 10)
    return p


# ---------------------------------------------------------------- bought parts
PSU_TERMINALS = ["L", "N", "earth", "-V 1", "-V 2", "+V 1", "+V 2"]     # from left to right in the box


def _psu_terminal(i):
    return d.PSU_W - 16 - 9.5 * i


def psu_terminal(name):
    """The lower end of the wire's lug. It reaches out below the supply, so there must be room there."""
    x, z = _psu(d.PSU_TERMINAL_IN, _psu_terminal(PSU_TERMINALS.index(name)))
    return x, d.BOX_IN_Y - 14.1, z - 19


def lugs():
    """Insulated fork lugs under the terminal screws."""
    s = None
    for name in ("L", "N", "earth", "-V 1", "+V 1"):
        x, y, z = psu_terminal(name)
        one = box(x - 3.2, x + 3.2, y + 1.3, y + 2.1, z + 13, z + 22) + Pos(x, y, z + 7) * Cylinder(2.1, 14)
        s = one if s is None else s + one
    return s


def glands():
    """M16 cable glands in the box's back, with their nuts in the wood."""
    out = []
    for name, (x, z) in CABLE_HOLES.items():
        g = Pos(x, d.BOX_IN_Y, z) * Rot(90, 0, 0) * (extrude(RegularPolygon(d.GLAND_HEX / 2 / cos(radians(30)), 6), 6)
                                                     + extrude(Circle(d.GLAND_HEX / 2), d.GLAND_IN))
        g += cyl_y(16, d.BOX_IN_Y, -0.2, x, z)
        g += Pos(x, d.BOX_BACK_Y, z) * IN * extrude(RegularPolygon(d.GLAND_HEX / 2 / cos(radians(30)), 6), 4.8)
        out.append((f"Cable gland M16, {name}", g - cyl_y(9, -60, 5, x, z)))
    return out


def centring_ring():
    """A tool: centres the wood on the lift shaft while the white plate is drilled. In the wood's 48 mm hole and over the shaft's end."""
    r = cyl_y(d.PLATE_HOLE_D - 0.4, -d.GB_PAD_T, -0.5) + cyl_y(27, -0.5, 16)
    return r - cyl_y(d.ADAPTER_BORE, -40, 30)


def supply():
    """Drawn lying down with the terminals to the left, then stood up with the terminals down."""
    y1 = 0.0
    y0 = y1 - d.PSU_H
    case = box(0, d.PSU_L, y0, y1, 0, d.PSU_W)
    case -= box(-1, 13, y0 - 1, y1 - 1.5, 4, d.PSU_W - 4)          # the open terminal end
    for i in range(12):                                            # the mesh, hinted at
        for j in range(5):
            case -= Pos(28 + 10.5 * i, y0, 17 + 15 * j) * IN * Cylinder(3, 1.6)
    for i in (0, 1):
        case -= cyl_y(2.5, y1 - 3, y1 + 1, d.PSU_HOLE_FROM_END + i * d.PSU_HOLE_PITCH, d.PSU_HOLE_FROM_SIDE)
    block = box(1.5, 13, y1 - 12, y1 - 1.5, d.PSU_W - 78.5, d.PSU_W - 10)
    for i in range(8):
        block += box(1.5, 13, y1 - 17, y1 - 12, _psu_terminal(i - .5) - .8, _psu_terminal(i - .5) + .8)
    screws = None
    for i in range(7):
        s = cyl_y(6, y1 - 14.1, y1 - 12.9, d.PSU_TERMINAL_IN, _psu_terminal(i))
        screws = s if screws is None else screws + s
    stand = Pos(d.PSU_X + d.PSU_W, d.BOX_IN_Y, d.PSU_Z) * Rot(0, -90, 0)
    return stand * case, stand * block, stand * screws


def mains_switch():
    """Drawn facing the viewer, then turned into the box's right side."""
    x = y = z = 0.0
    w, h = d.SW_BEZEL_W / 2, d.SW_BEZEL_H / 2
    body = box(x - w, x + w, y - 3, y, z - h, z + h) - box(x - 8, x + 8, y - 4, y - 1, z - 13, z + 13)
    body += box(x - 10.9, x + 10.9, y - 0.5, y + d.SW_DEPTH, z - 15, z + 15)
    rocker = extrude(Plane((x, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0)) * Polygon(
        (y - 1, z - 12.8), (y - 3.5, z - 12.8), (y - 4, z), (y - 7, z + 12.8), (y - 1, z + 12.8), align=None), 7.8, both=True)
    tabs = None
    for tx, tz in [(sx * d.SW_TAB_Y, sz * d.SW_TAB_Z) for sx in (1, -1) for sz in (1, -1)]:
        t = box(tx - 3.15, tx + 3.15, y + d.SW_DEPTH, y + d.SW_DEPTH + d.SW_TAB, tz - 0.4, tz + 0.4)
        tabs = t if tabs is None else tabs + t
    side = Pos(d.BOX_X[1] + d.WALL, d.SW_Y, d.SW_Z) * Rot(0, 0, 90)
    return side * body, side * rocker, side * tabs


def switch_tabs():
    """Where the wires end: in L, in N, out L, out N."""
    x = d.BOX_X[1] + d.WALL - d.SW_DEPTH - d.SW_TAB - 1
    return [(x, d.SW_Y + sy * d.SW_TAB_Y, d.SW_Z + sz * d.SW_TAB_Z) for sz in (1, -1) for sy in (1, -1)]


# ---------------------------------------------------------------- screws (plain shanks, no thread)
def _socket_screw(dia, length, head_d, head_h, key):
    """Head on top of z = 0, shank down."""
    s = extrude(Circle(head_d / 2), head_h) + extrude(Circle(dia / 2), -length)
    return s - Pos(0, 0, head_h) * extrude(RegularPolygon(key / 2 / cos(radians(30)), 6), -head_h * .6)


FRONT = Rot(90, 0, 0)        # local z out of the machine, towards the viewer


def screws():
    out = []
    for i, (x, z) in enumerate(BOLTS):                     # from the wood's back into the gearbox, on the bench
        c = Pos(0, 0, -3.3) * Cone(3, 6, 3.0, align=(Align.CENTER, Align.CENTER, Align.MIN)) + Pos(0, 0, -0.3) * extrude(Circle(6), 0.1) + extrude(Circle(3), -20)
        out.append((f"M6 x 20 countersunk gearbox screw {i + 1}", Pos(x, 0, z) * IN * (c - extrude(RegularPolygon(2 / cos(radians(30)), 6), -2.5))))
    for i, (x, z) in enumerate(PLATE_SCREWS):              # from the front into threads in the white plate
        out.append((f"M5 x 16 mounting screw {i + 1}", Pos(x, d.BOX_IN_Y - 1, z) * FRONT * _socket_screw(5, 16, 8.5, 5, 4)))
        out.append((f"M5 washer {i + 1}", cyl_y(10, d.BOX_IN_Y - 1, d.BOX_IN_Y, x, z) - cyl_y(5, -20, 9, x, z)))
    out.append(("M5 x 10 earth screw", Pos(EARTH[0], -3, EARTH[1]) * FRONT * _socket_screw(5, 10, 8.5, 5, 4)))
    out.append(("Earth lugs and toothed washers", cyl_y(10, -3, 0, *EARTH) - cyl_y(5, -20, 9, *EARTH)))
    for i, (at, _) in enumerate(lid_screws()):
        s = Pos(0, 0, -1.7) * Cone(1.5, 3.0, 1.7, align=(Align.CENTER, Align.CENTER, Align.MIN)) + extrude(Circle(1.5), -8)
        out.append((f"M3 x 8 countersunk lid screw {i + 1}", at * (s - extrude(RegularPolygon(1 / cos(radians(30)), 6), -1.2))))
    for i, (x, z) in enumerate(psu_holes()):              # from behind, before the box goes on the wood
        s = Pos(0, 0, -1.7) * Cone(1.5, 3.0, 1.7, align=(Align.CENTER, Align.CENTER, Align.MIN)) + extrude(Circle(1.5), -5)
        out.append((f"M3 x 5 countersunk supply screw {i + 1}", Pos(x, d.BOX_BACK_Y, z) * IN * (s - extrude(RegularPolygon(1 / cos(radians(30)), 6), -1.2))))
    head = extrude(Circle(4.8), -0.2) + Pos(0, 0, -3) * Cone(2.5, 4.8, 2.8, align=(Align.CENTER, Align.CENTER, Align.MIN))
    y = d.SHAFT_END_Y - d.ADAPTER_GAP - 0.1
    out.append(("M5 x 70 countersunk bolt through the adapter", Pos(0, y, 0) * IN * (head + extrude(Circle(2.5), -70))))
    out.append(("M5 washer in the gearbox", cyl_y(10, d.STUB_END_Y - 1, d.STUB_END_Y) - cyl_y(5, -90, 0)))
    nut = extrude(RegularPolygon(4 / cos(radians(30)), 6) - Circle(2.5), -4.7)
    out.append(("M5 nut in the gearbox", Pos(0, d.STUB_END_Y - 1, 0) * IN * nut))
    for i, (cx, cy) in enumerate(d.CARD_HOLES):
        y = d.CARD_FRONT_Y + d.CARD_T
        out.append((f"M3 x 6 card screw {i + 1}", Pos(d.CARD_X + cx, y, d.CARD_Z + cy) * IN * _socket_screw(3, 6, 5.5, 3, 2.5)))
    for i, (cx, cy) in enumerate(d.DISPLAY_HOLES):
        y = d.DISPLAY_BOARD_Y + d.DISPLAY_BOARD[2]
        out.append((f"M3 x 6 display screw {i + 1}", Pos(cx, y, cy) * IN * _socket_screw(3, 6, 5.5, 3, 2.5)))
    for sx in (-1, 1):
        for sz in (-1, 1):
            at = TURN * Pos(-d.GB_AXIS_TO_MOTOR - 9, d.GB_MID_Y + sx * d.M_HOLES / 2, sz * d.M_HOLES / 2 - d.GB_WORM_OFFSET)
            out.append((f"M4 x 16 motor screw {len(out)}", at * Rot(0, -90, 0) * _socket_screw(4, 16, 7, 4, 3)))
    return out
