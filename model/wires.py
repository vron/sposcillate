"""Cables and wires, as routes of points with a colour and a diameter."""
from build123d import Circle, FilletPolyline, Plane, Polyline, Vector, sweep

import card
import dimensions as d
import parts

RED, BLACK, BLUE, BROWN, EARTH, GREEN, GREY = "#d23b2f", "#1d1e20", "#2b62c4", "#7a4a2a", "#8bbf2f", "#2f9a4b", "#6b7076"


def route(points, dia, bend):
    """A round wire through the points, with rounded corners (tighter where a stretch is short)."""
    pts = [Vector(*p) for p in points]
    pts = [p for i, p in enumerate(pts) if i == 0 or (p - pts[i - 1]).length > 0.05]
    if len(pts) == 2:
        path = Polyline(*pts)
    else:
        shortest = min((b - a).length for a, b in zip(pts, pts[1:]))
        path = FilletPolyline(*pts, radius=min(bend, 0.45 * shortest))
    return sweep(Plane(path @ 0, z_dir=path % 0) * Circle(dia / 2), path=path)


def wires():
    out = []
    # mains: from inside the machine through plate, wood and box (230 V). L and N go through the switch
    hx, hz = parts.CABLE_HOLES["mains"]
    y0 = d.BOX_IN_Y - d.GLAND_IN - 4
    out.append(("Mains", "Mains cable 230 V", route([(hx, 40, hz), (hx, y0, hz)], 7.5, 5), GREY))
    il, in_, ol, on = parts.switch_tabs()
    (xl, y, z), (xn, _, _), (xe, _, _) = (parts.psu_terminal(t) for t in ("L", "N", "earth"))
    a, b, c = hx + 2.9, hx, hx - 2.9
    low = d.BOX_Z[0] + 6.8                                  # along the floor, on its ribs, then up into the supply's terminals from below
    ex, ez = parts.EARTH
    for name, col, pts in [
        ("L to the switch", BROWN, [(a, y0, hz), (a, il[1], hz), il]),
        ("N to the switch", BLUE, [(b, y0, hz), (b, in_[1], hz), in_]),
        ("L to the supply", BROWN, [ol, (24, *ol[1:]), (24, ol[1], low + 3.2), (24, -61, low + 3.2), (xl, -61, low + 3.2), (xl, y, low + 3.2), (xl, y, z)]),
        ("N to the supply", BLUE, [on, (20, *on[1:]), (20, on[1], low), (xn, on[1], low), (xn, y, low), (xn, y, z)]),
        ("earth to the white plate", EARTH, [(c, y0, hz), (c, y0 - 3, hz), (c, y0 - 3, ez + 4), (ex + 1, y0 - 3, ez + 4), (ex + 1, -20, ez + 4), (ex + 7, -20, ez), (ex + 7, -2, ez)]),
        ("earth to the supply", EARTH, [(ex - 7, -2, ez), (ex - 7, -32, ez), (ex - 7, -32, low), (xe, -32, low), (xe, y, low), (xe, y, z)]),
    ]:
        out.append(("Mains", f"Mains {name}", route(pts, 2.6, 1.6), col))
    # 48 V from the supply's lower end, over the mains wires, forward and up to the card's lower edge
    plus, minus = card.plug_ends("J1")
    for t, col, (ex, ey, ez), lane in [("-V 1", BLACK, minus, 17), ("+V 1", RED, plus, 12)]:
        x, y, z = parts.psu_terminal(t)
        out.append(("48 V", f"48 V {'minus' if t[0] == '-' else 'plus'}",
                    route([(x, y, z), (x, y, z - 2), (x, ey, z - 2), (x, ey, ez - lane), (ex, ey, ez - lane), (ex, ey, ez)], 2.6, 1.6), col))
    # motor to the card, between the supply and the plugs
    side, low = d.GB_WORM_OFFSET - d.M_SQ / 2, -d.GB_AXIS_TO_MOTOR - d.M_LEN + 5
    for i, (pin, (ex, ey, ez)) in enumerate(zip(["B+", "B-", "A+", "A-"], card.plug_ends("J2")[::-1])):
        z, x, lane = low + 2.4 * i, -9.0 - 2.4 * i, d.CARD_Z - 30.5 + 2.4 * i
        out.append(("Motor wires", f"Motor wire {pin}",
                    route([(side, -43, z), (x, -43, z), (x, -43, lane), (ex, -43, lane), (ex, ey, lane), (ex, ey, ez)], 1.9, 1.2), [RED, BLUE, BLACK, GREEN][i]))
    # the eight existing wires from the height switches, from inside the machine
    hx, hz = parts.CABLE_HOLES["switches"]
    out.append(("Height switch wires", "Cable from the height switches", route([(hx, 40, hz), (hx, y0, hz)], 5.6, 5), GREY))
    colours = [BLACK, BROWN, RED, "#e08a2c", "#e2c931", GREEN, BLUE, "#8a52b5"]
    for i, (c, (ex, ey, ez)) in enumerate(zip(colours, card.plug_ends("J3")[::-1])):
        s = (hx - 1.95 + 1.3 * (i % 4), y0, hz + (-1.6 if i > 3 else 1.6))
        lane = d.CARD_Z - 20.5 - 1.4 * i
        out.append(("Height switch wires", f"Switch wire, pin {8 - i}",
                    route([s, (s[0], -63, lane), (ex, -63, lane), (ex, ey, lane), (ex, ey, ez)], 1.2, 3), c))
    # the display's four wires, through the opening in the card to the pads on its back
    (ox, oy), _ = d.WIRE_OPENING
    for i, (name, c, (ex, ey, ez)) in enumerate(zip(("VCC", "GND", "DIO", "CLK"), (RED, BLACK, GREEN, BLUE), sorted(card.display_pads()))):
        x, z, y = d.CARD_X + ox, d.CARD_Z + oy + 3.9 - 2.6 * i, ey + 2 + 1.3 * i
        out.append(("Display wires", f"Display wire {name}",
                    route([(x, d.CARD_FRONT_Y - 3, z), (x, y, z), (ex, y, ez), (ex, ey + 0.1, ez)], 1.0, 1.0), c))
    return out
