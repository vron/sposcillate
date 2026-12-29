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
    hx, hz, _ = parts.CABLE_HOLES["mains"]
    y0 = d.BOX_IN_Y - 3
    out.append(("Mains", "Mains cable 230 V", route([(hx, 40, hz), (hx, y0, hz)], 7.5, 5), GREY))
    (ilx, iz), (inx, _), (olx, oz), (onx, _) = parts.switch_tabs()
    end = d.PANEL_OUT_Y + d.SW_DEPTH + d.SW_TAB + 1
    (xl, y, z), (xn, _, _), (xe, _, _) = (parts.psu_terminal(t) for t in ("L", "N", "earth"))
    a, b, c = hz + 2.9, hz, hz - 2.9
    for name, col, pts in [
        ("L to the switch", BROWN, [(hx, y0, a), (hx, -36, a), (ilx, -36, a), (ilx, -36, iz), (ilx, end, iz)]),
        ("N to the switch", BLUE, [(hx, y0, b), (hx, -32, b), (inx, -32, b), (inx, -32, iz), (inx, end, iz)]),
        ("L to the supply", BROWN, [(olx, end, oz), (olx, -34, oz), (olx, -34, z), (4, -34, z), (4, -40, z), (xl, -40, z), (xl, y, z)]),
        ("N to the supply", BLUE, [(onx, end, oz), (onx, -29, oz), (onx, -29, z + 4), (9, -29, z + 4), (9, -43, z + 4), (9, -43, z), (xn, -43, z), (xn, y, z)]),
        ("earth", EARTH, [(hx, y0, c), (hx, -24, c), (14, -24, c), (14, -46, c), (14, -46, z), (xe, -46, z), (xe, y, z)]),
    ]:
        out.append(("Mains", f"Mains {name}", route(pts, 2.6, 1.6), col))
    # 48 V from the supply up along the box's left side to the card
    for t, col, y1, bend, up in [("-V 2", BLACK, -43.0, -111.7, 67), ("+V 1", RED, -40.0, -115.4, 73)]:
        x, y, z = parts.psu_terminal(t)
        ex, ey, ez = card.world(0, up, -d.CARD_T - 6)
        lane = z + 12
        out.append(("48 V", f"48 V {'minus' if t[0] == '-' else 'plus'}",
                    route([(x, y, z), (x, y1, z), (x, y1, lane), (bend, y1, lane), (bend, y1, ez), (bend, ey, ez), (ex + 6, ey, ez)], 2.6, 1.6), col))
    # motor to the card, between the supply and the card
    side, low = d.GB_WORM_OFFSET - d.M_SQ / 2, -d.GB_AXIS_TO_MOTOR - d.M_LEN + 5
    for i, col in enumerate([BLACK, GREEN, RED, BLUE]):
        ex, ey, ez = card.world(0, 30 + 2.75 + 5.5 * i, -d.CARD_T - 6)
        z, x = low + 2.4 * i, -9.0 + 2.4 * i
        out.append(("Motor wires", f"Motor wire {i + 1}",
                    route([(side, -43, z), (x - 7, -43, z), (x - 7, -43, ez), (-106, -43, ez), (-106, ey, ez), (ex + 6, ey, ez)], 1.9, 1.2), col))
    # the eight existing wires from the height switches, from inside the machine
    hx, hz, _ = parts.CABLE_HOLES["switches"]
    out.append(("Height switch wires", "Cable from the height switches", route([(hx, 40, hz), (hx, y0, hz)], 5.6, 5), GREY))
    colours = [BLACK, BROWN, RED, "#e08a2c", "#e2c931", GREEN, BLUE, "#8a52b5"]
    for i, c in enumerate(colours):
        ex, ey, ez = card.world(d.CARD_W - 41 + 2 + 4 * i, 0, -d.CARD_T - 5.5)
        s = (hx - 1.95 + 1.3 * (i % 4), y0, hz + (-0.65 if i > 3 else 0.65))
        out.append(("Height switch wires", f"Switch wire {i + 1}",
                    route([s, (s[0], ey, hz + 4.5 - 1.4 * i), (ex, ey, hz + 4.5 - 1.4 * i), (ex, ey, ez + 5)], 1.2, 3), c))
    return out
