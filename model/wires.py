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
    # mains: from inside the machine through plate, wood and box, then three wires to the supply (230 V)
    hx, hz, _ = parts.CABLE_HOLES["mains"]
    y0 = d.BOX_IN_Y - 3
    out.append(("Mains", "Mains cable 230 V", route([(hx, 40, hz), (hx, y0, hz)], 7.5, 5), GREY))
    for i, (t, c) in enumerate([("L", BROWN), ("N", BLUE), ("earth", EARTH)]):
        x, y, z = parts.psu_terminal(t)
        s = (hx + (-1.7, 0, 1.7)[i], y0, hz + (1, -2.0, 1)[i])
        run = y - (4, 0, 1)[i]
        out.append(("Mains", f"Mains {t}", route([s, (s[0], run, s[2]), (x, run, s[2] - 6 * (i > 0)), (x, run, z)], 2.6, 2.5), c))
    # 48 V from the supply to the card
    for i, (t, c) in enumerate([("-V 2", BLACK), ("+V 1", RED)]):
        x, y, z = parts.psu_terminal(t)
        ex, ey, ez = card.world(0, 64 + 3 + 6 * i, -d.CARD_T - 6)
        lane, bend = d.BOX_Z[1] - 7 - 4.5 * i, ex - 12 + 4 * i
        out.append(("48 V", f"48 V {'minus' if t[0] == '-' else 'plus'}",
                    route([(x, y, z), (x, y, lane), (bend, y, lane), (bend, ey, lane - 8), (bend, ey, ez), (ex + 6, ey, ez)], 2.6, 3), c))
    # motor to the card: over the motor's end, down through hood and box, then along the top of the box
    mx, top = -d.GB_AXIS_TO_MOTOR - d.M_LEN + 8, d.M_SQ / 2 - d.GB_WORM_OFFSET
    hx, hy, _ = parts.MOTOR_HOLE
    for i, c in enumerate([BLACK, GREEN, RED, BLUE]):
        ex, ey, ez = card.world(0, 30 + 2.75 + 5.5 * i, -d.CARD_T - 6)
        x, y, lane, run = hx - 3.6 + 2.4 * i, hy, d.BOX_Z[1] - 12.5 + 2.4 * i, ex - 22.5 + 2.2 * i
        m = mx + 2.4 * (3 - i)
        out.append(("Motor wires", f"Motor wire {i + 1}",
                    route([(m, y, top), (m, y, top + 12 - 2.4 * i), (x, y, top + 12 - 2.4 * i), (x, y, d.BOX_Z[1] - 0.5), (x, -36, lane - 1),
                           (x + 6, -36, lane - 1), (run - 4, -36, lane), (run, -36, lane - 8), (run, ey, lane - 24), (run, ey, ez), (ex + 6, ey, ez)], 1.9, 1.8), c))
    # the eight existing wires from the height switches, from inside the machine
    hx, hz, _ = parts.CABLE_HOLES["switches"]
    out.append(("Height switch wires", "Cable from the height switches", route([(hx, 40, hz), (hx, y0, hz)], 5.6, 5), GREY))
    colours = [BLACK, BROWN, RED, "#e08a2c", "#e2c931", GREEN, BLUE, "#8a52b5"]
    for i, c in enumerate(colours):
        ex, ey, ez = card.world(d.CARD_W - 41 + 2 + 4 * i, 0, -d.CARD_T - 5.5)
        s = (hx - 1.95 + 1.3 * (i % 4), y0, hz + (0.65 if i > 3 else -0.65))
        out.append(("Height switch wires", f"Switch wire {i + 1}",
                    route([s, (ex, ey, ez - 14), (ex, ey, ez + 5)], 1.2, 3), c))
    return out
