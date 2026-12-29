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
    # mains: cable up through the gland, then three wires to the supply (230 V)
    gx, gy = parts.GLANDS["mains"]
    top = d.BOX_Z[0] + 10
    out.append(("Mains", "Mains cable 230 V", route([(gx, gy, -235), (gx, gy, top)], 7.5, 5), GREY))
    for i, (t, c) in enumerate([("L", BROWN), ("N", BLUE), ("earth", EARTH)]):
        x, y, z = parts.psu_terminal(t)
        s = (gx + (1.7, -1.7, 0)[i], gy + (1, 1, -2.3)[i], top)
        run = -d.WALL - d.PSU_H - 3 - 4.2 * i               # in front of the supply, each wire in its own lane
        out.append(("Mains", f"Mains {t}", route([s, (s[0], s[1], top + 8), (x, run, top + 14 + 2.8 * i), (x, run, z), (x, y, z)], 2.6, 2.5), c))
    # 48 V from the supply to the card
    for i, (t, c) in enumerate([("-V 2", BLACK), ("+V 1", RED)]):
        x, y, z = parts.psu_terminal(t)
        ex, ey, ez = card.world(0, 64 + 3 + 6 * i, -d.CARD_T - 6)
        out.append(("48 V", f"48 V {'minus' if t[0] == '-' else 'plus'}",
                    route([(x, y, z), (x, y - 14 - 4 * i, z), (x + 4, ey, ez), (ex + 6, ey, ez)], 2.6, 4), c))
    # motor to the card
    mx, my = -d.GB_AXIS_TO_MOTOR - d.M_LEN + 8, d.FLANGE_Y - d.GB_MOTOR_AXIS
    for i, c in enumerate([BLACK, GREEN, RED, BLUE]):
        ex, ey, ez = card.world(0, 30 + 2.75 + 5.5 * i, -d.CARD_T - 6)
        yy = my + 18 - 2.2 * i
        out.append(("Motor wires", f"Motor wire {i + 1}",
                    route([(mx, yy, -d.M_SQ / 2), (mx, yy, -32 - 1.0 * i), (-166 - 2.2 * i, yy, -36),
                           (-166 - 2.2 * i, ey, ez), (ex + 6, ey, ez)], 1.9, 1.8), c))
    # the eight existing wires from the height switches
    sx, sy = parts.GLANDS["switches"]
    up = d.BOX_Z[0] + 6.5
    out.append(("Height switch wires", "Cable from the height switches", route([(sx, sy, -200), (sx, sy, up)], 5.6, 5), GREY))
    colours = [BLACK, BROWN, RED, "#e08a2c", "#e2c931", GREEN, BLUE, "#8a52b5"]
    # the wires that have others behind them turn off first, so that none has to pass through another
    slots = sorted(((1.3 * (k % 4) - 1.95, 1.3 * (k // 4) - 0.65) for k in range(8)), key=sum)
    for i, c in enumerate(colours):
        ex, ey, ez = card.world(d.CARD_W - 41 + 2 + 4 * i, 0, -d.CARD_T - 5.5)
        x, y, lane = sx + slots[i][0], sy + slots[i][1], up + 2 + 1.3 * i
        out.append(("Height switch wires", f"Switch wire {i + 1}",
                    route([(x, y, up), (x, y, lane), (ex, ey, lane), (ex, ey, ez + 5)], 1.2, 0.9), c))
    return out
