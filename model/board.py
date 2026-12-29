"""Reads what the model needs from a KiCad board file, without KiCad: outline, holes and each part's body."""
import re
from math import cos, radians, sin


def tree(text):
    """The file's nested lists. Quoted words lose their quotes."""
    stack = [[]]
    for m in re.finditer(r'"((?:[^"\\]|\\.)*)"|([()])|([^\s()"]+)', text):
        if m[2] == "(":
            stack.append([])
        elif m[2] == ")":
            done = stack.pop()
            stack[-1].append(done)
        else:
            stack[-1].append(m[1] if m[1] is not None else m[3])
    return stack[0][0]


def each(node, *names):
    return [c for c in node if isinstance(c, list) and c and c[0] in names]


def one(node, name):
    return next(iter(each(node, name)), None)


def xy(node, name):
    n = one(node, name)
    return (float(n[1]), float(n[2])) if n else None


def drawn(node, layer):
    """End points of the lines, rectangles, polygons and circles on a layer."""
    pts = []
    for g in node:
        if isinstance(g, list) and one(g, "layer") and one(g, "layer")[1] == layer:
            if g[0].endswith("_circle"):
                (cx, cy), e = xy(g, "center"), xy(g, "end")
                r = ((cx - e[0]) ** 2 + (cy - e[1]) ** 2) ** .5
                pts += [(cx - r, cy - r), (cx + r, cy + r)]
            elif g[0].split("_")[-1] in ("line", "rect", "arc"):
                pts += [p for p in (xy(g, "start"), xy(g, "end")) if p]
            elif g[0].endswith("_poly"):
                pts += [(float(p[1]), float(p[2])) for p in each(one(g, "pts"), "xy")]
    return pts


def read(path):
    """Size of the board and its footprints, in mm from the lower left corner seen from the front."""
    b = tree(path.read_text())
    edge = drawn(b, "Edge.Cuts")
    x0, y1 = min(p[0] for p in edge), max(p[1] for p in edge)
    size = max(p[0] for p in edge) - x0, y1 - min(p[1] for p in edge)
    parts = []
    for f in each(b, "footprint"):
        at = [float(v) for v in one(f, "at")[1:4]]
        a = radians(at[2] if len(at) > 2 else 0)
        back = one(f, "layer")[1] == "B.Cu"

        def place(p):
            return at[0] + p[0] * cos(a) + p[1] * sin(a) - x0, y1 - (at[1] - p[0] * sin(a) + p[1] * cos(a))
        body = [place(p) for p in drawn(f, "B.Fab" if back else "F.Fab")]
        pads = []
        for p in each(f, "pad"):                            # number, x, y, hole's width and height
            drill, pa = one(p, "drill"), one(p, "at")
            w, h = (0, 0) if not drill else map(float, drill[2:4]) if drill[1] == "oval" else (float(drill[1]),) * 2
            if len(pa) > 3 and round(float(pa[3])) % 180 == 90:
                w, h = h, w
            pads.append((p[1], *place(xy(p, "at")), w, h))
        prop = {p[1]: p[2] for p in each(f, "property")}
        pads = []
        for p in each(f, "pad"):
            drill = one(p, "drill")
            w, h = (0, 0) if not drill else map(float, drill[2:4]) if drill[1] == "oval" else (float(drill[1]),) * 2
            pa = one(p, "at")
            if len(pa) > 3 and round(float(pa[3])) % 180 == 90:
                w, h = h, w
            pads.append((p[1], *place(xy(p, "at")), w, h))
        parts.append(dict(ref=prop["Reference"], value=prop.get("Value", ""), kind=f[1].split(":")[-1], at=place((0, 0)), pads=pads,
                          box=(min(p[0] for p in body), max(p[0] for p in body), min(p[1] for p in body), max(p[1] for p in body))
                          if body else None))
    return size, parts
