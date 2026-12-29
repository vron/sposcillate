"""Packs the model, three.js and viewer_template.html into one HTML file.

Edges and faces come from the exact CAD shapes, not from the triangles, so the viewer measures true lengths and
diameters.
"""
import base64
import io
import json
import tarfile
import urllib.request
from hashlib import sha512
from pathlib import Path

import numpy as np
from build123d import GeomType
from nanocct.BRep import BRep_Tool
from nanocct.BRepMesh import BRepMesh_IncrementalMesh
from nanocct.TopAbs import TopAbs_REVERSED
from nanocct.TopLoc import TopLoc_Location

HERE = Path(__file__).parent
THREE = "0.180.0"
THREE_SHA512 = "o+qycAMZrh+TsE01GqWUxUIKR1AL0S8pq7zDkYOQw8GqfX8b8VoCKYUoHbhiX5j+7hr8XsuHDVU6+gkQJQKg9w=="


def three_js():
    """three.js from the npm registry, pinned and checked, kept in .cache."""
    f = HERE / ".cache" / f"three-{THREE}.cjs"
    if not f.exists():
        with urllib.request.urlopen(f"https://registry.npmjs.org/three/-/three-{THREE}.tgz") as r:
            data = r.read()
        if base64.b64encode(sha512(data).digest()).decode() != THREE_SHA512:
            raise SystemExit("three.js: the download does not match the expected checksum")
        with tarfile.open(fileobj=io.BytesIO(data)) as t:
            f.parent.mkdir(exist_ok=True)
            f.write_bytes(t.extractfile("package/build/three.cjs").read())
    return f.read_text()


def b64(a, kind):
    return base64.b64encode(np.asarray(a, kind).tobytes()).decode()


def r(v, n=4):
    return [round(float(c), n) for c in v]


def faces(shape):
    """Triangles face by face, and what each face is: a plane, a cylinder with its diameter, or something else."""
    BRepMesh_IncrementalMesh(shape.wrapped, 0.08, False, 0.25, True)
    V, F, info, n = [], [], [], 0
    for f in shape.faces():
        loc = TopLoc_Location()
        tri = BRep_Tool.Triangulation_s(f.wrapped, loc)
        if tri is None:
            continue
        T = loc.Transformation()
        for i in range(1, tri.NbNodes() + 1):
            p = tri.Node(i).Transformed(T)
            V.append((p.X(), p.Y(), p.Z()))
        flip = f.wrapped.Orientation() == TopAbs_REVERSED
        for i in range(1, tri.NbTriangles() + 1):
            a, b, c = tri.Triangle(i).Get()
            F.append((n + a - 1, n + (c if flip else b) - 1, n + (b if flip else c) - 1))
        n += tri.NbNodes()
        d = {"n": tri.NbTriangles()}
        if f.geom_type == GeomType.PLANE:
            d["k"] = "p"
        elif f.geom_type == GeomType.CYLINDER:
            ax = f.axis_of_rotation
            d.update(k="c", d=round(2 * f.radius, 4), c=r(ax.position), a=r(ax.direction, 6))
        info.append(d)
    return V, F, info


def edges(shape):
    """The visible edges; a seam or a smooth transition is not one."""
    owners = {}
    for f in shape.faces():
        for e in f.edges():
            owners.setdefault(e, []).append(f)
    out = []
    for e, fs in owners.items():
        mid = e.position_at(0.5)
        if len(fs) == 1 or fs[0].is_same(fs[1]):
            continue
        try:
            if fs[0].normal_at(mid).dot(fs[1].normal_at(mid)) > 0.999:
                continue
        except Exception:                                   # a degenerate point: keep the edge
            pass
        if e.geom_type == GeomType.LINE:
            pts, d = [e @ 0, e @ 1], {"k": "l"}
        else:
            circle = e.geom_type == GeomType.CIRCLE
            steps = max(6, min(64, int(e.length / (e.radius if circle else 1.0) * 57.3 / 9))) if circle else 24
            pts = [e @ (i / steps) for i in range(steps + 1)]
            d = {"k": "c", "d": round(2 * e.radius, 4), "c": r(e.arc_center), "a": r(e.normal(), 6)} if circle else {"k": "s"}
            d["len"] = round(e.length, 4)
        d["p"] = [round(c, 3) for p in pts for c in p]
        out.append(d)
    return out


def write(items, path):
    data = []
    for i in items:
        V, F, info = faces(i.shape)
        b = i.shape.bounding_box().size
        data.append({"g": i.group, "n": i.name, "c": i.colour, "s": i.source, "t": i.note, "printed": bool(i.stl),
                     "size": r(b, 1), "v": b64(V, "<f4"), "f": b64(F, "<u4"), "faces": info, "edges": edges(i.shape)})
    html = (HERE / "viewer_template.html").read_text()
    model = json.dumps(data, ensure_ascii=False, separators=(",", ":")).replace("</", "<\\/")
    lib = three_js().replace("</script", "<\\/script")
    path.write_text(html.replace("/*THREE*/", lib).replace("/*MODEL*/", model))
