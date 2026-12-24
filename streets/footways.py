"""Write streets/footways.gz: where people walk, how much room they have, and where they cross.

OpenStreetMap has most footpaths in the area mapped one by one, with their crossings, so they form the
network directly. Paths are cut at building walls, and those ends become doorways.
Usage: python streets/footways.py build/streets streets
"""

import pickle
import sys
from collections import Counter, defaultdict
from pathlib import Path

import cv2
import numpy as np
import shapely

sys.path.insert(0, str(Path(__file__).parent))
from osm import WALK, X0, X1, Z0, Z1  # noqa: E402
from pack import write  # noqa: E402

RES = 2  # raster cells per metre
# People a minute past a point at a busy hour: place, reach in metres, by day, by night.
DRAWS = [
    ("Murray Street Mall", 390, -775, 150, 46, 10), ("Hay Street Mall", 345, -655, 140, 40, 8), ("Forrest Place", 400, -850, 80, 40, 9),
    ("Perth Station", 520, -930, 110, 30, 16), ("Perth Underground", 215, -905, 90, 28, 10), ("Yagan Square", 330, -1050, 90, 20, 14),
    ("Northbridge", 380, -1300, 220, 9, 34), ("Elizabeth Quay", 40, -230, 190, 18, 13), ("Elizabeth Quay Station", 90, -430, 100, 24, 9),
    ("St Georges Terrace", 120, -590, 330, 17, 3), ("St Georges Terrace west", -330, -750, 260, 12, 2), ("Cathedral Square", 520, -540, 120, 12, 6),
    ("Cultural Centre", 480, -1180, 150, 11, 6), ("Mends Street", -210, 1250, 150, 9, 6), ("South Perth foreshore", 100, 1230, 420, 4, 2),
    ("Kings Park", -1080, -420, 260, 9, 2), ("Fraser Avenue", -1050, -620, 200, 7, 2), ("King Street", -30, -760, 110, 13, 6),
    ("Bell Tower", 330, -90, 120, 9, 3), ("Royal Perth Hospital", 1010, -760, 150, 9, 3), ("West Perth", -1150, -1080, 280, 6, 2),
    ("Adelaide Terrace", 1000, -330, 380, 5, 2), ("Perth Zoo", 60, 1650, 200, 5, 1), ("Angelo Street", 130, 2090, 200, 5, 1),
]
OPEN = {"London Court"}  # passages through buildings that the model leaves open
BASE = {"pedestrian": 3.0, "footway": 0.5, "path": 0.25, "steps": 0.5, "cycleway": 0.8, "track": 0.1}


def raster(shape, value, image):
    for g in getattr(shape, "geoms", [shape]):
        if g.geom_type != "Polygon" or g.is_empty:
            continue
        rings = [np.round((np.asarray(r.coords)[:, :2] - [X0, Z0]) * RES).astype(int) for r in (g.exterior, *g.interiors)]
        cv2.fillPoly(image, rings, value)


def main(build, out):
    osm, ground, buildings, net = (pickle.loads((build / f"{n}.pkl").read_bytes()) for n in ("osm", "ground", "buildings", "network"))
    h, w = (Z1 - Z0) * RES, (X1 - X0) * RES
    road, solid, wet = (np.zeros((h, w), "u1") for _ in range(3))
    raster(ground["road"], 1, road)
    for b in buildings:
        if b.get("low", 0) < 2.4 and b.get("kind") != "canopy":
            raster(b["g"], 1, solid)
    raster(ground["river"], 1, wet)

    def at(image, p):
        i = np.floor((np.asarray(p) - [X0, Z0]) * RES).astype(int)
        ok = (i[..., 0] >= 0) & (i[..., 1] >= 0) & (i[..., 0] < w) & (i[..., 1] < h)
        i = i.clip(0, [w - 1, h - 1])
        return np.where(ok, image[i[..., 1], i[..., 0]], 1)

    # Keep outdoor ways inside the region. Bridges carry their own level.
    ways, use = [], Counter()
    for wid, nodes, t in sorted(osm["ways"], key=lambda w: w[2].get("tunnel") == "building_passage"):
        # A passage through a building ends at its doors, except for the two of London Court, which are open to walk through.
        passage = t.get("tunnel") == "building_passage"
        if t["highway"] not in WALK or t["highway"] == "corridor" or t.get("indoor") == "yes" or t.get("tunnel") == "yes" or passage and t.get("name") not in OPEN:
            continue
        shut = t.get("access") in ("private", "no") and t["highway"] != "pedestrian" and t.get("foot") not in ("yes", "designated")
        if shut or t.get("foot") == "no" or t.get("layer", "0").startswith("-") or t.get("area") == "yes" and t["highway"] == "footway":
            continue
        nodes = [n for n in nodes if X0 + 6 < n[1] < X1 - 6 and Z0 + 6 < n[2] < Z1 - 6]
        if len(nodes) < 2:
            continue
        ways.append((nodes, t))
        for n in nodes:
            use[n[0]] += 1
        use[nodes[0][0]] += 1
        use[nodes[-1][0]] += 1
    # Cut into pieces between shared nodes, then at walls.
    place, edges = {}, []

    def node(key, p):
        return place.setdefault(key, (len(place), p))[0]

    spare = 0
    for nodes, t in ways:
        run = [nodes[0]]
        for n in nodes[1:]:
            run.append(n)
            if use[n[0]] > 1 or n is nodes[-1]:
                line = shapely.LineString([(x, z) for _, x, z in run]).segmentize(1.0)
                p = np.asarray(line.coords)
                inside = at(solid, p) > 0
                raised = t.get("bridge") not in (None, "no")
                if inside.mean() > 0 and not raised:
                    # Split where the path meets a wall.
                    clear = ~inside
                    i = 0
                    while i < len(p):
                        if not clear[i]:
                            i += 1
                            continue
                        j = i
                        while j + 1 < len(p) and clear[j + 1]:
                            j += 1
                        if j - i >= 4:
                            a = node(run[0][0], p[0]) if i == 0 else node(("door", spare := spare + 1), p[i])
                            b = node(run[-1][0], p[-1]) if j == len(p) - 1 else node(("door", spare := spare + 1), p[j])
                            edges.append((a, b, p[i:j + 1], t, raised))
                        i = j + 1
                elif len(p) > 1 and line.length > .4:
                    edges.append((node(run[0][0], p[0]), node(run[-1][0], p[-1]), p, t, raised))
                run = [n]
    # Drop scraps that connect to nothing.
    group = list(range(len(place)))

    def find(i):
        while group[i] != i:
            group[i] = group[group[i]]
            i = group[i]
        return i

    for a, b, *_ in edges:
        group[find(a)] = find(b)
    size = defaultdict(float)
    for a, _, p, *_ in edges:
        size[find(a)] += np.hypot(*np.diff(p, axis=0).T).sum()
    edges = [e for e in edges if size[find(e[0])] > 60]
    # Rows of the crossing table, by position.
    rows = []
    for c in net["crossings"]:
        for k, s in c["on"][:2]:
            rows.append((c["x"], c["z"]))
    rows = np.array(rows)
    steps = np.arange(.25, 5.01, .25)
    pts, table, room, busy, gates = [], [], [], [], []
    for a, b, p, t, raised in edges:
        simple = np.asarray(shapely.LineString(p).simplify(.12).coords)
        length = np.hypot(*np.diff(p, axis=0).T).sum()
        s = np.r_[0, np.cumsum(np.hypot(*np.diff(p, axis=0).T))]
        d = np.gradient(p, axis=0)
        d /= np.hypot(*d.T)[:, None] + 1e-9
        left = np.c_[d[:, 1], -d[:, 0]]
        onroad = at(road, p) > 0
        # Free width on each side, away from junctions and crossings.
        sides = []
        for sign in (1, -1):
            q = p[:, None] + left[:, None] * (sign * steps)[None, :, None]
            shut = (at(solid, q) > 0) | (at(road, q) > 0) | (at(wet, q) > 0)
            free = np.where(shut.any(1), steps[shut.argmax(1)] - .25, steps[-1])
            free = free[~onroad]
            sides.append(float(np.percentile(free, 25)) if len(free) else .8)
        kind = t["highway"]
        most = 4.5 if kind == "pedestrian" else 1.1 if raised or kind == "steps" else 2.2
        sides = [min(most, max(.15, v)) for v in sides]
        room.append(sides)
        # Stretches over a carriageway.
        first = len(gates)
        i = 0
        while i < len(p):
            if not onroad[i] or raised:
                i += 1
                continue
            j = i
            while j + 1 < len(p) and onroad[j + 1]:
                j += 1
            if s[j] - s[i] > 1.6:
                mid = p[(i + j) // 2]
                k = np.hypot(*(rows - mid).T)
                near = int(k.argmin())
                gates.append((max(0, s[i] - .4), min(length, s[j] + .4), near if k[near] < 7 else -1, 0))
            i = j + 1
        mid = p[len(p) // 2]
        day = BASE[kind] + sum(v * np.exp(-((mid[0] - x) ** 2 + (mid[1] - z) ** 2) / (2 * r * r)) for _, x, z, r, v, _ in DRAWS)
        night = BASE[kind] * .25 + sum(v * np.exp(-((mid[0] - x) ** 2 + (mid[1] - z) ** 2) / (2 * r * r)) for _, x, z, r, _, v in DRAWS)
        if kind == "pedestrian":
            day, night = day * 1.6, night * 1.6
        if kind in ("path", "track", "cycleway"):
            day, night = day * .35, night * .35
        busy.append((day, night))
        code = {"footway": 0, "pedestrian": 1, "steps": 2, "path": 3, "cycleway": 4, "track": 5}[kind] + 16 * raised
        table.append((a, b, len(pts), len(simple), code, first, len(gates) - first))
        pts += [tuple(q) for q in simple]
    where = np.zeros((len(place), 2), "f4")
    for i, p in place.values():
        where[i] = p
    size = write(out / "footways.gz", dict(node=where, edge=np.array(table, "i4"), room=np.array(room, "f4"), busy=np.array(busy, "f4"),
                                           gate=np.array(gates, "f4"), point=np.array(pts, "f4")))
    total = sum(np.hypot(*np.diff(e[2], axis=0).T).sum() for e in edges)
    print(len(edges), "paths", round(total / 1000, 1), "km", len(gates), "road crossings", sum(g[2] >= 0 for g in gates), "marked",
          sum(isinstance(k, tuple) for k in place), "doorways", size)


if __name__ == "__main__":
    main(Path(sys.argv[1]), Path(sys.argv[2]))
