"""The Northbridge Tunnel: the two carriageways of the freeway under the city, and the walled cuttings that lead in.

levels.py and ground.py leave the cuttings out of the terrain (`Mouth`). This step writes their road surface and walls,
and the two bores, to streets/tunnel.gz for src/street_tunnel.hpp. Usage: python streets/tunnel.py build/streets streets
"""

import pickle
import sys
from pathlib import Path

import numpy as np
import shapely
from scipy import ndimage as nd
from scipy import sparse
from scipy.sparse.linalg import spsolve
from scipy.spatial import cKDTree
from shapely.geometry import LineString, MultiPolygon, Polygon

sys.path.insert(0, str(Path(__file__).parent))
from osm import X0, Z0  # noqa: E402

SHOULDER = 1.0  # from the edge of a carriageway to the wall beside it
KERB = .12      # how high the paving between the carriageways stands


def bored(e):
    return e["tunnel"] and e["cls"].startswith("motorway")


def walk(edges, node, far, most):
    """The freeway and its slip roads from a node on, against or with the traffic, for `most` metres."""
    out, todo = [], [(node, 0.)]
    while todo:
        n, gone = todo.pop()
        for k, e in enumerate(edges):
            if e["tunnel"] or not e["cls"].startswith("motorway") or k in out or e["ids"][far] != n:
                continue
            out.append(k)
            size = gone + LineString(e["p"]).length
            if size < most:
                todo.append((e["ids"][-1 - far], size))
    return out


class Mouth:
    """One end of the tunnel: the plane of its portal, and the cutting in front of it."""

    def __init__(self, edges, ends, deep):
        # ends: (edge, 0 or -1) for every carriageway that begins or ends here.
        self.ends, self.deep = ends, deep
        at = np.array([edges[k]["p"][i] for k, i in ends])
        self.at = at.mean(0)
        a, b = max(((p, q) for p in at for q in at), key=lambda r: np.hypot(*(r[0] - r[1])))
        self.along = (b - a) / np.hypot(*(b - a))
        inward = np.mean([(edges[k]["p"][-1] - edges[k]["p"][0]) * (1 if i == 0 else -1) for k, i in ends], 0)
        self.out = np.array([self.along[1], -self.along[0]])
        if self.out @ inward > 0:
            self.out, self.along = -self.out, -self.along
        self.edges = sorted({k for e, i in ends for k in walk(edges, edges[e]["ids"][i], -1 if i == 0 else 0, deep + 45)})
        # The whole width between the outer walls, across the gaps between the carriageways.
        shapes = []
        for k in self.edges:
            p = edges[k]["p"]
            for i in (0, -1):  # and a little way in, to meet the face squarely
                if min(np.hypot(*(p[i] - q)) for q in at) < .1:
                    d = p[i] - p[1 if i == 0 else -2]
                    p = np.insert(p, 0 if i == 0 else len(p), p[i] + d / np.hypot(*d) * 14, axis=0)
            shapes.append(LineString(p).buffer(edges[k]["w"] / 2 + SHOULDER, cap_style="flat"))
        whole = shapely.union_all(shapes).buffer(9, quad_segs=4).buffer(-9, quad_segs=4)
        self.floor = self.part(max(shapely.get_parts(whole), key=lambda g: g.area), 0, deep)

    def part(self, shape, a, b):
        """What of a shape lies between a and b metres in front of the portal."""
        c, u, n = self.at, self.along * 200, self.out
        g = shape.intersection(Polygon([c - u + n * a, c + u + n * a, c + u + n * b, c - u + n * b]))
        g = max(shapely.get_parts(g), key=lambda q: q.area)
        return shapely.set_precision(Polygon(g.exterior).simplify(.02), .01)

    def before(self, p):
        """How far in front of the portal points are."""
        return (np.asarray(p) - self.at) @ self.out

    def aside(self, p):
        return (np.asarray(p) - self.at) @ self.along


def mouths(edges):
    """The two ends of the tunnel, west and then east."""
    inside = [k for k, e in enumerate(edges) if bored(e)]
    tips = []
    for k in inside:
        for i in (0, -1):
            n = edges[k]["ids"][i]
            if any(not e["tunnel"] and n in (e["ids"][0], e["ids"][-1]) for e in edges if e["cls"].startswith("motorway")):
                tips.append((k, i))
    x = [edges[k]["p"][i][0] for k, i in tips]
    middle = (min(x) + max(x)) / 2
    return [Mouth(edges, [t for t, v in zip(tips, x) if (v < middle) == west], 58. if west else 72.) for west in (True, False)]


class Heights:
    """The level of the streets in a cutting, and of the terrain where the cutting ends."""

    def __init__(self, mouth, edges, lines, grid):
        self.mouth, self.grid = mouth, grid
        self.ways = [(LineString(lines[k]["q"]), run(lines[k]["q"]), np.asarray(lines[k]["y"]), edges[k]["w"] / 2) for k in mouth.edges]

    def __call__(self, p):
        p = np.atleast_2d(p)
        total, share = np.zeros(len(p)), np.zeros(len(p))
        for line, s, y, half in self.ways:
            far = np.maximum(shapely.distance(line, shapely.points(p)) - half, 0)
            w = 1 / (far + .03) ** 2
            total += w * np.interp(shapely.line_locate_point(line, shapely.points(p)), s, y)
            share += w
        k = np.clip((self.mouth.before(p) - self.mouth.deep + 7.5) / 7, 0, 1)
        k = k * k * (3 - 2 * k)
        return total / share * (1 - k) + self.grid(*p.T) * k


def run(p):
    return np.r_[0, np.cumsum(np.hypot(*np.diff(np.asarray(p), axis=0).T))]


def alignment(edges, lines, reach=24.):
    """Draw the freeway through the tunnel and its cuttings as one smooth line, from the street at one end to the street
    at the other. levels.py hangs a tunnel a set depth below the ground, so its road rose and fell with the hills above.
    Under the city it may go deeper than that, but not higher. reach: how many metres it takes to change its slope."""
    ends = mouths(edges)
    group = sorted({k for k, e in enumerate(edges) if bored(e)} | {k for m in ends for k in m.edges})
    index, at, was, deep, held, own = {}, [], [], [], [], {}
    for k in group:
        q, y, ids = np.asarray(lines[k]["q"], float), lines[k]["y"], []
        for i, (p, h) in enumerate(zip(q, y)):
            key = edges[k]["ids"][0] if i == 0 else edges[k]["ids"][-1] if i == len(q) - 1 else (k, i)
            if key not in index:
                index[key] = len(at)
                at.append(p)
                was.append(h)
                deep.append(True)
                held.append(False)
            j = index[key]
            deep[j] &= bored(edges[k])
            m = min(ends, key=lambda m: np.hypot(*(p - m.at)))
            held[j] |= not bored(edges[k]) and m.before(p) > m.deep - 8
            ids.append(j)
        own[k] = ids
    at, was, deep, held = np.array(at), np.array(was), np.array(deep), np.array(held)
    rows, cols, vals, n = [], [], [], 0

    def row(where, what, weight):
        nonlocal n
        rows.extend([n] * len(where))
        cols.extend(where)
        vals.extend(np.asarray(what) * weight)
        n += 1

    def bend(a, i, b, g, h):
        row((a, i, b), np.array([1 / g, -1 / g - 1 / h, 1 / h]) * 2 / (g + h), reach ** 2 * np.sqrt((g + h) / 2))

    arms = {}
    for k, ids in own.items():
        q = np.asarray(lines[k]["q"], float)
        s = run(q)
        for i in range(1, len(ids) - 1):
            bend(*ids[i - 1:i + 2], s[i] - s[i - 1], s[i + 1] - s[i])
        for q, ids in ((q, ids), (q[::-1], ids[::-1])):
            d = q[min(5, len(q) - 1)] - q[0]
            arms.setdefault(ids[0], []).append((ids[1], np.hypot(*(q[1] - q[0])), d / np.hypot(*d)))
    for i, others in arms.items():
        for m, (a, g, u) in enumerate(others):
            for b, h, v in others[m + 1:]:
                if u @ v < -.8:
                    bend(a, i, b, g, h)
    # Carriageways that touch lie level with each other.
    for k in group:
        for j in group:
            line = LineString(at[own[j]])
            wide = (edges[k]["w"] + edges[j]["w"]) / 2
            if j == k or line.distance(LineString(at[own[k]])) > wide:
                continue
            s = run(at[own[j]])
            for i in own[k][1:-1]:
                p = shapely.Point(at[i])
                u = line.project(p)
                if line.distance(p) > wide + .1 or not .01 < u < s[-1] - .01:
                    continue
                q = min(max(1, int(np.searchsorted(s, u))), len(s) - 1)
                t = (u - s[q - 1]) / (s[q] - s[q - 1])
                row((i, own[j][q - 1], own[j][q]), (1, t - 1, -t), 8.)
    A = sparse.csr_matrix((vals, (rows, cols)), (n, len(at)))
    smooth = A.T @ A
    most, least = was + np.where(deep, .02, .7), was - np.where(deep, 99, .7)
    y, over, under = was.copy(), np.zeros(len(at), bool), np.zeros(len(at), bool)
    for _ in range(40):
        weight = np.where(held, 1e6, .4) + 40. * (over | under)
        goal = np.where(over & ~held, most, np.where(under & ~held, least, was))
        y = spsolve((smooth + sparse.diags(weight)).tocsc(), weight * goal)
        high, low = y > most - np.where(over, .01, 0), y < least + np.where(under, .01, 0)
        if (high == over).all() and (low == under).all():
            break
        over, under = high, low
    for k, ids in own.items():
        lines[k]["y"] = y[ids]
    moved = y - was
    print("tunnel road moved by", moved.min().round(2), "to", moved.max().round(2), "m")


def bore(edges, lines, entry, leave, lane=1.8):
    """One carriageway from portal to portal: rows of the foot of the left and the right wall with their heights, and
    the metres driven since the portal."""
    begin = max((edges[k]["fwd"], k) for k, i in entry.ends if i == 0)[1]
    chain = [begin]
    while (last := edges[chain[-1]]["ids"][-1]) and (on := [(e["fwd"], k) for k, e in enumerate(edges) if bored(e) and e["ids"][0] == last]):
        chain.append(max(on)[1])
    before = next(k for k, e in enumerate(edges) if not e["tunnel"] and e["ids"][-1] == edges[begin]["ids"][0] and e["cls"].startswith("motorway"))
    after = next(k for k, e in enumerate(edges) if not e["tunnel"] and e["ids"][0] == edges[chain[-1]]["ids"][-1] and e["cls"].startswith("motorway"))
    # A smooth line to measure from, through the middle of the lanes that run all the way.
    path = np.vstack([lines[k]["q"] for k in (before, *chain, after)])
    level = np.concatenate([lines[k]["y"] for k in (before, *chain, after)])
    keep = np.r_[True, np.hypot(*np.diff(path, axis=0).T) > .3]
    path, level = path[keep], level[keep]
    s = run(path)
    u = np.arange(0, s[-1], 1.)
    line = np.c_[np.interp(u, s, path[:, 0]), np.interp(u, s, path[:, 1])]
    line = nd.gaussian_filter1d(line, 9, axis=0, mode="nearest")
    high = nd.gaussian_filter1d(np.interp(u, s, level), 2, mode="nearest")
    way = np.gradient(line, axis=0)
    way /= np.hypot(*way.T)[:, None]
    left = np.c_[way[:, 1], -way[:, 0]]
    tree = cKDTree(line)
    # Room for every lane, for the one that ends to merge over seventy metres, and for the shoulders.
    room = np.full((2, len(u)), -1e3)
    group = [k for k, e in enumerate(edges) if bored(e) and (k in chain or {e["ids"][0], e["ids"][-1]} & {n for c in chain for n in (edges[c]["ids"][0], edges[c]["ids"][-1])})]
    for k in group:
        p = np.asarray(lines[k]["q"])
        r = run(p)
        v = np.arange(0, r[-1] + .5, 1.)
        p = np.c_[np.interp(v, r, p[:, 0]), np.interp(v, r, p[:, 1])]
        far, i = tree.query(p)
        off = ((p - line[i]) * left[i]).sum(1)
        half = edges[k]["fwd"] * lane + SHOULDER
        np.maximum.at(room[0], i, off + half)
        np.maximum.at(room[1], i, half - off)
        if (on := [q for q in chain if edges[q]["ids"][0] == edges[k]["ids"][-1]]) and edges[on[0]]["fwd"] < edges[k]["fwd"]:
            room[0, i[-1]:i[-1] + 70] = np.maximum(room[0, i[-1]:i[-1] + 70], room[0, i[-1] - 2])
    for r in room:
        r[:] = np.where(r < 0, np.interp(u, u[r > 0], r[r > 0]), r)
        for step in (slice(None), slice(None, None, -1)):  # it narrows by a metre in fourteen
            q = r[step]
            for i in range(1, len(q)):
                q[i] = max(q[i], q[i - 1] - .07)
        r[:] = nd.gaussian_filter1d(nd.maximum_filter1d(r, 9), 4, mode="nearest")
    walls = line + left * room[0][:, None], line - left * room[1][:, None]

    def cut(p, mouth):
        """Where a wall passes the plane of a portal, as a distance along the line."""
        d = mouth.before(p)
        i = np.flatnonzero((d[:-1] > 0) != (d[1:] > 0))
        i = i[np.abs(mouth.aside(p[i])).argmin()]
        return i + d[i] / (d[i] - d[i + 1])

    ends = [(cut(walls[0], m), cut(walls[1], m)) for m in (entry, leave)]
    start, stop = max(ends[0]), min(ends[1])
    inner = np.arange(start + 2.5, stop - 2, 5.)
    at = [ends[0], *((v, v) for v in np.r_[inner[:8], inner[8:-8], inner[-8:]]), ends[1]]
    rows = []
    for a, b in at:
        p, q = [np.interp(a, u, walls[0][:, k]) for k in (0, 1)], [np.interp(b, u, walls[1][:, k]) for k in (0, 1)]
        rows.append((*p, np.interp(a, u, high), *q, np.interp(b, u, high), (a + b) / 2 - sum(ends[0]) / 2))
    return np.array(rows)


def triangles(shape, most):
    import triangle
    V, T, n = [], [], 0
    for q in shapely.get_parts(shape):
        if q.geom_type != "Polygon" or q.area < .3:
            continue
        q = shapely.orient_polygons(q.segmentize(4.))
        points, segs, holes = [], [], []
        for r in (q.exterior, *q.interiors):
            r = np.asarray(r.coords)[:-1]
            segs += [[len(points) + i, len(points) + (i + 1) % len(r)] for i in range(len(r))]
            points += r.tolist()
        holes = [list(Polygon(r).representative_point().coords[0]) for r in q.interiors]
        o = np.array(points[0])
        data = dict(vertices=np.array(points) - o, segments=np.array(segs))
        if holes:
            data["holes"] = np.array(holes) - o
        r = triangle.triangulate(data, f"pq20a{most}")
        V.append(r["vertices"] + o)
        T.append(r["triangles"] + n)
        n += len(r["vertices"])
    return np.vstack(V), np.vstack(T)


if __name__ == "__main__":
    from pack import write
    from pack_ground import heights
    build, out = Path(sys.argv[1]), Path(sys.argv[2])
    net, lines = (pickle.loads((build / f"{n}.pkl").read_bytes()) for n in ("network", "levels"))
    edges = net["edges"]
    cells = heights(build) / 128.

    def grid(x, z):
        """The terrain as the app reads it."""
        return nd.map_coordinates(cells, [(np.asarray(z) - Z0) / 4, (np.asarray(x) - X0) / 4], order=1)

    ends = mouths(edges)
    bores = [bore(edges, lines, *ends), bore(edges, lines, *ends[::-1])]
    mouth, opening, floor, wall, wallat, kerb, kerbat, median = [], [], [], [], [], [], [], []
    for n, m in enumerate(ends):
        level = Heights(m, edges, lines, grid)
        roads = shapely.union_all([LineString(edges[k]["p"]).buffer(edges[k]["w"] / 2 + SHOULDER, cap_style="square") for k in m.edges]).intersection(m.floor)
        paved = m.floor.difference(roads).buffer(-.45).buffer(.45, quad_segs=3).intersection(m.floor)
        paved = MultiPolygon([q for q in shapely.get_parts(paved) if q.geom_type == "Polygon" and q.area > 4])
        paved = shapely.set_precision(paved, .01)
        rim = np.asarray(m.floor.exterior.coords)
        side = m.aside(rim)
        near = m.before(rim) < .1
        mouth.append((*m.at, *m.out, *m.along, m.deep, side[near].min(), side[near].max()))
        for b, rows in enumerate(bores):
            entry = b == n
            p, q = rows[0 if entry else -1][:3], rows[0 if entry else -1][3:6]
            a = sorted([(m.aside(p[:2]), p[2]), (m.aside(q[:2]), q[2])])
            opening.append((n, b, entry, a[0][0], a[1][0], a[0][1], a[1][1]))
        for kind, shape in ((0, shapely.set_precision(m.floor.difference(paved), .01)), (1, paved)):
            v, t = triangles(shape, 9)
            y = level(v)
            floor.append(np.c_[v[t].reshape(-1, 2), y[t].reshape(-1), np.full(t.size, kind)])

        def lines_of(ring):
            """The parts of a boundary that are neither at the portal nor at the end of the cutting."""
            p = np.asarray(shapely.LineString(ring.coords).segmentize(3.).coords)
            d = m.before(p)
            free = ~(((d[:-1] < .1) & (d[1:] < .1)) | ((d[:-1] > m.deep - .1) & (d[1:] > m.deep - .1)))
            cuts = np.flatnonzero(np.diff(np.r_[False, free, False].astype(int)))
            parts = [p[a:b + 1] for a, b in zip(cuts[::2], cuts[1::2])]
            if len(parts) > 1 and np.allclose(parts[0][0], parts[-1][-1]):
                parts[0] = np.vstack([parts.pop(), parts[0][1:]])
            return parts

        for p in lines_of(m.floor.exterior):
            p = p if m.before(p[0]) < m.before(p[-1]) else p[::-1]  # from the portal outwards
            wall.append((n, m.aside(p[0]) > 0, sum(map(len, wallat)), len(p)))
            wallat.append(np.c_[p, level(p)])
        for q in shapely.get_parts(paved):
            q = shapely.orient_polygons(q)
            for ring in (q.exterior, *q.interiors):
                for p in lines_of(ring):
                    kerb.append((n, sum(map(len, kerbat)), len(p)))
                    kerbat.append(np.c_[p, level(p)])
        # The barrier between the two directions follows the middle of the widest strip.
        strip = max(shapely.get_parts(paved), key=lambda q: q.area)
        mid = []
        for d in np.arange(0, m.deep + 2, 4.):
            d = min(max(d, .05), m.deep - .05)
            c = strip.intersection(LineString([m.at + m.out * d - m.along * 60, m.at + m.out * d + m.along * 60]))
            if not c.is_empty:
                mid.append(max(shapely.get_parts(c), key=lambda g: g.length).centroid.coords[0])
        mid = np.array(mid)
        median += [(n, *p, h) for p, h in zip(mid, level(mid))]
    table = [(sum(len(b) for b in bores[:i]), len(r)) for i, r in enumerate(bores)]
    size = write(out / "tunnel.gz", dict(
        mouth=np.array(mouth, "f4"), opening=np.array(opening, "f4"), bore=np.array(table, "i4"), row=np.vstack(bores).astype("f4"),
        floor=np.vstack(floor).astype("f4"), wall=np.array(wall, "i4"), wallat=np.vstack(wallat).astype("f4"),
        kerb=np.array(kerb, "i4"), kerbat=np.vstack(kerbat).astype("f4"), median=np.array(median, "f4")))
    for b in bores:
        wide = np.hypot(*(b[:, :2] - b[:, 3:5]).T)
        print("bore", round(b[-1, 6]), "m,", len(b), "rows,", wide.min().round(1), "to", wide.max().round(1), "m wide, steepest", np.abs(np.diff(b[1:-1, 2]) / np.diff(b[1:-1, 6])).max().round(3))
    print("openings", np.round(opening, 2).tolist())
    print("cuttings", len(np.vstack(floor)) // 3, "triangles,", len(wall), "walls,", len(kerb), "kerbs", size)
