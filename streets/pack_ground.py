"""Cut the ground surfaces into 256 m tiles, triangulate them and write streets/ground.gz.

Per tile and material: vertices (uint16 centimetres from the tile corner), triangles, and for laid
surfaces the direction of the nearest street. Kerb runs, a 1 m land-cover raster and two 4 m grids
(ground height and how far the paving stands above it) go in the same file.
"""

import json
import multiprocessing as mp
import pickle
import sys
from pathlib import Path

import cv2
import numpy as np
import shapely
from scipy import ndimage as nd
from shapely.geometry import LineString, MultiPolygon, box

sys.path.insert(0, str(Path(__file__).parent))
from ground import PARK, clean, parts  # noqa: E402
from levels import CELL, GX0, GZ0, RIM, foreshore, nearby  # noqa: E402
from osm import X0, X1, Z0, Z1  # noqa: E402
from pack import delta, write  # noqa: E402

TILE = 256
NX, NZ = -(-(X1 - X0) // TILE), -(-(Z1 - Z0) // TILE)
KINDS = ["land", "road", "steps", "mall", "paver", "red", "asphalt", "concrete", "gravel"]
LAID = {"steps", "mall", "paver", "concrete", "road"}
KERB, SOFT, WALL, BEACH, NONE, RAMP = 0, 1, 2, 3, 4, 5
# Paving stands this far above the terrain grid, and less beside the hand-made foreshore strip.
LIFT, LOW = .30, .19 + RIM


def heights(build):
    fine = np.load(build / "ground.npy")
    cols, rows = int((X1 - X0) / 4) + 1, int((Z1 - Z0) / 4) + 1
    x = (X0 + np.arange(cols) * 4 - GX0) / CELL - .5
    z = (Z0 + np.arange(rows) * 4 - GZ0) / CELL - .5
    grid = nd.map_coordinates(nd.gaussian_filter(fine, .5), np.meshgrid(z, x, indexing="ij"), order=1)
    return np.clip(np.rint(grid * 128), 0, 65535).astype("<u2")


def lifts(strip):
    cols, rows = int((X1 - X0) / 4) + 1, int((Z1 - Z0) / 4) + 1
    x, z = np.meshgrid(X0 + np.arange(cols) * 4., Z0 + np.arange(rows) * 4.)
    return np.rint((LIFT + (LOW - LIFT) * nearby(strip, x, z)) * 500).astype("u1")


def rings(q):
    return [np.asarray(q.exterior.coords)[:-1]] + [np.asarray(r.coords)[:-1] for r in q.interiors]


def mesh(shape, x0, z0, size, slope):
    """Quality triangles that keep every boundary point, so neighbouring surfaces meet."""
    import triangle
    V, T = [], []
    base = 0
    for q in parts(shape):
        q = q.segmentize(8.0)
        points, segs, holes = [], [], []
        for k, r in enumerate(rings(q)):
            r = np.round(r, 2)
            keep = np.any(r != np.roll(r, 1, axis=0), axis=1)
            r = r[keep]
            if len(r) < 3:
                continue
            n = len(points)
            points += r.tolist()
            segs += [[n + i, n + (i + 1) % len(r)] for i in range(len(r))]
            if k:
                p = shapely.Polygon(r).representative_point()
                holes.append([p.x, p.y])
        if len(points) < 3:
            continue
        p = np.array(points)
        _, first, back = np.unique(p, axis=0, return_index=True, return_inverse=True)
        s = back.ravel()[np.array(segs)]
        s = s[s[:, 0] != s[:, 1]]
        data = dict(vertices=p[first] - [x0, z0], segments=s)
        if holes:
            data["holes"] = np.array(holes) - [x0, z0]
        area = q.area
        most = float(np.interp(slope, [0, .06, .25], [190, 90, 34]))
        flags = f"pq12YYa{most:.0f}" if area > 60 else "pYY"
        try:
            r = triangle.triangulate(data, flags)
        except Exception:
            r = triangle.triangulate(data, "p")
        v, t = r["vertices"], r["triangles"]
        a, b, c = v[t[:, 0]], v[t[:, 1]], v[t[:, 2]]
        cross = (b[:, 0] - a[:, 0]) * (c[:, 1] - a[:, 1]) - (b[:, 1] - a[:, 1]) * (c[:, 0] - a[:, 0])
        t[cross > 0] = t[cross > 0][:, [0, 2, 1]]  # up-facing with +z south
        V.append(v)
        T.append(t[np.abs(cross) > 1e-4] + base)
        base += len(v)
    if not V:
        return None
    return np.vstack(V), np.vstack(T)


def level(x, z):
    """Height of the terrain grid at points in the region, as the app reads it."""
    grid = STATE["height"]
    u, w = np.clip((x - X0) / 4, 0, grid.shape[1] - 1.001), np.clip((z - Z0) / 4, 0, grid.shape[0] - 1.001)
    i, j = u.astype(int), w.astype(int)
    u, w = u - i, w - j
    h = lambda b, a: grid[b, a] / 128.  # noqa: E731
    return (h(j, i) * (1 - u) + h(j, i + 1) * u) * (1 - w) + (h(j + 1, i) * (1 - u) + h(j + 1, i + 1) * u) * w


def strays(a, b):
    """Edges that leave the curved ground by more than 3 cm somewhere between their ends."""
    ya, yb = level(*a.T), level(*b.T)
    gap = np.zeros(len(a))
    for k in (.25, .5, .75):
        gap = np.maximum(gap, np.abs(level(*(a + (b - a) * k).T) - (ya + (yb - ya) * k)))
    return (gap > .03) & (np.hypot(*(b - a).T) > 1.6)


def refine(v, t, corner):
    """Split the triangles whose edges stray. The choice depends on the edge alone, so neighbours split alike."""
    for _ in range(5):
        n = len(v)
        e = np.sort(np.stack([t[:, [0, 1]], t[:, [1, 2]], t[:, [2, 0]]], 1), 2).astype("i8")
        edge, back = np.unique(e[..., 0] * n + e[..., 1], return_inverse=True)
        a, b = v[edge // n], v[edge % n]
        cut = strays(a + corner, b + corner)
        if not cut.any():
            break
        at = np.full(len(edge), -1)
        at[cut] = n + np.arange(cut.sum())
        v = np.vstack([v, np.round((a[cut] + b[cut]) / 2, 2)])
        m = at[back.reshape(-1, 3)]  # new points on the edges 01, 12 and 20 of every triangle
        out = [t[(m < 0).all(1)]]
        count = (m >= 0).sum(1)
        for k in range(3):  # turn each triangle so that the split edges come first
            p, q, r = t[:, k], t[:, (k + 1) % 3], t[:, (k + 2) % 3]
            x, y, w = m[:, k], m[:, (k + 1) % 3], m[:, (k + 2) % 3]
            one = (count == 1) & (x >= 0)
            two = (count == 2) & (w < 0)
            three = (count == 3) & (k == 0)
            out += [np.stack(c, 1) for c in ((p[one], x[one], r[one]), (x[one], q[one], r[one]),
                                             (x[two], q[two], y[two]), (p[two], x[two], y[two]), (p[two], y[two], r[two]),
                                             (p[three], x[three], w[three]), (x[three], q[three], y[three]),
                                             (w[three], y[three], r[three]), (x[three], y[three], w[three]))]
        t = np.vstack(out)
    return v, t


def follow(p):
    """The same for a line."""
    for _ in range(5):
        cut = strays(p[:-1], p[1:])
        if not cut.any():
            break
        p = np.insert(p, np.flatnonzero(cut) + 1, np.round((p[:-1][cut] + p[1:][cut]) / 2, 2), axis=0)
    return p


STATE = {}


def setup(build):
    G = pickle.loads((Path(build) / "ground.pkl").read_bytes())
    net = pickle.loads((Path(build) / "network.pkl").read_bytes())
    lines = pickle.loads((Path(build) / "levels.pkl").read_bytes())
    seen, soft, drive = [], [], []
    for e in net["edges"]:
        seen.append(LineString(e["p"]))
        x, z = e["p"][len(e["p"]) // 2]
        soft.append(e["cls"].startswith("motorway") or PARK.contains(shapely.Point(x, z)) and e["cls"] == "service")
        drive.append(e["cls"] == "service")
    STATE.update(G=G, tree=shapely.STRtree(seen), soft=np.array(soft), drive=np.array(drive), height=heights(Path(build)))
    strip = foreshore()
    for k in ("land", "road"):
        G[k] = clean(shapely.set_precision(G[k].difference(strip), .01), 1, .5)
    G["paths"] = {k: clean(shapely.set_precision(g.difference(strip), .01), .5, .5) for k, g in G["paths"].items()}
    STATE["older"] = foreshore("roads")
    shapely.prepare(STATE["older"])
    decks = [LineString(l["q"]).buffer(l["w"] / 2 + .8, cap_style="flat") for l in lines if l["bridge"] and l["kind"] == "road"]
    STATE["decks"] = shapely.union_all([*decks, G["cuttings"].buffer(.4)])
    shapely.prepare(STATE["decks"])
    STATE["surf"] = {"land": G["land"], "road": G["road"], **G["paths"]}
    STATE["trees"] = {k: (shapely.STRtree(parts(g)), parts(g)) for k, g in STATE["surf"].items()}
    segs, dirs = [], []
    for e in net["edges"]:
        if e["cls"] == "service":
            continue
        for a, b in zip(e["p"], e["p"][1:]):
            segs.append(LineString([a, b]))
            dirs.append((np.arctan2(b[1] - a[1], b[0] - a[0]) % np.pi) / np.pi * 256 % 256)
    STATE["segs"], STATE["dirs"] = shapely.STRtree(segs), np.array(dirs)
    beach = STATE["G"]["cover"]
    STATE["cover"] = beach


def outline(strip):
    """The edges of the strip, and triangles that fill it. The hand-made roads end where these do, a hand's breadth past
    the line so that no crack is left between them and the general streets."""
    edges, inner = [], []
    for q in parts(strip):
        edges += [(*a, *b) for r in (q.exterior, *q.interiors) for a, b in zip(r.coords, r.coords[1:])]
        for t in shapely.get_parts(shapely.constrained_delaunay_triangles(q.buffer(.07, join_style="mitre"))):
            a, b, c = np.asarray(t.exterior.coords)[:3]
            turn = np.sign((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]))
            inner.append((*a, *b, *c) if turn > 0 else (*a, *c, *b))
    return np.array(edges, "f4"), np.array(inner, "f4")


def cuts(net, strip):
    """Where a road crosses the edge of the strip: the points at both sides of it, a then b, with the strip where
    (b - a) x (p - a) is above zero. The two asphalts blend there."""
    out = []
    shapely.prepare(strip)
    for l in net["links"]:
        line = LineString(l["p"])
        if l["tunnel"] or l["bridge"] or not line.intersects(strip.boundary):
            continue
        for at in shapely.get_parts(line.intersection(strip.boundary)):
            if at.geom_type != "Point":
                continue
            s, c = line.project(at), np.asarray(at.coords[0])
            t = np.subtract(line.interpolate(min(line.length, s + 1)).coords[0], line.interpolate(max(0, s - 1)).coords[0])
            t /= np.hypot(*t)
            ahead, behind = (strip.contains(shapely.Point(c + t * d)) for d in (2, -2))
            if ahead != behind:
                d = t if ahead else -t
                n = np.array([d[1], -d[0]]) * l["w"] / 2
                out.append([*(c - n), *(c + n)])
    return np.array(out, "f4").reshape(-1, 4)


def edge_lines(cell, road, water):
    """Boundary lines of the carriageway and of the shore inside a tile, with a type for each run."""
    out = []
    for g, shore in ((road, False), (water, True)):
        if g.is_empty:
            continue
        # Oriented rings keep the carriageway (or water) on one known side of every line.
        g = shapely.orient_polygons(g)
        rim = shapely.MultiLineString([LineString(r.coords) for q in parts(g) for r in (q.exterior, *q.interiors)])
        inner = cell.buffer(-.02)
        lines = shapely.line_merge(shapely.intersection(rim, inner), directed=True)
        for l in shapely.get_parts(lines):
            if l.geom_type != "LineString" or l.length < .4:
                continue
            p = np.asarray(l.simplify(.03).segmentize(7.0).coords)
            mid = (p[1:] + p[:-1]) / 2
            if shore:
                j = np.clip((mid[:, 1] - Z0).astype(int), 2, STATE["cover"].shape[0] - 3)
                i = np.clip((mid[:, 0] - X0).astype(int), 2, STATE["cover"].shape[1] - 3)
                sand = np.array([((STATE["cover"][b - 2:b + 3, a - 2:a + 3] & 31) == 7).any() for a, b in zip(i, j)])
                wild = np.array([((STATE["cover"][b - 2:b + 3, a - 2:a + 3] & 31) == 5).any() for a, b in zip(i, j)])
                kind = np.where(sand | wild, BEACH, WALL)
            else:
                near = STATE["tree"].nearest(shapely.points(mid))
                t = np.diff(p, axis=0)
                beside = mid + np.c_[t[:, 1], -t[:, 0]] / np.maximum(np.hypot(*t.T), 1e-6)[:, None] * .9
                j, i = np.clip((beside[:, 1] - Z0).astype(int), 0, STATE["cover"].shape[0] - 1), np.clip((beside[:, 0] - X0).astype(int), 0, STATE["cover"].shape[1] - 1)
                paved = (STATE["cover"][j, i] & 32 > 0) | (STATE["cover"][j, i] & 31 == 1)
                kind = np.where(STATE["soft"][near] & ~paved, SOFT, KERB)
                kind[STATE["drive"][near] & (STATE["cover"][j, i] & 63 == 8)] = RAMP  # a driveway runs into its car park without a kerb
                kind[shapely.contains(STATE["decks"], shapely.points(mid))] = NONE
                kind[shapely.dwithin(STATE["older"], shapely.points(mid), .35)] = NONE  # one road carries on in the other
            start = 0
            for k in range(1, len(kind) + 1):
                if k == len(kind) or kind[k] != kind[start]:
                    if kind[start] != NONE:
                        out.append((int(kind[start]), p[start:k + 1] if kind[start] == BEACH else follow(p[start:k + 1])))
                    start = k
    return out


def tile(args):
    tx, tz = args
    x0, z0 = X0 + tx * TILE, Z0 + tz * TILE
    cell = box(x0, z0, min(x0 + TILE, X1), min(z0 + TILE, Z1))
    i, j = tx * TILE // 4, tz * TILE // 4
    h = STATE["height"][j:j + 65, i:i + 65].astype("f4") / 128
    gy, gx = np.gradient(h, 4)
    slope = float(np.percentile(np.hypot(gx, gy), 80))
    # Points every 8 m along tile borders keep neighbouring tiles watertight.
    frame = cell.segmentize(8.0)
    meshes, clip = [], {}
    for k in KINDS:
        tree, items = STATE["trees"][k]
        hit = tree.query(frame, predicate="intersects")
        g = shapely.union_all([shapely.intersection(items[q], frame) for q in hit]) if len(hit) else MultiPolygon()
        clip[k] = clean(shapely.set_precision(g, .01), .25, .3) if not g.is_empty else MultiPolygon()
        m = mesh(clip[k], x0, z0, TILE, slope) if not clip[k].is_empty else None
        if m is None:
            continue
        v, t = refine(*m, np.array([x0, z0]))
        assert len(v) < 65536, (tx, tz, k, len(v))
        turn = np.zeros(len(t), "u1")
        if k in LAID:
            mid = v[t].mean(1) + [x0, z0]
            turn = STATE["dirs"][STATE["segs"].nearest(shapely.points(mid))].astype("u1")
            if k != "road":  # one laying pattern per block, or the joints would break at every triangle
                e = v[t]
                a, b = e[:, 1] - e[:, 0], e[:, 2] - e[:, 0]
                area = np.abs(a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0])
                bins = np.bincount(turn.astype(int) % 128 // 4, area, 32)
                best = np.argmax(bins + .5 * (np.roll(bins, 1) + np.roll(bins, -1)))
                turn[:] = np.round(np.average((turn.astype(int) % 128 - best * 4 + 64) % 128 - 64, weights=area * (np.abs((turn.astype(int) % 128 - best * 4 + 64) % 128 - 64) < 9) + 1e-9) + best * 4) % 128
        meshes.append((KINDS.index(k), np.rint(np.clip(v, 0, 256) * 100).astype("u2"), t.astype("u2"), turn))
    runs = []
    for kind, p in edge_lines(cell, clip["road"], STATE["G"]["water"].intersection(cell)):
        if kind != WALL:  # the baked scene already has the river wall
            runs.append((kind, np.rint(np.clip(p - [x0, z0], 0, 256) * 100).astype("u2")))
    return tx, tz, meshes, runs


if __name__ == "__main__":
    build, out = Path(sys.argv[1]), Path(sys.argv[2])
    grid = heights(build)
    jobs = [(tx, tz) for tz in range(NZ) for tx in range(NX)]
    with mp.get_context("fork").Pool(2, setup, (str(build),), maxtasksperchild=60) as pool:
        done = sorted(pool.imap_unordered(tile, jobs, chunksize=4), key=lambda r: (r[1], r[0]))
    table, xz, idx, turn, runs, line = [], [], [], [], [], []
    nv = nt = nl = 0
    for tx, tz, meshes, edges in done:
        for kind, v, t, d in meshes:
            table.append((tx, tz, kind, nv, len(v), nt, len(t)))
            nv, nt = nv + len(v), nt + len(t)
            xz.append(v), idx.append(t), turn.append(d)
        for kind, p in edges:
            runs.append((tx, tz, kind, nl, len(p)))
            nl += len(p)
            line.append(p)
    cover = pickle.loads((build / "ground.pkl").read_bytes())["cover"]
    # Bit 7 marks the hand-made foreshore strip.
    mask = np.zeros_like(cover)
    for q in parts(foreshore()):
        cv2.fillPoly(mask, [np.rint((np.asarray(r.coords) - [X0, Z0]) * 16).astype("i4") for r in (q.exterior, *q.interiors)], 1, shift=4)
    cover |= mask << 7
    # Open lawn that no tree may stand on, as circles along the grass avenues.
    vistas = pickle.loads((build / "ground.pkl").read_bytes())["vistas"]
    clearing = [(p.x, p.y, half) for line, half in vistas for p in (line.interpolate(s) for s in np.arange(0, line.length + 6, 6))]
    rim, inner = outline(foreshore())
    raw, size = write(out / "ground.gz", dict(
        frame=np.array([X0, Z0, X1, Z1, TILE, 4, grid.shape[1], grid.shape[0]], "f4"),
        height=delta(grid), lift=lifts(foreshore()), cover=cover,
        mesh=np.array(table, "i4"), xz=np.vstack(xz), idx=np.vstack(idx), turn=np.concatenate(turn),
        run=np.array(runs, "i4"), line=np.vstack(line), clearing=np.array(clearing, "f4"),
        cut=cuts(pickle.loads((build / "network.pkl").read_bytes()), foreshore()), rim=rim, inner=inner))
    count = np.zeros(len(KINDS), int)
    for r in table:
        count[r[2]] += r[6]
    print("triangles", dict(zip(KINDS, count.tolist())), nt, "kerb points", nl, "bytes", raw, size)
