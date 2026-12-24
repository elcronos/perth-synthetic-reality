"""Heights for every street and railway, then a terrain that meets them.

The 30 m surface model has no bridges or cuttings. This step keeps streets near the terrain,
gives each mapped bridge room above whatever passes beneath it, spreads the difference along the
approaches, and finally carves the ground to the carriageways that lie on it.
Output: build/streets/levels.pkl (heights per edge point) and build/streets/ground.npy (2 m grid).
Usage: python streets/levels.py build/streets geo/height.npy geo/river.wkb data/geo.bin, then footbridges.py
"""

import json
import pickle
import sys
from collections import defaultdict
from pathlib import Path

import numba as nb
import numpy as np
import shapely
from scipy import ndimage as nd
from scipy.spatial import cKDTree
from shapely.geometry import LineString

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(Path(__file__).parent))
from osm import X0, X1, Z0, Z1  # noqa: E402
from tunnel import alignment, bored, mouths  # noqa: E402

STEP, CELL, PAD = 8.0, 2.0, 240
ROAD = .175  # a carriageway lies this far above the terrain grid
RIM = .092   # the road of the hand-made foreshore strip lies this much lower
FILM = (866, 886, 2.46)  # x and height of the last metres of the level road on Riverside Drive (surface in src/drive.hpp)
TILT = .12   # the steepest that a junction lies on a hill
BORE = 7.6   # from the road of the Northbridge Tunnel to the streets above: 5.2 m of room, then the roof
APART = 1.5  # metres between streets on different levels; less than that is a slope or a junction on a hill
GX0, GZ0 = X0 - PAD, Z0 - PAD
COLS, ROWS = int((X1 - X0 + 2 * PAD) / CELL), int((Z1 - Z0 + 2 * PAD) / CELL)


class Terrain:
    def __init__(self, path):
        self.h = np.load(path)

    def __call__(self, x, z):
        f = np.clip((np.asarray(x, float) + 7800) / 4, 0, self.h.shape[1] - 1.001)
        g = np.clip((np.asarray(z, float) + 7800) / 4, 0, self.h.shape[0] - 1.001)
        i, j = f.astype(int), g.astype(int)
        u, v = f - i, g - j
        h = self.h
        return (h[j, i] * (1 - u) + h[j, i + 1] * u) * (1 - v) + (h[j + 1, i] * (1 - u) + h[j + 1, i + 1] * u) * v


# Ground that is level although the surface model, which includes buildings, says otherwise: middle, bearing of its long
# side, its edges from the middle along and across that side, and its height. The roads of Elizabeth Quay Bus Station.
LEVEL = [((-94.8, -395.0), 20.9, (-97, 93, -64, 27), 9.4)]


def flatten(terrain):
    for (cx, cz), turn, (x0, x1, z0, z1), height in LEVEL:
        i0, j0 = int(cx + 7800 - 160) // 4, int(cz + 7800 - 160) // 4
        x, z = np.meshgrid(np.arange(i0, i0 + 80) * 4. - 7800 - cx, np.arange(j0, j0 + 80) * 4. - 7800 - cz)
        c, s = np.cos(np.radians(turn)), np.sin(np.radians(turn))
        u, v = x * c + z * s, z * c - x * s
        off = np.hypot(np.maximum(0, np.maximum(x0 - u, u - x1)), np.maximum(0, np.maximum(z0 - v, v - z1)))
        k = 1 - smoothstep(np.clip(off / 22, 0, 1))
        terrain.h[j0:j0 + 80, i0:i0 + 80] = terrain.h[j0:j0 + 80, i0:i0 + 80] * (1 - k) + height * k


# The top of the Mount Eliza escarpment as OpenStreetMap maps it, from south-west to north-east.
EDGE = (148255802, 148255034)


def sharpen(terrain, osm, net):
    """Put the edge of Kings Park back where it is.

    The 30 m surface model turns the escarpment into a slope 150 m long, with the war memorial and Fraser Avenue
    halfway down it. Carry the level of the park out to the mapped edge, then drop by a rock face and a steep bank
    to the old surface before the first road below.
    """
    cliffs = {i: np.array([(x, z) for _, x, z in nodes]) for i, nodes, _ in osm["cliffs"]}
    line = LineString(np.vstack([cliffs[i] for i in EDGE]))
    inland, step = 105., 4.
    s = np.arange(0, line.length, step)
    p = np.array([line.interpolate(q).coords[0] for q in s])
    smooth = nd.gaussian_filter1d(p, 6, axis=0, mode="nearest")
    t = np.gradient(smooth, axis=0)
    t /= np.linalg.norm(t, axis=1)[:, None]
    low = np.c_[-t[:, 1], t[:, 0]]  # maps draw a cliff with its low side on the right
    top = np.mean([terrain(*(p - low * d).T) for d in np.linspace(inland - 18, inland + 18, 7)], axis=0)
    top = nd.gaussian_filter1d(top, 10, mode="nearest")
    roads = shapely.union_all([LineString(e["p"]) for e in net["edges"] if not e["bridge"] and not e["tunnel"]])
    room = np.full(len(p), 90.)
    for k in range(len(p)):
        hit = roads.intersection(LineString([p[k] + low[k] * 5, p[k] + low[k] * 90]))
        if not hit.is_empty:
            room[k] = hit.distance(shapely.Point(p[k]))
    room = nd.gaussian_filter1d(np.clip(nd.minimum_filter1d(room, 9) - 12, 14, 62), 5, mode="nearest")
    # Every cell takes the station nearest to it.
    pad = 170
    i0, j0 = (np.array([p[:, 0].min(), p[:, 1].min()]) + 7800 - pad).astype(int) // 4
    i1, j1 = (np.array([p[:, 0].max(), p[:, 1].max()]) + 7800 + pad).astype(int) // 4
    x, z = np.meshgrid(np.arange(i0, i1) * 4. - 7800, np.arange(j0, j1) * 4. - 7800)
    dist, k = cKDTree(p).query(np.stack([x, z], -1))
    off = np.stack([x, z], -1) - p[k]
    below = (off * low[k]).sum(-1) > 0
    end = np.where((k == 0) | (k == len(p) - 1), np.abs((off * t[k]).sum(-1)), 0)
    ease = 1 - smoothstep(np.clip(end / 70, 0, 1))
    old = terrain.h[j0:j1, i0:i1].copy()
    u = np.clip(dist / room[k], 0, 1)
    ledge = top[k] - .16 * np.maximum(top[k] - old, 0)
    bank = old + np.maximum(ledge - old, 0) * (1 - u) * (1 - .35 * u) * ease
    plateau = old + (top[k] - old) * (1 - smoothstep(np.clip((dist / inland - .5) / .65, 0, 1))) * ease

    def soft(h, side, width):  # stations change at the bends of the edge: smooth each side by itself
        w = nd.gaussian_filter(side.astype(float), width)
        return old + nd.gaussian_filter((h - old) * side, width) / np.maximum(w, 1e-6)

    terrain.h[j0:j1, i0:i1] = np.where(below, soft(bank, below, 1.2), soft(plateau, ~below, 3.5))
    print("escarpment", round(line.length), "m, top", top.min().round(1), top.max().round(1), "raised by up to", float((terrain.h[j0:j1, i0:i1] - old).max().round(1)))


def smoothstep(t):
    return t * t * (3 - 2 * t)


def foreshore(part="strip"):
    """The strip that keeps its hand-made ground, or only the older roads in it."""
    rows = json.loads((Path(__file__).parent / "corridor.json").read_text())[part]
    return shapely.union_all([shapely.Polygon(r[0], r[1:]) for r in rows])


def nearby(strip, x, z):
    """1 inside the foreshore strip and at its rim, falling to 0 over ten metres."""
    d = np.full(x.shape, 99.)
    close = shapely.dwithin(strip, shapely.points(x, z), 14)
    d[close] = shapely.distance(strip, shapely.points(x[close], z[close]))
    return 1 - smoothstep(np.clip((d - 1.5) / 10, 0, 1))


class Baked:
    """Tops of the bridge decks that keep their models from the original scene: Narrows, Causeway and Windan."""

    def __init__(self, path):
        t = np.memmap(path, "f4", "r").reshape(-1, 3, 16)
        self.face = np.array(t[t[:, 0, 3] == 8][:, :, :3])
        self.tree = cKDTree(self.face.mean(1)[:, [0, 2]])

    def __call__(self, p):
        """Height of the road base under each point, and whether a deck is there."""
        p = np.asarray(p)
        d, i = self.tree.query(p)
        a = self.face[i]
        n = np.cross(a[:, 1] - a[:, 0], a[:, 2] - a[:, 0])
        n[np.abs(n[:, 1]) < 1e-6, 1] = 1
        return a[:, 0, 1] - ((p[:, 0] - a[:, 0, 0]) * n[:, 0] + (p[:, 1] - a[:, 0, 2]) * n[:, 2]) / n[:, 1] - ROAD, d < 9


@nb.njit(cache=True)
def flat(y, at, first, member, fixed, much):
    """Move the points of each junction towards the plane that fits them best, tilted by no more than TILT."""
    for c in range(len(first) - 1):
        a, b = first[c], first[c + 1]
        n = b - a
        mx = mz = my = 0.0
        for k in range(a, b):
            i = member[k]
            mx += at[i, 0]
            mz += at[i, 1]
            my += y[i]
        mx, mz, my = mx / n, mz / n, my / n
        xx = zz = xz = xy = zy = 0.0
        for k in range(a, b):
            i = member[k]
            u, w, h = at[i, 0] - mx, at[i, 1] - mz, y[i] - my
            xx += u * u
            zz += w * w
            xz += u * w
            xy += u * h
            zy += w * h
        xx += 20.0  # points in a line leave the tilt across it open
        zz += 20.0
        d = xx * zz - xz * xz
        gx, gz = (xy * zz - zy * xz) / d, (zy * xx - xy * xz) / d
        tilt = np.sqrt(gx * gx + gz * gz)
        if tilt > TILT:
            gx, gz = gx * TILT / tilt, gz * TILT / tilt
        for k in range(a, b):
            i = member[k]
            if not fixed[i]:
                y[i] += much * (my + gx * (at[i, 0] - mx) + gz * (at[i, 1] - mz) - y[i])


@nb.njit(cache=True)
def relax(y, dem, wd, start, neighbour, up, low, along, gap, ease, fixed, tied, share, at, first, member, bend, most, piece, climb, rounds):
    n = len(y)
    for r in range(rounds + 60):
        last = r >= rounds  # the street stays as it is while bridges, forks and junctions settle
        for i in range(n):
            if last or fixed[i]:
                continue
            a, b = start[i], start[i + 1]
            if a == b:
                continue
            m = 0.0
            for k in range(a, b):
                m += y[neighbour[k]]
            m /= b - a
            y[i] += 1.55 * ((wd[i] * dem[i] + m) / (wd[i] + 1) - y[i]) if r % 4 else ((wd[i] * dem[i] + m) / (wd[i] + 1) - y[i])
        for c in range(len(up)):  # room where two streets cross, between the points of either on both sides
            (a, b), (i, j), (u, v) = up[c], low[c], along[c]
            short = gap[c] - (y[a] * (1 - u) + y[b] * u - y[i] * (1 - v) - y[j] * v)
            if short > 0:
                rise, drop = short * ease[c] / ((1 - u) ** 2 + u * u), short * (1 - ease[c]) / ((1 - v) ** 2 + v * v)
                y[a] += rise * (1 - u)
                y[b] += rise * u
                y[i] -= drop * (1 - v)
                y[j] -= drop * v
        for c in range(len(bend)):  # crests and dips are long enough for the speed of the street
            a, i, b = bend[c]
            u = most[c, 1]
            off = (1 - u) * y[a] + u * y[b] - y[i]
            over = off - most[c, 0] if off > most[c, 0] else off + most[c, 0] if off < -most[c, 0] else 0.0
            if over == 0.0:
                continue
            free = 0.0 if fixed[i] else 1.0
            left, right = 0.0 if fixed[a] else 1 - u, 0.0 if fixed[b] else u
            whole = free + left * (1 - u) + right * u
            if whole > 0:
                over /= whole
                y[i] += over * free
                y[a] -= over * left
                y[b] -= over * right
        for c in range(len(piece)):  # and no piece climbs more than a street does
            a, b = piece[c]
            d = y[b] - y[a]
            over = d - climb[c] if d > climb[c] else d + climb[c] if d < -climb[c] else 0.0
            if over != 0.0:
                left, right = 0.0 if fixed[a] else 1.0, 0.0 if fixed[b] else 1.0
                if left + right > 0:
                    y[a] += over * left / (left + right)
                    y[b] -= over * right / (left + right)
        for c in range(len(tied)):  # side by side on one carriageway
            i, a, b = tied[c]
            u = share[c]
            d = .5 * (y[i] - (1 - u) * y[a] - u * y[b])
            if not fixed[i]:
                y[i] -= d
            if not fixed[a]:
                y[a] += d * (1 - u)
            if not fixed[b]:
                y[b] += d * u
        flat(y, at, first, member, fixed, .9 if last else .5)
    return y


# Metres a second along each class of street, for the length of its crests and dips.
PACE = {"motorway": 25, "trunk": 22, "motorway_link": 19, "trunk_link": 18, "primary": 17, "secondary": 17, "tertiary": 16, "service": 8, "rail": 25}


def bends(lines, xy):
    """Every three points in a row along a street, and on through its joints. Returns them with how far the middle one
    may lie off the line between its neighbours, for 2 m/s2 at the pace of the street, and its share of that line."""
    row, most, arms = [], [], defaultdict(list)

    def add(a, i, b, pace):
        p, q = np.hypot(*(xy[i] - xy[a])), np.hypot(*(xy[b] - xy[i]))
        if p > .3 and q > .3:
            row.append((a, i, b))
            most.append((2 / pace ** 2 * p * q / 2, p / (p + q)))

    for l in lines:
        n, pace = l["nodes"], PACE.get(l["cls"], 14)
        for a, i, b in zip(n, n[1:], n[2:]):
            add(a, i, b, pace)
        if not l["tunnel"] or bored(l):
            arms[l["kind"], n[0]].append((n[1], l["rank"], pace))
            arms[l["kind"], n[-1]].append((n[-2], l["rank"], pace))
    for (_, i), at in arms.items():
        for k, (a, ra, pa) in enumerate(at):
            best = None
            for b, rb, pb in at[k + 1:]:
                u, v = xy[a] - xy[i], xy[b] - xy[i]
                c = -float(u @ v) / max(np.hypot(*u) * np.hypot(*v), 1e-6)
                if c > .87 and (best is None or c > best[0]):
                    best = (c, b, min(pa, pb))
            if best:
                add(a, i, best[1], best[2])
    return np.array(row, np.int64), np.array(most)


# The steepest that each class of street climbs. The hills of Perth reach about an eighth on the main streets.
CLIMB = {"motorway": .06, "trunk": .07, "motorway_link": .08, "trunk_link": .08, "rail": .04, "primary": .125, "secondary": .125, "tertiary": .135, "service": .19}


def climbs(lines, xy):
    """Every piece of street in the open with the most that it may rise or fall."""
    row, most = [], []
    for l in lines:
        if l["tunnel"]:
            continue
        for a, b in zip(l["nodes"], l["nodes"][1:]):
            row.append((a, b))
            most.append(np.hypot(*(xy[b] - xy[a])) * CLIMB.get(l["cls"], .15))
    return np.array(row, np.int64), np.array(most)


def siblings(lines, xy):
    """Where one street splits off another, the two stay level for as long as their carriageways overlap, and again where
    they touch after a narrow gap.

    Returns the points of one, each with the two points of the other that it lies between, and the share of the second.
    """
    arms = defaultdict(list)
    for k, l in enumerate(lines):
        if l["kind"] == "road" and (not l["tunnel"] or bored(l)):
            arms[l["ids"][0]].append((k, False))
            arms[l["ids"][-1]].append((k, True))

    def outward(k, back):
        q = lines[k]["nodes"][::-1] if back else lines[k]["nodes"]
        return q

    def ahead(nodes, far=14.):
        p = xy[nodes]
        s = np.r_[0, np.cumsum(np.hypot(*np.diff(p, axis=0).T))]
        d = p[max(1, int(np.searchsorted(s, min(far, s[-1]))))] - p[0]
        return d / max(np.hypot(*d), 1e-6)

    def chain(k, back, most=240.):
        """Follow a street straight on through the joints after this one."""
        nodes, wide = list(outward(k, back)), [lines[k]["w"]] * len(lines[k]["nodes"])
        gone, seen = length(lines[k]), {k}
        while gone < most:
            end = lines[k]["ids"][0 if back else -1]
            t = -ahead(nodes[::-1])
            best = None
            for n, b in arms[end]:
                if n not in seen and (c := float(ahead(outward(n, b)) @ t)) > .93 and (best is None or c > best[0]):
                    best = (c, n, b)
            if best is None:
                break
            _, k, back = best
            seen.add(k)
            more = outward(k, back)[1:]
            nodes += list(more)
            wide += [lines[k]["w"]] * len(more)
            gone += length(lines[k])
        return nodes, wide

    tied, share, done = [], [], set()
    for node, at in arms.items():
        if len(at) < 3:
            continue
        for m, (a, ba) in enumerate(at):
            for b, bb in at[m + 1:]:
                if a == b or ahead(outward(a, ba)) @ ahead(outward(b, bb)) < .8:
                    continue
                na, wa = chain(a, ba)
                nb_, wb = chain(b, bb)
                line = LineString(xy[nb_])
                s = np.r_[0, np.cumsum(np.hypot(*np.diff(xy[nb_], axis=0).T))]
                for i, w in zip(na[1:], wa[1:]):
                    p = shapely.Point(xy[i])
                    j = min(max(1, int(np.searchsorted(s, line.project(p)))), len(s) - 1)
                    gap = line.distance(p) - (w + wb[j]) / 2
                    if gap > 3 or i in nb_:
                        break
                    if gap > -.3 or (i, nb_[j]) in done:
                        continue
                    done.add((i, nb_[j]))
                    tied.append((i, nb_[j - 1], nb_[j]))
                    share.append(float(np.clip((line.project(p) - s[j - 1]) / max(s[j] - s[j - 1], .01), 0, 1)))
    print(len(tied), "points level with the street they leave")
    return np.array(tied, np.int64).reshape(-1, 3), np.array(share)


def twins(lines, xy, apart=2.5):
    """The two directions of a street with little between them lie level with each other, as on one bridge.

    Returns the points of each direction like `siblings`.
    """
    names = defaultdict(list)
    for k, l in enumerate(lines):
        if l["kind"] == "road" and l["oneway"] and l["name"] and not l["tunnel"]:
            names[l["name"]].append(k)
    tied, share = [], []
    for group in names.values():
        paths = {k: LineString(xy[lines[k]["nodes"]]) for k in group}
        for k in group:
            nodes = lines[k]["nodes"]
            ways = np.gradient(xy[nodes], axis=0)
            for j in group:
                other = lines[j]["nodes"]
                reach = (lines[k]["w"] + lines[j]["w"]) / 2 + apart
                if j == k or paths[k].distance(paths[j]) > reach:
                    continue
                s = np.r_[0, np.cumsum(np.hypot(*np.diff(xy[other], axis=0).T))]
                for i, way in zip(nodes, ways):
                    p = shapely.Point(xy[i])
                    u = paths[j].project(p)
                    if i in other or not .01 < u < s[-1] - .01 or paths[j].distance(p) > reach:
                        continue
                    q = min(max(1, int(np.searchsorted(s, u))), len(s) - 1)
                    t = xy[other[q]] - xy[other[q - 1]]
                    if t @ way < -.9 * np.hypot(*t) * np.hypot(*way):
                        tied.append((i, other[q - 1], other[q]))
                        share.append(float(np.clip((u - s[q - 1]) / max(s[q] - s[q - 1], .01), 0, 1)))
    print(len(tied), "points level with the other direction")
    return np.array(tied, np.int64).reshape(-1, 3), np.array(share)


def junctions(lines, xy, near):
    """The points of each junction: where three or more arms meet, the short links between such places, and the first
    metres of every arm. Returns where each junction starts in the list of points, and the list."""
    arms = defaultdict(list)
    for l in lines:
        if l["kind"] == "road" and not l["tunnel"]:
            arms[l["nodes"][0]].append((l["nodes"], length(l)))
            arms[l["nodes"][-1]].append((l["nodes"][::-1], length(l)))
    meet = {i for i, a in arms.items() if len(a) != 2}
    links = []
    for i in meet:  # a link may be made of several pieces, such as a bridge and what follows it
        for nodes, size in arms[i]:
            path, end = list(nodes), nodes[-1]
            while end not in meet and size < 46:
                more = [a for a in arms[end] if a[0][1] != path[-2]]
                if len(more) != 1:
                    break
                path += more[0][0][1:]
                size += more[0][1]
                end = path[-1]
            if end in meet and end > i and size < 46:
                links.append((size, i, end, path))
    group = {i: [i] for i in meet if len(arms[i]) > 2}
    for _, i, j, _ in sorted(links):
        a, b = group.get(i), group.get(j)
        if a is None or b is None or a is b:
            continue
        p = xy[a + b]
        if np.hypot(*(p.max(0) - p.min(0))) > 95:
            continue
        a += b
        for k in b:
            group[k] = a
    inner = defaultdict(set)
    for _, i, j, path in links:
        if group.get(i) is not None and group.get(i) is group.get(j):
            inner[id(group[i])] |= set(path)
    first, member, seen = [0], [], set()
    for a in group.values():
        if id(a) in seen:
            continue
        seen.add(id(a))
        points = set(a) | inner[id(a)]
        for i in a:  # the mouth of every arm
            todo = [(i, 0.)]
            while todo:
                p, d = todo.pop()
                for q in near[p]:
                    e = d + np.hypot(*(xy[p] - xy[q]))
                    if e < 13 and q not in points:
                        points.add(q)
                        todo.append((q, e))
        if len(points) > 3:
            member += sorted(points)
            first.append(len(member))
    print(len(first) - 1, "junctions laid flat")
    return np.array(first, np.int64), np.array(member, np.int64)


def polyline(p, step=STEP):
    seg = np.hypot(*np.diff(p, axis=0).T)
    out, src = [p[0]], [0]
    for i, d in enumerate(seg):
        k = max(1, int(round(d / step)))
        for q in range(1, k + 1):
            out.append(p[i] + (p[i + 1] - p[i]) * q / k)
            src.append(i + 1 if q == k else -1)
    return np.array(out), src


def solve(net, osm, terrain, river, baked, strip):
    lines = []  # roads, then railways
    for e in net["edges"]:
        lines.append(dict(kind="road", ids=e["ids"], p=e["p"], bridge=e["bridge"], tunnel=e["tunnel"], rank=e["rank"], w=e["w"], cls=e["cls"], name=e["name"], oneway=e["oneway"]))
    for wid, nodes, t in osm["rails"]:
        if t["railway"] not in ("rail", "light_rail", "subway"):
            continue
        lines.append(dict(kind="rail", ids=[n for n, _, _ in nodes], p=np.array([(x, z) for _, x, z in nodes]),
                          bridge=t.get("bridge", "no") != "no", tunnel=t.get("tunnel", "no") != "no", rank=6, w=4.4, cls="rail"))
    index, xy, near = {}, [], defaultdict(set)
    flags = []
    segs, owner = [], []
    for k, l in enumerate(lines):
        pts, src = polyline(l["p"])
        ids = []
        for q, s in zip(pts, src):
            if s >= 0:
                key = l["ids"][s]
                if key not in index:
                    index[key] = len(xy)
                    xy.append(q)
                    flags.append([0, 0, 0])
                ids.append(index[key])
            else:
                ids.append(len(xy))
                xy.append(q)
                flags.append([0, 0, 0])
        for a, b in zip(ids, ids[1:]):
            near[a].add(b)
            near[b].add(a)
            segs.append(LineString([xy[a], xy[b]]))
            owner.append((k, a, b))
        for i in ids:
            f = flags[i]
            f[0] += l["bridge"]
            f[1] += l["tunnel"]
            f[2] += not l["bridge"] and not l["tunnel"]
        l["nodes"], l["q"] = ids, pts
    xy = np.array(xy)
    flags = np.array(flags)
    dem = terrain(xy[:, 0], xy[:, 1])
    y = dem.copy()
    wd = np.full(len(y), .06)
    aloft = (flags[:, 0] > 0) & (flags[:, 2] == 0)
    under = (flags[:, 1] > 0) & (flags[:, 2] == 0)
    wd[aloft] = 0
    wd[under] = .02
    dem[under] -= 8.5
    # Crossings without a shared node.
    tree = shapely.STRtree(segs)
    ia, ib = tree.query(np.array(segs), predicate="crosses")
    up, low, along, gap, ease = [], [], [], [], []
    level = {}
    length = [np.hypot(*np.diff(l["p"], axis=0).T).sum() for l in lines]
    for a, b in zip(ia, ib):
        if a >= b:
            continue
        ka, a0, a1 = owner[a]
        kb, b0, b1 = owner[b]
        if ka == kb or {a0, a1} & {b0, b1}:
            continue
        la, lb = lines[ka], lines[kb]

        def score(l, k):
            s = 2 * l["bridge"] - 2 * l["tunnel"]
            if l["bridge"]:
                s += -.2 * (l["kind"] == "rail") + min(length[k], 400) / 1000 - .25 * (l["cls"] == "motorway")
            return s
        sa, sb = score(la, ka), score(lb, kb)
        if not (la["bridge"] or lb["bridge"] or la["tunnel"] or lb["tunnel"]):
            if la["rank"] == 0 or lb["rank"] == 0:
                continue
        if abs(sa - sb) < 1e-6:
            continue
        hi, lo = ((a0, a1), (b0, b1)) if sa > sb else ((b0, b1), (a0, a1))
        lh, ll = (la, lb) if sa > sb else (lb, la)
        g = 6.4 if ll["kind"] == "rail" else 6.0
        # A street bridge stays near its own ground level and the road below drops.
        # The freeways run in cuttings through the city.
        e = .8
        if lh["cls"] in ("primary", "secondary", "tertiary", "residential", "unclassified"):
            e = .12 if ll["cls"] == "motorway" else .35 if ll["cls"].startswith(("motorway", "rail")) else .8
        if ll["tunnel"]:  # the street above stays on the ground. Cars get into a car park with less room than a truck needs.
            g, e = 3.4 if ll["cls"] == "service" else BORE if ll["cls"].startswith("motorway") else 7.0, .06
        (p0, p1), (q0, q1) = xy[list(hi)], xy[list(lo)]
        d, f = p1 - p0, q1 - q0
        k = d[0] * f[1] - d[1] * f[0]
        up.append(hi)
        low.append(lo)
        along.append((((q0 - p0)[0] * f[1] - (q0 - p0)[1] * f[0]) / k, ((q0 - p0)[0] * d[1] - (q0 - p0)[1] * d[0]) / k))
        gap.append(g)
        ease.append(e)
        if g == BORE:  # it is as deep where it comes out as under the street that crosses it there
            for end, n in ((ll["ids"][0], ll["nodes"][0]), (ll["ids"][-1], ll["nodes"][-1])):
                if flags[n, 2] and np.hypot(*(xy[n] - xy[list(lo)].mean(0))) < 40:
                    up.append(hi)
                    low.append((n, n))
                    along.append((along[-1][0], 0.))
                    gap.append(g)
                    ease.append(e)
    fixed = np.zeros(len(y), bool)
    top, on = baked(xy)
    for i in np.flatnonzero(on & (flags[:, 0] > 0)):
        y[i], fixed[i] = top[i], True
    near_strip = shapely.dwithin(strip, shapely.points(xy), 3) & (flags[:, 0] + flags[:, 1] == 0)
    fixed |= near_strip
    # Streets that carry the road of the film set on begin at its height.
    film = near_strip & (xy[:, 0] > FILM[0]) & (xy[:, 0] < FILM[1]) & (xy[:, 1] > 48) & (xy[:, 1] < 92)
    y[film] = dem[film] = FILM[2] - ROAD
    # Let the approaches of a crossing, and of a bridge that is already there, depart from the terrain.
    seeds = {i for pair in up + low for i in pair} | set(np.flatnonzero(fixed).tolist())
    dist = {i: 0.0 for i in seeds}
    todo = list(seeds)
    while todo:
        nxt = []
        for i in todo:
            for j in near[i]:
                d = dist[i] + np.hypot(*(xy[i] - xy[j]))
                if d < 170 and d < dist.get(j, 1e9) - .01:
                    dist[j] = d
                    nxt.append(j)
        todo = nxt
    for i, d in dist.items():
        if wd[i] > 0:
            wd[i] = .0025 + .05 * (d / 170) ** 2
    wet = shapely.contains(river, shapely.points(xy))
    for i in np.flatnonzero(wet & ~under & ~fixed):
        dem[i], wd[i] = 4.6, .01
    start = np.zeros(len(y) + 1, np.int64)
    ring = []
    for i in range(len(y)):
        ring += sorted(near[i])
        start[i + 1] = len(ring)
    tied, share = (np.concatenate(both) for both in zip(siblings(lines, xy), twins(lines, xy)))
    first, member = junctions(lines, xy, near)
    args = (dem, wd, start, np.array(ring, np.int64), np.array(up, np.int64), np.array(low, np.int64), np.array(along), np.array(gap), np.array(ease), fixed, tied, share, xy, first, member, *bends(lines, xy), *climbs(lines, xy))
    y = relax(y, *args, 2500)
    y[~under] = np.maximum(y[~under], 1.2)
    lean(lines, xy, y, first, member)
    print(len(y), "height points", len(up), "crossings; bridge span heights", np.percentile((y - terrain(*xy.T))[aloft], [5, 50, 95]).round(1))
    for l in lines:
        l["y"] = y[l["nodes"]]
        curve(l)
    return lines


def curve(l, step=2.2):
    """Put points between those of the solver, on a smooth curve through their heights."""
    q, y = np.asarray(l["q"], float), np.asarray(l["y"], float)
    h = np.hypot(*np.diff(q, axis=0).T)
    if len(y) < 3 or h.min() < .05:
        return
    m = np.diff(y) / h
    slope = np.r_[((2 * h[0] + h[1]) * m[0] - h[0] * m[1]) / (h[0] + h[1]), (h[1:] * m[:-1] + h[:-1] * m[1:]) / (h[:-1] + h[1:]),
                  ((2 * h[-1] + h[-2]) * m[-1] - h[-1] * m[-2]) / (h[-1] + h[-2])]
    at, out = [], []
    for k, d in enumerate(h):
        u = np.arange(max(1, int(np.ceil(d / step)))) / max(1, int(np.ceil(d / step)))
        at.append(k + u)
        out.append((1 + 2 * u) * (1 - u) ** 2 * y[k] + u * (1 - u) ** 2 * d * slope[k] + u * u * (3 - 2 * u) * y[k + 1] - u * u * (1 - u) * d * slope[k + 1])
    at, n = np.r_[np.concatenate(at), len(y) - 1], np.arange(len(y))
    l["q"], l["y"] = np.c_[np.interp(at, n, q[:, 0]), np.interp(at, n, q[:, 1])], np.r_[np.concatenate(out), y[-1]]
    if "lean" in l:
        l["lean"] = np.interp(at, n, l["lean"])


def lean(lines, xy, y, first, member):
    """How far every street falls across its width, to lie in the plane of each junction: metres a metre to the left."""
    slope = np.zeros((len(xy), 2))
    inside = np.zeros(len(xy), bool)
    for a, b in zip(first, first[1:]):
        i = member[a:b]
        p, h = xy[i] - xy[i].mean(0), y[i] - y[i].mean()
        g = np.linalg.solve(p.T @ p + 20 * np.eye(2), p.T @ h)
        slope[i], inside[i] = g * min(1, TILT / max(np.hypot(*g), 1e-9)), True
    for l in lines:
        if l["kind"] != "road" or l["tunnel"]:
            continue
        i = np.asarray(l["nodes"])
        t = np.gradient(xy[i], axis=0)
        t /= np.maximum(np.hypot(*t.T), 1e-6)[:, None]
        l["lean"] = slope[i, 0] * t[:, 1] - slope[i, 1] * t[:, 0]
        if inside[i].any() and not inside[i].all():  # and back to level beyond it
            s = np.r_[0, np.cumsum(np.hypot(*np.diff(xy[i], axis=0).T))]
            at = np.flatnonzero(inside[i])
            near = at[np.abs(s[:, None] - s[at]).argmin(1)]
            l["lean"] = l["lean"][near] * np.clip(1 - np.abs(s - s[near]) / 14, 0, 1)


def across(l, u, half, step=1.4):
    """Points on a line at distances u, and at offsets across it: arrays of x, z, height and offset."""
    q, y = np.asarray(l["q"]), np.asarray(l["y"])
    s = np.r_[0, np.cumsum(np.hypot(*np.diff(q, axis=0).T))]
    px, pz, py = np.interp(u, s, q[:, 0]), np.interp(u, s, q[:, 1]), np.interp(u, s, y)
    t = np.gradient(np.c_[px, pz], axis=0) if len(u) > 1 else np.array([q[-1] - q[0]])
    t /= np.maximum(np.linalg.norm(t, axis=1), 1e-6)[:, None]
    off = np.arange(-half, half + .1, step)[:, None]
    fall = np.interp(u, s, l["lean"]) if "lean" in l else 0
    return px + t[:, 1] * off, pz - t[:, 0] * off, np.broadcast_to(py + fall * off, (len(off), len(u))), np.broadcast_to(off, (len(off), len(u)))


def cells(x, z):
    i, j = ((x - GX0) / CELL).astype(int), ((z - GZ0) / CELL).astype(int)
    ok = (i >= 0) & (j >= 0) & (i < COLS) & (j < ROWS)
    return j, i, ok


def length(l):
    return np.hypot(*np.diff(np.asarray(l["q"]), axis=0).T).sum()


def carve(lines, terrain, walled):
    """Meet the carriageways and railways on the ground, and ease back to the natural surface.

    Where streets of different levels come close, the ground belongs to the lowest. The others are drawn as raised
    pieces by footbridges.py, like the ends of bridges. walled: cuttings with walls and a road of their own, where the
    ground stays as it is.
    """
    shapely.prepare(walled)
    xs = GX0 + (np.arange(COLS) + .5) * CELL
    zs = GZ0 + (np.arange(ROWS) + .5) * CELL
    base = terrain(*np.meshgrid(xs, zs)).astype("f4")
    laid = [l for l in lines if not l["bridge"] and not l["tunnel"] and length(l) > .1]
    low = np.full(base.shape, np.inf, "f4")
    for l in laid:
        x, z, y, _ = across(l, np.arange(0, length(l) + .7, 1.4), l["w"] / 2 + 4.5)
        j, i, ok = cells(x, z)
        ok &= ~shapely.contains_xy(walled, x, z)
        np.minimum.at(low, (j[ok], i[ok]), y[ok].astype("f4"))
    total, weight = np.zeros_like(base), np.zeros_like(base)
    for l in laid:
        reach = l["w"] / 2 + 2.6
        x, z, y, off = across(l, np.arange(0, length(l) + 1, 1.4), reach)
        j, i, ok = cells(x, z)
        ok &= ~shapely.contains_xy(walled, x, z)
        j, i, y, off = j[ok], i[ok], y[ok], off[ok]
        w = (1.5 if l["rank"] >= 3 else 1) * np.exp(-(off / reach) ** 2 * 2) * (1 - smoothstep(np.clip((y - low[j, i] - APART) / 1.1, 0, 1)))
        np.add.at(total, (j, i), y * w)
        np.add.at(weight, (j, i), w)
    weight[weight < 1e-3] = 0
    # Carry each approach a little way under its deck, so that the ground does not fall away before the bridge begins.
    ends = {n for l in laid for n in l["ids"]}
    more, share = np.zeros_like(base), np.zeros_like(base)
    for l in lines:
        if not l["bridge"]:
            continue
        L = length(l)
        for first in (True, False):
            if l["ids"][0 if first else -1] not in ends:
                continue
            u = np.arange(.7, min(8, L * .4), 1.)
            if not len(u):
                continue
            x, z, y, _ = across(l, u if first else L - u, l["w"] / 2 + 2)
            j, i, ok = cells(x, z)
            j, i, y = j[ok], i[ok], y[ok]
            free = (weight[j, i] == 0) & ~(low[j, i] < y - APART)
            np.add.at(more, (j[free], i[free]), y[free])
            np.add.at(share, (j[free], i[free]), 1)
    on = weight > 0
    road = np.where(on, total / np.maximum(weight, 1e-6), 0)
    under = share > 0
    road[under], on = (more / np.maximum(share, 1e-6))[under], on | under
    dist, near = nd.distance_transform_edt(~on, return_indices=True)
    dist *= CELL
    hr = road[near[0], near[1]]
    delta = nd.gaussian_filter(hr - base, 2.0)
    fall = np.exp(-(dist / (5 + 2.4 * np.abs(delta))) ** 2)
    out = base + delta * fall
    smooth = nd.gaussian_filter(np.where(on, road, out), 1.0)
    out = np.where(dist < 14, smooth, out)
    # Smoothing must not bury a street that runs below another.
    cap = np.full(base.shape, np.inf, "f4")
    for l in laid:
        x, z, y, _ = across(l, np.arange(0, length(l) + .7, 1.4), l["w"] / 2 + 2.4)
        j, i, ok = cells(x, z)
        ok &= ~shapely.contains_xy(walled, x, z)
        np.minimum.at(cap, (j[ok], i[ok]), y[ok].astype("f4"))
    return np.where(out > cap + APART, cap + .1, out).astype("f4")


if __name__ == "__main__":
    build = Path(sys.argv[1])
    net = pickle.loads((build / "network.pkl").read_bytes())
    osm = pickle.loads((build / "osm.pkl").read_bytes())
    terrain = Terrain(sys.argv[2])
    river = shapely.from_wkb(Path(sys.argv[3]).read_bytes())
    shapely.prepare(river)
    sharpen(terrain, osm, net)
    flatten(terrain)
    strip = foreshore()
    shapely.prepare(strip)
    a, b, c, d = (np.array(strip.bounds) + 7800 + np.array([-20, -20, 20, 20])).astype(int) // 4
    x, z = np.meshgrid(np.arange(a, c) * 4. - 7800, np.arange(b, d) * 4. - 7800)
    terrain.h[b:d, a:c] -= RIM * nearby(strip, x, z)
    lines = solve(net, osm, terrain, river, Baked(sys.argv[4]), strip)
    alignment(net["edges"], lines)
    # The ground meets the road of a cutting over the last few metres of it, and leaves out the strip beside the walls.
    ground = carve(lines, terrain, shapely.union_all([m.part(m.floor.buffer(8), -8, m.deep - 8) for m in mouths(net["edges"])]))
    np.save(build / "ground.npy", ground)
    (build / "levels.pkl").write_bytes(pickle.dumps(lines, protocol=5))
    print("ground", ground.shape, ground.min(), ground.max())
