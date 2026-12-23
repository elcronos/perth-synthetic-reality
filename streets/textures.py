"""Make the tileable surface set: colour, and normal with roughness, one 512 px layer per material.

Everything is synthesised here except asphalt and lawn, which start from the CC0 Poly Haven scans in
references/materials. Finishes and colours follow the Perth photographs listed in references/ATTRIBUTION.md.
Usage: python streets/textures.py streets
"""

import json
import sys
from pathlib import Path

import cv2
import numpy as np
from scipy import ndimage as nd
from scipy.spatial import cKDTree

ROOT = Path(__file__).resolve().parents[1]
N = 1024
OUT = 512


def rng(seed):
    return np.random.default_rng(seed)


def noise(beta, seed, lo=1, hi=N // 2, stretch=(1, 1)):
    """Tileable spectral noise, zero mean and unit deviation."""
    f = np.fft.fftfreq(N) * N
    fx, fy = np.meshgrid(f * stretch[0], f * stretch[1])
    r = np.hypot(fx, fy)
    amp = np.where((r >= lo) & (r <= hi), 1 / np.maximum(r, 1) ** beta, 0)
    w = rng(seed).normal(size=(N, N)) + 1j * rng(seed + 991).normal(size=(N, N))
    n = np.real(np.fft.ifft2(w * amp))
    return ((n - n.mean()) / (n.std() + 1e-9)).astype("f4")


def cells(count, seed, jitter=1.0):
    """Tileable Worley noise: distance to the nearest and second nearest seed, and the seed index."""
    p = rng(seed).random((count, 2)) * N
    q = np.vstack([p + [dx * N, dy * N] for dx in (-1, 0, 1) for dy in (-1, 0, 1)])
    y, x = np.mgrid[0:N, 0:N]
    d, i = cKDTree(q).query(np.c_[x.ravel(), y.ravel()], k=2)
    return d[:, 0].reshape(N, N).astype("f4"), d[:, 1].reshape(N, N).astype("f4"), (i[:, 0] % count).reshape(N, N)


def smooth(a, b, x):
    t = np.clip((x - a) / (b - a), 0, 1)
    return t * t * (3 - 2 * t)


def blur(h, s):
    return nd.gaussian_filter(h, s, mode="wrap")


def mix(a, b, t):
    t = np.asarray(t)[..., None] if np.ndim(t) == 2 else t
    return np.asarray(a) * (1 - t) + np.asarray(b) * t


def flat(c):
    return np.ones((N, N, 3), "f4") * np.array(c, "f4")


def finish(name, rgb, height, rough, metres, depth, occlusion=.5):
    """height in arbitrary units; depth is its full scale in metres."""
    px = metres / N
    h = height * depth
    dx = (np.roll(h, -1, 1) - np.roll(h, 1, 1)) / (2 * px)
    dy = (np.roll(h, -1, 0) - np.roll(h, 1, 0)) / (2 * px)
    n = np.dstack([-dx, -dy, np.ones_like(h)])
    n /= np.linalg.norm(n, axis=2, keepdims=True)
    ao = np.clip(1 - occlusion * np.clip((blur(height, 7) - height) * 1.6, 0, 1), 0, 1)
    rgb = np.clip(rgb * ao[..., None], 0, 1)
    small = lambda a: cv2.resize(a.astype("f4"), (OUT, OUT), interpolation=cv2.INTER_AREA)
    c = small(rgb)
    nn = small(n)
    var = np.clip(1 - np.linalg.norm(nn, axis=2), 0, 1)  # detail lost to scaling becomes roughness
    nn /= np.linalg.norm(nn, axis=2, keepdims=True)
    r = np.sqrt(np.clip(small(np.broadcast_to(rough, (N, N)).astype("f4")) ** 2 + var, 0, 1))
    return name, metres, c, np.dstack([nn[..., 0] * .5 + .5, nn[..., 1] * .5 + .5, r])


def scan(name, metres, tint=(1, 1, 1), gain=1.0, contrast=1.0):
    col = cv2.imread(str(ROOT / f"references/materials/{name}_diff_1k.jpg"))[..., ::-1].astype("f4") / 255
    f = ROOT / f"references/materials/{name}_nor_gl_1k.jpg"
    nor = cv2.imread(str(f))[..., ::-1].astype("f4") / 255 if f.exists() else None
    low = blur(col.mean(2), 60)
    col = col * (low.mean() / low)[..., None]  # flatten large patches so that tiling is not visible
    col = np.clip((col - col.mean((0, 1))) * contrast + col.mean((0, 1)), 0, 1) * np.array(tint) * gain
    return col, nor


def bricks(cols, rows, joint, seed, bond=.5, wobble=.6):
    """Masks for running-bond masonry. joint is in pixels. Returns body mask, edge distance, id."""
    y, x = np.mgrid[0:N, 0:N].astype("f4")
    x = x + noise(1.6, seed + 5, 2, 40) * wobble
    y = y + noise(1.6, seed + 6, 2, 40) * wobble
    bh, bw = N / rows, N / cols
    row = np.floor(y / bh).astype(int)
    xs = x + (row % 2) * bw * bond
    col = np.floor(xs / bw).astype(int) % cols
    u, v = (xs % bw), (y % bh)
    d = np.minimum(np.minimum(u, bw - u), np.minimum(v, bh - v)) - joint / 2
    return smooth(0, 3.2, d), d, (row % rows) * cols + col


def per(ids, seed, spread=1.0):
    return (rng(seed).normal(size=ids.max() + 1).astype("f4") * spread)[ids]


def build():
    L = []
    # Streets -------------------------------------------------------------------------------
    col, nor = scan("asphalt_03", 3.0)
    col = np.array([.365, .36, .35]) * (1 + (col.mean(2) / col.mean() - 1) * .85)[..., None]  # weathered grey
    g1, g2, gid = cells(9000, 3)
    stone = smooth(8, 2, g1) * (per(gid, 4) > .35)
    col = mix(col, flat((.50, .485, .46)) * (1 + .22 * per(gid, 5))[..., None], stone * .33)
    L.append(finish("asphalt", col, stone * .6 + noise(.8, 6, 30, 400) * .16, .86 - .08 * stone, 3.0, .0022, .35))
    base = flat((.60, .585, .55))
    c = base * (1 + .05 * noise(1.5, 11, 1, 60) + .03 * noise(.4, 12, 60, 500))[..., None]
    pit = smooth(.985, 1.0, rng(13).random((N, N)).astype("f4"))
    L.append(finish("concrete", c, noise(1.0, 14, 8, 400) * .25 - blur(pit, 1.2) * 3, .82, 3.0, .0014))
    m, d, i = bricks(3, 3, 9, 21, 0, .3)
    c = flat((.585, .565, .52)) * (1 + .035 * per(i, 22) + .05 * noise(1.6, 23, 1, 50) + .035 * noise(.3, 24, 80, 500))[..., None]
    broom = noise(.2, 25, 60, 400, (.05, 1)) * .16
    stain = smooth(.4, 2.4, noise(1.8, 26, 1, 24))
    c = mix(c, c * [.80, .79, .77], stain * .55)
    c = mix(flat((.30, .28, .25)), c, m)
    L.append(finish("slab", c, m + broom * .3, .87, 3.6, .006))
    m, d, i = bricks(4, 8, 4, 31, .5, .25)
    tone = per(i, 32)
    grain = noise(.15, 33, 90, 500)
    c = mix(flat((.47, .445, .42)), flat((.585, .55, .51)), smooth(-1.6, 1.6, tone)) * (1 + .085 * grain + .045 * noise(1.4, 34, 1, 60))[..., None]
    c = mix(flat((.27, .255, .24)), c, m)
    L.append(finish("granite", c, m * .8 + grain * .035 + .05 * tone * m, .66 + .06 * grain, 2.4, .004))
    m, d, i = bricks(9, 18, 7, 41, .5, .8)
    tone = per(i, 42)
    c = mix(flat((.46, .27, .20)), flat((.62, .40, .30)), smooth(-1.8, 1.8, tone)) * (1 + .09 * noise(.7, 43, 8, 400))[..., None]
    c = mix(flat((.50, .45, .38)), c, m)
    L.append(finish("brickpave", c, m + .1 * noise(.7, 44, 20, 400) * m + .08 * tone * m, .82, 2.07, .006))
    col, nor = scan("grass_ground", 2.6)
    lum = col.mean(2)
    lum = (lum - lum.mean()) / lum.std()
    blade = noise(.35, 51, 60, 480, (1, .45)) * .6 + lum * .8
    c = mix(flat((.20, .275, .085)), flat((.455, .535, .235)), smooth(-1.9, 2.1, blade))
    c = mix(c, flat((.56, .53, .32)), smooth(1.1, 2.6, noise(.5, 52, 20, 300)) * .45)
    L.append(finish("lawn", c, blade * .35, .92, 2.6, .020, .75))
    c = mix(flat((.43, .385, .235)), flat((.60, .54, .35)), smooth(-2, 2, noise(.35, 55, 40, 480, (1, .4)) + lum * .5))
    c = mix(c, flat((.23, .27, .10)), smooth(.3, 1.7, noise(1.1, 56, 3, 120)) * .55)
    L.append(finish("drygrass", c, noise(.4, 57, 40, 480) * .3, .94, 2.6, .016, .6))
    # Bush floor: grey sand, bark strips, leaves and twigs.
    c = flat((.50, .455, .385)) * (1 + .07 * noise(1.2, 61, 2, 300))[..., None]
    h = noise(1.0, 62, 4, 200) * .2
    img = (c * 255).astype("u1").copy()
    hh = (np.zeros((N, N), "f4"))
    r = rng(63)
    for k in range(5200):
        x, y, a = r.random() * N, r.random() * N, r.random() * 6.283
        l, w = (r.uniform(16, 34), r.uniform(3, 6)) if k % 4 else (r.uniform(30, 90), r.uniform(1.5, 4))
        shade = r.uniform(.55, 1.15)
        t = [(.42, .30, .19), (.52, .40, .26), (.33, .25, .17), (.47, .42, .33), (.30, .31, .19)][r.integers(5)]
        tint = tuple(int(255 * min(1, v * shade)) for v in t)
        for ox in (-N, 0, N):
            for oz in (-N, 0, N):
                p = (x + ox, y + oz)
                if -60 < p[0] < N + 60 and -60 < p[1] < N + 60:
                    box = cv2.boxPoints((p, (l, w), np.degrees(a))) if k % 4 == 0 else cv2.ellipse2Poly((int(p[0]), int(p[1])), (int(l / 2), max(1, int(w / 2))), int(np.degrees(a)), 0, 360, 30)
                    cv2.fillPoly(img, [np.int32(box)], tint, cv2.LINE_AA)
                    cv2.fillPoly(hh, [np.int32(box)], float(.4 + .6 * r.random()))
    L.append(finish("litter", img.astype("f4") / 255, h + hh * .8, .95, 2.4, .012, .9))
    d1, d2, i = cells(1500, 71)
    chip = smooth(1, 5, d2 - d1)
    c = mix(flat((.10, .07, .045)), mix(flat((.27, .17, .10)), flat((.42, .29, .19)), smooth(-1.5, 1.5, per(i, 72))), chip)
    L.append(finish("mulch", c * (1 + .1 * noise(.4, 73, 40, 480))[..., None], chip * .8 + .3 * per(i, 74) * chip, .96, 1.6, .02, .9))
    c = flat((.80, .725, .585)) * (1 + .045 * noise(.9, 81, 2, 500) + .03 * noise(0, 82, 200, 512))[..., None]
    L.append(finish("sand", c, noise(1.5, 83, 2, 60) * .8 + noise(.6, 84, 60, 400) * .12, .93, 3.0, .010, .3))
    d1, d2, i = cells(2600, 91)
    peb = smooth(.5, 6, d2 - d1)
    c = mix(flat((.17, .155, .14)), mix(flat((.37, .345, .315)), flat((.60, .56, .50)), smooth(-1.6, 1.6, per(i, 92))), peb)
    L.append(finish("ballast", c, peb + .35 * per(i, 93) * peb, .92, 2.4, .022, .9))
    m, d, i = bricks(1, 16, 7, 101, .37, .5)
    grain = noise(.6, 102, 4, 480, (.03, 1))
    tone = per(i, 103)
    c = mix(flat((.42, .335, .25)), flat((.58, .485, .375)), smooth(-1.8, 1.8, tone + grain * .5)) * (1 + .07 * grain)[..., None]
    c = mix(flat((.06, .05, .04)), c, m)
    L.append(finish("timber", c, m + grain * .05, .80, 2.24, .008))
    # Walls ---------------------------------------------------------------------------------
    m, d, i = bricks(8, 22, 8, 111, .5, 1.0)
    tone = per(i, 112)
    c = mix(flat((.43, .235, .175)), flat((.655, .41, .305)), smooth(-1.9, 1.9, tone)) * (1 + .10 * noise(.7, 113, 8, 480))[..., None]
    c = mix(c, flat((.24, .15, .125)), smooth(1.2, 2.2, per(i, 114)) * .6)
    c = mix(flat((.64, .60, .53)) * (1 + .05 * noise(.6, 115, 20, 400))[..., None], c, m)
    L.append(finish("brick", c, m * .9 + .1 * noise(.6, 116, 20, 480) * m + .06 * tone * m, .88, 1.92, .008))
    m, d, i = bricks(8, 22, 8, 121, .5, 1.0)
    tone = per(i, 122)
    c = mix(flat((.66, .57, .42)), flat((.80, .715, .56)), smooth(-1.9, 1.9, tone)) * (1 + .07 * noise(.7, 123, 8, 480))[..., None]
    c = mix(flat((.70, .67, .60)), c, m)
    L.append(finish("creambrick", c, m * .9 + .1 * noise(.6, 124, 20, 480) * m, .88, 1.92, .008))
    m, d, i = bricks(3, 6, 9, 131, .5, 2.4)
    tone = per(i, 132)
    pock = smooth(1.25, 2.2, noise(.55, 133, 24, 400))
    c = mix(flat((.735, .665, .525)), flat((.86, .805, .68)), smooth(-1.8, 1.8, tone)) * (1 + .055 * noise(1.1, 134, 3, 400))[..., None]
    c = mix(c, c * [.72, .69, .64], pock * .8)
    c = mix(flat((.60, .545, .44)), c, m)
    L.append(finish("limestone", c, m * .8 + .20 * noise(1.0, 135, 4, 300) * m - pock * .45, .93, 2.0, .020, .7))
    c = flat((.86, .845, .81)) * (1 + .018 * noise(1.4, 141, 1, 40) + .022 * noise(.2, 142, 120, 500))[..., None]
    streak = smooth(.8, 2.6, noise(.9, 143, 3, 90, (1, .08)))
    c = mix(c, c * [.86, .845, .82], streak * .35)
    L.append(finish("render", c, noise(.2, 144, 90, 500) * .3, .86, 3.0, .0016, .2))
    m, d, i = bricks(3, 7, 5, 151, .5, .4)
    tone = per(i, 152)
    vein = noise(1.0, 153, 3, 300, (.5, 1))
    c = mix(flat((.63, .515, .36)), flat((.775, .665, .50)), smooth(-1.8, 1.8, tone + vein * .5)) * (1 + .045 * noise(.4, 154, 40, 480))[..., None]
    c = mix(flat((.42, .35, .26)), c, m)
    L.append(finish("ashlar", c, m * .8 + .07 * noise(.6, 155, 20, 400) * m, .84, 2.4, .009))
    c = flat((.70, .69, .665)) * (1 + .03 * noise(1.3, 161, 1, 60) + .02 * noise(.2, 162, 120, 500))[..., None]
    m, d, i = bricks(2, 2, 5, 163, 0, .15)
    hole = np.zeros((N, N), "f4")
    for a in (.25, .75):
        for b in (.12, .38, .62, .88):
            cv2.circle(hole, (int(b * N), int(a * N)), 7, 1., -1, cv2.LINE_AA)
    c = mix(c, flat((.36, .35, .33)), np.maximum(1 - m, hole) * .75)
    L.append(finish("precast", c, m + noise(.9, 164, 20, 400) * .06 - hole * .7, .80, 3.0, .006))
    y, x = np.mgrid[0:N, 0:N].astype("f4")
    wave = np.cos(x / N * 2 * np.pi * 16) * .5 + .5
    lap = smooth(6, 0, np.abs((y % (N / 1)) - 4))
    c = flat((.80, .805, .80)) * (1 + .02 * noise(1.5, 171, 1, 40))[..., None] * (.86 + .14 * wave)[..., None]
    L.append(finish("corrugated", c, wave - lap * .2, .46, 1.216, .017, .2))
    # Roofs ---------------------------------------------------------------------------------
    rows, cols = 7, 8
    v = (y / N * rows) % 1
    row = np.floor(y / N * rows).astype(int)
    u = (x / N * cols + (row % 2) * .5)
    cid = (row * cols + np.floor(u).astype(int) % cols)
    u = u % 1
    roll = np.exp(-((u - .22) / .13) ** 2) * .9 + np.exp(-((u - .74) / .13) ** 2) * .7
    step = v ** 1.2
    tone = per(cid, 181)
    c = mix(flat((.46, .215, .14)), flat((.66, .355, .235)), smooth(-1.7, 1.7, tone)) * (1 + .09 * noise(.9, 182, 4, 400))[..., None]
    moss = smooth(.9, 2.4, noise(1.0, 183, 4, 160))
    c = mix(c, flat((.25, .23, .18)), moss * .35)
    edge = smooth(.0, .05, v) * smooth(.0, .035, u) * smooth(1, .965, u)
    c = c * (.45 + .55 * edge)[..., None]
    L.append(finish("rooftile", c, step * .55 + roll * .5 + edge * .15, .84, 2.4, .034, .6))
    c = flat((.52, .515, .50)) * (1 + .075 * noise(1.7, 191, 1, 40) + .03 * noise(.3, 192, 60, 480))[..., None]
    pool = smooth(.5, 2.0, noise(2.0, 193, 1, 14))
    c = mix(c, c * [.68, .67, .66], pool * .6)
    m, d, i = bricks(2, 4, 4, 194, 0, .6)
    c = mix(c * .82, c, m)
    L.append(finish("roofing", c, m * .4 + noise(1.2, 195, 4, 300) * .15, .90, 6.0, .006))
    # Natural -------------------------------------------------------------------------------
    d1, d2, i = cells(60, 201)
    crag = noise(1.25, 202, 2, 400)
    c = mix(flat((.60, .53, .42)), flat((.80, .73, .60)), smooth(-1.6, 1.8, crag)) * (1 + .07 * noise(.6, 203, 20, 480))[..., None]
    c = mix(c, c * [.52, .49, .44], smooth(8, 0, d2 - d1) * .75)
    L.append(finish("rock", c, crag * .5 + smooth(0, 26, d2 - d1), .95, 5.0, .16, .8))
    c = mix(flat((.44, .245, .195)), flat((.56, .335, .275)), smooth(-1.6, 1.6, noise(.8, 211, 10, 480)))
    stone = smooth(8, 2, g1) * (per(gid, 214) > .6)
    c = mix(c, flat((.60, .47, .41)), stone * .4)
    L.append(finish("redpath", c, stone * .5 + noise(.8, 212, 30, 400) * .16, .90, 3.0, .002, .3))
    c = mix(flat((.60, .60, .595)), flat((.70, .70, .69)), smooth(-2, 2, noise(1.6, 221, 1, 30)))
    m, d, i = bricks(2, 3, 5, 222, 0, 0)
    c = mix(flat((.25, .25, .25)), c, m)
    L.append(finish("panel", c, m, .38, 3.0, .006, .3))
    # London Court --------------------------------------------------------------------------
    # Wire-cut bricks in four colours, laid at random, with dark joints.
    m, d, i = bricks(8, 26, 8, 231, .5, 1.2)
    pick, tone = rng(232).random(i.max() + 1)[i], per(i, 233)
    c = flat((.53, .325, .265))
    for at, dye in ((.38, (.62, .415, .315)), (.58, (.31, .24, .23)), (.82, (.71, .58, .42))):
        c = np.where((pick > at)[..., None], flat(dye), c)
    cut = noise(.35, 234, 60, 500, (1, .12))
    c = c * (1 + .09 * tone + .07 * cut + .06 * noise(.8, 235, 6, 300))[..., None]
    c = mix(flat((.36, .325, .30)) * (1 + .06 * noise(.6, 236, 20, 400))[..., None], c, m)
    L.append(finish("courtbrick", c, m * .85 + .16 * cut * m + .08 * tone * m, .84, 1.92, .010))
    # Stucco thrown on and drawn out sideways with the trowel.
    a, b = noise(1.6, 241, 4, 60, (1, .42)), noise(1.4, 242, 6, 80, (1, .6))
    ridge = blur(np.exp(-(a * 1.9) ** 2) * smooth(-.7, .7, b), 1.5)
    c = flat((.86, .845, .81)) * (1 + .020 * noise(1.4, 243, 1, 40) + .06 * (ridge - .3) + .02 * noise(.4, 246, 80, 500))[..., None]
    c = mix(c, c * [.84, .82, .78], smooth(.9, 2.6, noise(1.2, 244, 2, 60, (1, .3))) * .4)
    L.append(finish("roughcast", c, ridge + .07 * noise(.6, 245, 60, 480), .86, 2.4, .0068, .4))
    h = foliage()
    c = flat((.86, .845, .81)) * (.86 + .14 * smooth(.0, .55, h) + .015 * noise(1.0, 251, 4, 200))[..., None]
    L.append(finish("carving", c, h + .02 * noise(.8, 252, 20, 300), .80, 1.2, .030, .55))
    # Beams hewn with an adze, then painted.
    d1, d2, i = cells(420, 261)
    y, x = np.mgrid[0:N, 0:N].astype("f4")
    dish = blur(np.clip(d1 / 52, 0, 1) ** 2 + .30 * per(i, 262), 5)
    grain = noise(.7, 263, 6, 480, (.05, 1))
    c = flat((.80, .785, .77)) * (1 + .03 * per(i, 264) + .045 * grain)[..., None]
    L.append(finish("adzed", c, dish + .035 * grain, .60, 1.6, .0085, .45))
    return L


def foliage():
    """Height of a carved vine: scrolls that end in a flower, with lobed leaves along them."""
    mask = np.zeros((N, N), "u1")
    vein = np.zeros((N, N), "u1")
    rise = np.zeros((N, N), "f4")
    r = rng(271)
    shifts = [(a * N, b * N) for a in (-1, 0, 1) for b in (-1, 0, 1)]

    def fill(points, height):
        for s in shifts:
            q = np.rint((points + s) * 16).astype("i4")
            cv2.fillPoly(mask, [q], 255, cv2.LINE_AA, 4)
            t = np.zeros((N, N), "u1")
            cv2.fillPoly(t, [q], 1, cv2.LINE_8, 4)
            np.maximum(rise, t * height, rise)

    def line(points, w, target=mask, value=255):
        for s in shifts:
            cv2.polylines(target, [np.rint((points + s) * 16).astype("i4")], False, value, w, cv2.LINE_AA, 4)

    def leaf(at, way, size, height=.75):
        u = np.array([np.cos(way), np.sin(way)])
        v = np.array([-u[1], u[0]])
        t = np.linspace(0, np.pi, 40)
        lobes = 1 + .30 * np.cos(t * 7)
        side = np.sin(t) ** .8 * .42 * lobes
        along = (1 - np.cos(t)) / 2
        half = at + size * (along[:, None] * u + side[:, None] * v)
        other = at + size * (along[:, None] * u - side[:, None] * v)
        fill(np.vstack([half, other[::-1]]), height)
        line(np.array([at + u * size * .08, at + u * size * .9]), 4, vein)
        for k in (.3, .5, .7):
            for s in (-1, 1):
                line(np.array([at + u * size * (k - .12), at + u * size * (k + .06) + v * s * size * .24]), 3, vein)

    step = N / 4
    for j in range(4):
        for i in range(4):
            c = np.array([(i + .5) * step, (j + .5) * step]) + r.normal(0, 7, 2)
            turn = 1 if (i + j) % 2 else -1
            a0 = (i * 1.7 + j * 2.3) % (2 * np.pi)
            t = np.linspace(0, 2.1 * 2 * np.pi, 120)
            rad = step * (.64 - .50 * (t / t[-1]) ** .85)
            path = c + np.c_[np.cos(a0 + turn * t), np.sin(a0 + turn * t)] * rad[:, None]
            line(path, 13)
            for k in range(6, 86, 11):
                way = np.arctan2(*(path[k + 1] - path[k])[::-1]) + turn * (.95 if (k // 11) % 2 else -.85)
                leaf(path[k], way, step * (.30 - .0016 * k), .72 + .1 * r.random())
            for k in range(6):  # petals
                b = a0 + k * np.pi / 3
                e = np.linspace(0, 2 * np.pi, 22)
                p = np.c_[np.cos(e) * step * .078, np.sin(e) * step * .058]
                p = p @ np.array([[np.cos(b), np.sin(b)], [-np.sin(b), np.cos(b)]]) + c + step * .085 * np.array([np.cos(b), np.sin(b)])
                fill(p, .95)
                line(np.array([c, c + step * .15 * np.array([np.cos(b + np.pi / 6), np.sin(b + np.pi / 6)])]), 5, vein)
            e = np.linspace(0, 2 * np.pi, 22)
            fill(c + step * .042 * np.c_[np.cos(e), np.sin(e)], 1.25)
    big = np.tile(mask, (3, 3))
    d = cv2.distanceTransform((big > 127).astype("u1"), cv2.DIST_L2, 5)[N:2 * N, N:2 * N]
    puff = np.sqrt(np.clip(d / 13, 0, 1))
    cut = blur((np.tile(vein, (3, 3))[N:2 * N, N:2 * N] / 255).astype("f4"), 1.4)
    return blur((puff * np.maximum(rise, .62) * (1 - .45 * np.clip(cut * 1.6, 0, 1))).astype("f4"), 1.1)


if __name__ == "__main__":
    out = Path(sys.argv[1])
    layers = build()
    colour = np.vstack([c for _, _, c, _ in layers])
    detail = np.vstack([d for _, _, _, d in layers])
    save = lambda f, a, q: cv2.imwrite(str(out / f), np.rint(np.clip(a, 0, 1) * 255).astype("u1")[..., ::-1], [cv2.IMWRITE_JPEG_QUALITY, q, cv2.IMWRITE_JPEG_SAMPLING_FACTOR, 0x111111])
    save("surface-colour.jpg", colour, 90)
    save("surface-detail.jpg", detail, 92)
    info = [dict(name=n, metres=m, mean=[round(float(v), 4) for v in (c ** 2.2).mean((0, 1))], rough=round(float(d[..., 2].mean()), 3)) for n, m, c, d in layers]
    (out / "surfaces.json").write_text(json.dumps(info, indent=0))
    sheet = np.vstack([np.hstack([layers[k][2] if k < len(layers) else np.zeros((OUT, OUT, 3), "f4") for k in range(r, r + 6)]) for r in range(0, len(layers), 6)])
    cv2.imwrite("/tmp/surfaces.jpg", cv2.resize(sheet[..., ::-1] * 255, None, fx=.6, fy=.6, interpolation=cv2.INTER_AREA))
    print(len(layers), [i["name"] for i in info], [(out / f).stat().st_size for f in ("surface-colour.jpg", "surface-detail.jpg")])
