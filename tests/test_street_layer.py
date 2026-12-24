"""Offline checks on the street layer in streets/, the data behind the live aerial and street modes."""

import gzip
import io
import json
import re
import struct
from datetime import date, timedelta
from pathlib import Path

import numpy as np
import pytest
from PIL import Image

ROOT = Path(__file__).resolve().parents[1]
STREETS = ROOT / "streets"
KINDS = ["u1", "i1", "u2", "i2", "i4", "u4", "f4", "i8", "f8"]


def load(name):
    raw = gzip.decompress((STREETS / f"{name}.gz").read_bytes())
    assert raw[:4] == b"PSTR"
    out = {}
    for i in range(struct.unpack_from("<I", raw, 4)[0]):
        key, kind, rows, columns, at = struct.unpack_from("<12sIIII", raw, 8 + 28 * i)
        assert at % 8 == 0
        a = np.frombuffer(raw, "<" + KINDS[kind], rows * columns, at)
        out[key.rstrip(b"\0").decode()] = a.reshape(rows, columns)
    return out


def words(pack, name):
    raw, at = pack[name].tobytes(), pack[name + "at"].ravel()
    return [raw[a:b].decode() for a, b in zip(at, at[1:])]


@pytest.fixture(scope="module")
def network():
    return load("network")


@pytest.fixture(scope="module")
def buildings():
    return load("buildings")


@pytest.fixture(scope="module")
def timetable():
    return load("timetable")


def test_links_join_up(network):
    link, turn, points = network["link"], network["turn"], network["point"]
    assert len(link) > 8000 and len(turn) > 15000
    assert (link[:, 2] >= 1).all() and set(np.unique(link[:, 3])) <= set(range(10, 101))
    assert (link[:, 6] >= 0).all() and (link[:, 6] + link[:, 7] <= len(points)).all()
    twin = link[:, 8]
    for i in np.flatnonzero(twin >= 0):
        assert twin[twin[i]] == i  # each direction of a two-way street knows the other
    # A movement starts and ends on lanes that exist, at the junction both links share.
    a, b = link[turn[:, 0]], link[turn[:, 2]]
    assert (turn[:, 1] < a[:, 2]).all() and (turn[:, 3] < b[:, 2]).all()
    assert (a[:, 1] == b[:, 0]).all()
    assert np.isfinite(points).all()


def test_streets_have_names_that_people_know(network):
    names = set(words(network, "name"))
    for street in ("St Georges Terrace", "Hay Street", "Barrack Street", "Fraser Avenue", "Mends Street", "Mill Point Road"):
        assert street in names


def test_buildings_are_plausible(buildings):
    ids, size = buildings["id"].ravel(), buildings["size"]
    assert len(ids) == len(set(ids.tolist())) > 13000
    base, high, height, low = size.T
    assert (height >= 1.8).all() and height.max() < 245
    assert (high >= base - 0.01).all() and (low < height).all()
    ring = buildings["ring"].ravel()
    assert (ring >= 3).all() and ring.sum() == len(buildings["point"]) == len(buildings["flag"])
    assert buildings["meta"][:, 3].sum() == len(buildings["wing"])
    assert buildings["roofs"].sum() == len(buildings["roof"])


def test_landmarks_use_facades_that_exist(buildings):
    styles = re.findall(r'\.name = "(\w+)"', (ROOT / "src/street_styles.hpp").read_text())
    assert len(styles) == len(set(styles)) < 128  # the shader keeps seven bits for the facade
    chosen = json.loads((STREETS / "landmarks.json").read_text())["styles"]
    row = {int(i): m for i, m in zip(buildings["id"].ravel(), buildings["meta"])}
    size = {int(i): s for i, s in zip(buildings["id"].ravel(), buildings["size"])}
    for osm, want in chosen.items():
        meta = row[int(osm)]
        if "style" in want:
            assert styles[meta[6]] == want["style"]
        assert bool(meta[7] & 4) == want.get("custom", False)
        if "h" in want:
            assert size[int(osm)][2] == pytest.approx(want["h"], abs=0.01)
    # Every landmark that src/street_landmarks.hpp looks up is in the data.
    source = (ROOT / "src/street_landmarks.hpp").read_text()
    asked = {int(n) for n in re.findall(r"get\((\d{6,})\)|int64_t\((\d{6,})\)|int64_t \w+ = (\d{6,})", source) for n in n if n}
    assert len(asked) >= 14 and asked <= row.keys()
    drawn = {i for i, m in row.items() if m[7] & 4}
    assert drawn <= asked


def test_kings_park_stands_on_its_escarpment():
    ground = load("ground")
    x0, z0, _, _, _, cell, columns, rows = ground["frame"].ravel()
    # Heights are stored as differences along each row, in 128ths of a metre.
    height = np.cumsum(ground["height"].reshape(int(rows), int(columns)).astype("i4"), axis=1) / 128

    def at(x, z):
        return height[round((z - z0) / cell), round((x - x0) / cell)]

    memorial, avenue, road = at(-977, 93), at(-1037, -140), at(-862, -100)
    assert 50 < memorial < 62 and 54 < avenue < 68 and road < 8
    assert abs(at(-1000, 86) - at(-1050, 70)) < 3  # the lawn between the memorial and the flame is nearly level
    # No tree may stand on the grass avenues.
    x, z, r = ground["clearing"].T
    assert len(x) > 200 and (r > 4).all() and x.min() < -3000 and x.max() < -1200


def test_every_outline_of_a_building_is_kept(buildings):
    row = {int(i): k for k, i in enumerate(buildings["id"].ravel())}
    reservoir = [k for i, k in row.items() if i % 10**12 == 16029583]
    assert len(reservoir) == 3 and (buildings["size"][reservoir, 2] < 3).all()  # a covered tank, not a tower block


def test_timetable_covers_its_dates_and_routes(timetable):
    year, month, day, days = timetable["begin"].ravel()
    first = date(year, month, day)
    assert first == date(2026, 12, 15) and first + timedelta(days=int(days) - 1) == date(2027, 3, 15)
    trip, runs = timetable["trip"], timetable["runs"]
    bus = trip[trip[:, 5] == 0]
    on = runs[bus[:, 3]] > 0
    weekday = (date(2027, 2, 10) - first).days
    sunday = (date(2027, 2, 14) - first).days
    christmas = (date(2026, 12, 25) - first).days
    assert on[:, weekday].sum() > 9000 > on[:, sunday].sum() > 1500
    assert on[:, christmas].sum() < on[:, weekday].sum() / 2
    assert (np.diff(trip[:, 2]) >= 0).all()  # sorted by start, for the search in street_transit.hpp
    numbers = set(words(timetable, "number"))
    assert {"950", "910", "940", "935", "103"} <= numbers


def test_buses_drive_connected_streets(timetable, network):
    link = network["link"]
    joins = {(int(a), int(b)) for a, b in network["turn"][:, [0, 2]]}
    legs = timetable["leg"].ravel()
    assert legs.min() >= 0 and legs.max() < len(link)
    broken = total = 0
    for mode, first, count, *_ in timetable["path"]:
        if mode != 0:
            continue
        run = legs[first : first + count].tolist()
        total += len(run) - 1
        broken += sum(pair not in joins for pair in zip(run, run[1:]))
    assert total > 15000 and broken == 0


def test_tunnel_is_whole_and_wide_enough():
    tunnel = load("tunnel")
    for first, count in tunnel["bore"]:
        left, right, along = np.split(tunnel["row"][first : first + count], [3, 6], axis=1)
        width = np.linalg.norm((left - right)[:, :2], axis=1)
        assert 1600 < along[-1, 0] < 1660
        assert width.min() > 12 and width.max() < 20  # three or four lanes and a shoulder on both sides
        # No step in the walls. The road is steepest at the mouths.
        step, rise = np.diff(along[:, 0]), np.abs(np.diff(left[:, 2]))
        assert step.min() > 0 and step.max() < 7.5 and (rise / step).max() < 0.11


def test_tunnel_road_has_no_waves():
    tunnel = load("tunnel")
    for first, count in tunnel["bore"]:
        left, right, along = np.split(tunnel["row"][first : first + count], [3, 6], axis=1)
        way = along[:, 0]
        slope = np.diff((left[:, 2] + right[:, 2]) / 2) / np.diff(way)
        inside = (way[1:-1] > 25) & (way[1:-1] < way[-1] - 25)
        assert np.abs(np.diff(slope))[inside].max() < 0.009  # between two pieces of five metres


def test_blackletter_signs():
    pack = load("blackletter")
    codes = pack["codes"].ravel()
    # Capitals, small letters and four marks, at codes that no other sign uses.
    assert len(codes) == len(set(codes.tolist())) == 56
    assert all(1 <= c <= 30 or 128 <= c < 160 for c in codes)
    assert pack["cells"].shape == (56, 64 * 64) and (pack["cells"].max(1) == 255).all()
    assert (pack["advance"] > 5).all() and (pack["advance"] < 64).all()


def test_people_and_textures():
    people = load("people")
    assert people["vert"].shape[1] == 24 and len(people["clip"]) == 24
    unit = np.linalg.norm(people["quat"].astype(float), axis=1)
    assert np.allclose(unit / np.median(unit), 1, atol=0.01)
    # Every figure has its clothes at full size and six smaller pictures. Only loose hair and its outline may be missing.
    figures = len(people["woman"])
    sizes = {
        "cloth": [(2048, 2048)],
        "skin": [(1024, 1024), (2048, 2048), (1024, 512), (1024, 1024), (1024, 1024), (512, 512)],
    }
    for name, expected in sizes.items():
        pack = load(f"people-{name}")
        at, blob = pack["at"].ravel(), pack["jpeg"].tobytes()
        assert len(at) == figures * len(expected) + 1 and at[-1] == len(blob)
        for i, (a, b) in enumerate(zip(at, at[1:])):
            if a == b:
                assert name == "skin" and i % 6 in (3, 4)
                continue
            with Image.open(io.BytesIO(blob[a:b])) as image:
                assert image.size == expected[i % len(expected)]
    for name, layers in (("surface-colour", 28), ("surface-detail", 28), ("leaves-colour", 38), ("leaves-cut", 38)):
        with Image.open(STREETS / f"{name}.jpg") as image:
            assert image.size == (512, 512 * layers)


def test_photo_credits_are_complete():
    photos = json.loads((ROOT / "references/street-photos.json").read_text(encoding="utf-8"))
    rows = [row for group in photos.values() for row in group]
    assert len(rows) > 400
    for title, author, licence, page in rows:
        assert title and author and licence
        assert page.startswith("https://commons.wikimedia.org/wiki/File:")


def test_app_says_where_the_bus_times_come_from():
    # A condition of using the timetable data.
    for path in ("src/launcher.mm", "src/motor_hud.hpp", "README.md", "CREDITS.md", "streets/README.md"):
        text = (ROOT / path).read_text(encoding="utf-8")
        assert "www.transperth.wa.gov.au" in text and "free" in text
