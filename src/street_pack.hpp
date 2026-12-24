#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <map>
#include <simd/simd.h>
#include <stdexcept>
#include <string>
#include <vector>
#include <zlib.h>

// Named arrays written by streets/pack.py, and the vertex layout the renderer expects.
namespace street {
using V = simd_float3;
using P = simd_float2;
constexpr float pi = 3.14159265f;

struct Pack {
    template <class T> struct Array {
        const T *data = nullptr;
        size_t rows = 0, columns = 0;
        const T *operator[](size_t i) const { return data + i * columns; }
        size_t size() const { return rows * columns; }
    };
    std::vector<uint8_t> bytes;
    struct Entry {
        uint32_t type, rows, columns, at;
    };
    std::map<std::string, Entry> entries;

    explicit Pack(const std::string &path) {
        gzFile f = gzopen(path.c_str(), "rb");
        if (!f)
            throw std::runtime_error("Cannot open " + path);
        size_t used = 0;
        bytes.resize(1 << 22);
        for (;;) {
            if (used == bytes.size())
                bytes.resize(bytes.size() * 2);
            int n = gzread(f, bytes.data() + used, unsigned(std::min<size_t>(bytes.size() - used, 1 << 30)));
            if (n <= 0)
                break;
            used += size_t(n);
        }
        bool whole = gzeof(f);
        gzclose(f);
        bytes.resize(used);
        if (!whole || used < 8 || memcmp(bytes.data(), "PSTR", 4))
            throw std::runtime_error("Damaged street data: " + path);
        uint32_t count;
        memcpy(&count, bytes.data() + 4, 4);
        for (uint32_t i = 0; i < count; ++i) {
            char name[13]{};
            const uint8_t *p = bytes.data() + 8 + 28 * i;
            memcpy(name, p, 12);
            Entry e;
            memcpy(&e, p + 12, 16);
            constexpr size_t width[] = {1, 1, 2, 2, 4, 4, 4, 8, 8};
            if (e.type > 8 || size_t(e.at) + size_t(e.rows) * e.columns * width[e.type] > used)
                throw std::runtime_error("Damaged street data: " + path);
            entries[name] = e;
        }
    }
    template <class T> Array<T> get(const char *name) const {
        auto it = entries.find(name);
        constexpr uint32_t type = std::is_same_v<T, uint8_t>    ? 0
                                  : std::is_same_v<T, int8_t>   ? 1
                                  : std::is_same_v<T, uint16_t> ? 2
                                  : std::is_same_v<T, int16_t>  ? 3
                                  : std::is_same_v<T, int32_t>  ? 4
                                  : std::is_same_v<T, uint32_t> ? 5
                                  : std::is_same_v<T, float>    ? 6
                                  : std::is_same_v<T, int64_t>  ? 7
                                                                : 8;
        if (it == entries.end() || it->second.type != type)
            throw std::runtime_error(std::string("Missing street data: ") + name);
        return {reinterpret_cast<const T *>(bytes.data() + it->second.at), it->second.rows, it->second.columns};
    }
    bool has(const char *name) const { return entries.count(name); }
    // One string out of a blob and its offsets.
    std::string text(const char *blob, const char *offsets, size_t i) const {
        auto b = get<uint8_t>(blob);
        auto at = get<int32_t>(offsets);
        return std::string(reinterpret_cast<const char *>(b.data) + at.data[i], size_t(at.data[i + 1] - at.data[i]));
    }
};

// The renderer's 64-byte vertex (FORMAT.md). Kinds from 50 are the street materials in street.metal.
struct Vert {
    float x, y, z, kind, nx, ny, nz, param, u = 0, v = 0, vx = 0, vz = 0, r = 1, g = 1, b = 1, aux = 0;
};
static_assert(sizeof(Vert) == 64);
using Mesh = std::vector<Vert>;

enum Kind { Wall = 50, Solid = 51, Earth = 52, Kerb = 53, Paint = 54, Leaf = 55, Lens = 56, Text = 57, Glazed = 58 };
enum Layer {
    Asphalt, Concrete, Slab, Granite, BrickPave, Lawn, DryGrass, Litter, Mulch, Sand, Ballast, Timber,
    Brick, CreamBrick, Limestone, Render, Ashlar, Precast, Corrugated, RoofTile, Roofing, Rock, RedPath, Panel,
    CourtBrick, Roughcast, Carving, Adzed, // London Court
    Bare = 31
};
enum Finish { Matte, Satin, Metal, Chrome, GlassFinish, Lamp, LeafFinish, WaterFinish, Screen, Leaded = 14, Awning, Shown, Rubber };
inline float code(int layer, int finish) { return float(layer + 32 * finish); }

// Half precision floats, which every GPU can filter. Not all can filter 32-bit ones.
inline std::vector<uint16_t> halves(const float *v, size_t count) {
    std::vector<uint16_t> out(count);
    for (size_t i = 0; i < count; ++i) {
        uint32_t b;
        memcpy(&b, v + i, 4);
        uint32_t sign = b >> 16 & 0x8000, m = b & 0x7fffff;
        int e = int(b >> 23 & 255) - 112;
        out[i] = uint16_t(e <= 0 ? sign : e >= 31 ? sign | 0x7bff : std::min(sign | 0x7bffu, (sign | uint32_t(e) << 10 | m >> 13) + (m >> 12 & 1)));
    }
    return out;
}
inline float smooth01(float t) {
    t = std::clamp(t, 0.f, 1.f);
    return t * t * (3 - 2 * t);
}
inline uint32_t mix32(uint32_t h) {
    h ^= h >> 16;
    h *= 0x7feb352du;
    h ^= h >> 15;
    h *= 0x846ca68bu;
    return h ^ (h >> 16);
}
// Repeatable random numbers from a seed.
struct Dice {
    uint32_t s;
    explicit Dice(uint32_t seed) : s(mix32(seed * 2654435761u + 97u)) {}
    float operator()() { return float((s = mix32(s + 0x9e3779b9u)) >> 8) / 16777216.f; }
    float range(float a, float b) { return a + (b - a) * (*this)(); }
    int below(int n) { return std::min(n - 1, int((*this)() * n)); }
};

// Build painted solids in a local frame: +x along, +y up, +z to the right of +x seen from above.
struct Builder {
    Mesh &out;
    V origin{0, 0, 0}, ex{1, 0, 0}, ez{0, 0, 1}, colour{1, 1, 1};
    float param = code(Bare, Matte), kind = Solid, aux = 0;
    explicit Builder(Mesh &mesh) : out(mesh) {}
    Builder &frame(V o, float angle = 0) {
        origin = o;
        ex = V{cosf(angle), 0, sinf(angle)};
        ez = V{-sinf(angle), 0, cosf(angle)};
        return *this;
    }
    // Local +x follows a direction on the ground.
    Builder &along(V o, P d) {
        origin = o;
        ex = V{d.x, 0, d.y};
        ez = V{-d.y, 0, d.x};
        return *this;
    }
    Builder &paint(V c, int finish = Matte, int layer = Bare) {
        colour = c;
        param = code(layer, finish);
        kind = Solid;
        aux = 0;
        return *this;
    }
    V world(V p) const { return origin + ex * p.x + ez * p.z + V{0, p.y, 0}; }
    V turn(V n) const { return ex * n.x + ez * n.z + V{0, n.y, 0}; }
    void vertex(V p, V n, float u, float v) {
        V q = world(p), m = turn(n);
        out.push_back({q.x, q.y, q.z, kind, m.x, m.y, m.z, param, u, v, 0, 0, colour.x, colour.y, colour.z, aux});
    }
    void triangle(V a, V b, V c, P ta, P tb, P tc) {
        V n = simd_cross(b - a, c - a);
        float l = simd_length(n);
        if (l < 1e-9f)
            return;
        n /= l;
        vertex(a, n, ta.x, ta.y);
        vertex(b, n, tb.x, tb.y);
        vertex(c, n, tc.x, tc.y);
    }
    // Corners in order, counter-clockwise seen from the front.
    void quad(V a, V b, V c, V d, float u0 = 0, float v0 = 0) {
        V n = simd_cross(c - a, d - b);
        float l = simd_length(n);
        if (l < 1e-9f)
            return;
        n /= l;
        float w = simd_length(b - a), h = simd_length(d - a);
        vertex(a, n, u0, v0);
        vertex(b, n, u0 + w, v0);
        vertex(c, n, u0 + w, v0 + h);
        vertex(a, n, u0, v0);
        vertex(c, n, u0 + w, v0 + h);
        vertex(d, n, u0, v0 + h);
    }
    // Centre x and z, bottom y, full sizes. skip names faces to leave out: n s e w t b.
    void box(float x, float y, float z, float w, float h, float d, const char *skip = "") {
        float x0 = x - w / 2, x1 = x + w / 2, y1 = y + h, z0 = z - d / 2, z1 = z + d / 2;
        auto use = [&](char f) { return !strchr(skip, f); };
        if (use('s')) quad({x0, y, z1}, {x1, y, z1}, {x1, y1, z1}, {x0, y1, z1});
        if (use('n')) quad({x1, y, z0}, {x0, y, z0}, {x0, y1, z0}, {x1, y1, z0});
        if (use('e')) quad({x1, y, z1}, {x1, y, z0}, {x1, y1, z0}, {x1, y1, z1});
        if (use('w')) quad({x0, y, z0}, {x0, y, z1}, {x0, y1, z1}, {x0, y1, z0});
        if (use('t')) quad({x0, y1, z1}, {x1, y1, z1}, {x1, y1, z0}, {x0, y1, z0});
        if (use('b')) quad({x0, y, z0}, {x1, y, z0}, {x1, y, z1}, {x0, y, z1});
    }
    // A tube between two points, smooth around its axis.
    void tube(V a, V b, float r0, float r1, int sides = 8, bool caps = false) {
        V d = b - a;
        float L = simd_length(d);
        if (L < 1e-5f)
            return;
        d /= L;
        V u = simd_normalize(simd_cross(d, fabsf(d.y) > .95f ? V{1, 0, 0} : V{0, 1, 0})), v = simd_cross(d, u);
        auto ring = [&](int i) { float t = i * 2 * pi / sides; return u * cosf(t) + v * sinf(t); };
        for (int i = 0; i < sides; ++i) {
            V n = ring(i), m = ring(i + 1);
            float t0 = 2 * pi * r0 * i / sides, t1 = 2 * pi * r0 * (i + 1) / sides;
            V p0 = a + n * r0, p1 = a + m * r0, q0 = b + n * r1, q1 = b + m * r1;
            vertex(p0, n, t0, 0); vertex(q1, m, t1, L); vertex(p1, m, t1, 0);
            vertex(p0, n, t0, 0); vertex(q0, n, t0, L); vertex(q1, m, t1, L);
            if (caps && r1 > .004f) { vertex(b, d, 0, 0); vertex(q1, d, r1, 0); vertex(q0, d, 0, r1); }
            if (caps && r0 > .004f) { vertex(a, -d, 0, 0); vertex(p0, -d, r0, 0); vertex(p1, -d, 0, r0); }
        }
    }
    // A surface of revolution about a vertical axis through (x, z). rows are {radius, height}.
    void lathe(float x, float z, const std::vector<P> &rows, int sides = 14) {
        for (size_t j = 0; j + 1 < rows.size(); ++j) {
            P p = rows[j], q = rows[j + 1];
            float l = std::max(1e-5f, simd_length(q - p)), ny = -(q.x - p.x) / l, nr = (q.y - p.y) / l;
            for (int i = 0; i < sides; ++i) {
                float a = i * 2 * pi / sides, b = (i + 1) * 2 * pi / sides;
                V n0{cosf(a) * nr, ny, sinf(a) * nr}, n1{cosf(b) * nr, ny, sinf(b) * nr};
                V p0{x + cosf(a) * p.x, p.y, z + sinf(a) * p.x}, p1{x + cosf(b) * p.x, p.y, z + sinf(b) * p.x};
                V q0{x + cosf(a) * q.x, q.y, z + sinf(a) * q.x}, q1{x + cosf(b) * q.x, q.y, z + sinf(b) * q.x};
                float ua = a * p.x, ub = b * p.x;
                if (p.x > 1e-4f) { vertex(p0, n0, ua, 0); vertex(q1, n1, ub, l); vertex(p1, n1, ub, 0); }
                if (q.x > 1e-4f) { vertex(p0, n0, ua, 0); vertex(q0, n0, ua, l); vertex(q1, n1, ub, l); }
            }
        }
    }
};
} // namespace street
