#pragma once
#include "street_pack.hpp"

namespace street {
// Terrain, paving, kerbs and land cover for the street-level region (streets/ground.gz).
//
// The baked scene keeps roads 85 mm above the terrain mesh, which itself sits 90 mm above this grid.
// Roads here meet that level, and paving stands a kerb higher.
struct Ground {
    enum Surface { Land, Road, Steps, Mall, Paver, Red, Tarmac, Cast, Gravel };
    enum Cover {
        Void, Paving, Yard, Grass, Dry, Bush, Bed, Beach, Lot, Rail, Deck, Court, Dirt, Stone, Stones, Pool,
        OnPath = 32, OnRoad = 64
    };
    static constexpr float roadLift = .175f;
    float x0 = 0, z0 = 0, x1 = 0, z1 = 0, tile = 256;
    int columns = 0, rows = 0, coverWidth = 0, coverHeight = 0;
    std::vector<float> height;
    std::vector<uint8_t> lift, cover;

    explicit Ground(const Pack &pack) {
        auto f = pack.get<float>("frame");
        x0 = f.data[0]; z0 = f.data[1]; x1 = f.data[2]; z1 = f.data[3]; tile = f.data[4];
        columns = int(f.data[6]); rows = int(f.data[7]);
        auto d = pack.get<int16_t>("height");
        auto l = pack.get<uint8_t>("lift");
        auto c = pack.get<uint8_t>("cover");
        height.resize(size_t(columns) * rows);
        for (int j = 0; j < rows; ++j) {
            int sum = 0;
            for (int i = 0; i < columns; ++i) {
                sum += d[j][i];
                height[size_t(j) * columns + i] = sum / 128.f;
            }
        }
        lift.assign(l.data, l.data + l.size());
        cover.assign(c.data, c.data + c.size());
        coverWidth = int(c.columns);
        coverHeight = int(c.rows);
    }
    bool inside(float x, float z, float margin = 0) const {
        return x > x0 + margin && x < x1 - margin && z > z0 + margin && z < z1 - margin;
    }
    template <class F> float blend(float x, float z, F at) const {
        float u = std::clamp((x - x0) / 4, 0.f, columns - 1.001f), v = std::clamp((z - z0) / 4, 0.f, rows - 1.001f);
        int i = int(u), j = int(v);
        u -= i; v -= j;
        size_t k = size_t(j) * columns + i;
        return (at(k) * (1 - u) + at(k + 1) * u) * (1 - v) + (at(k + columns) * (1 - u) + at(k + columns + 1) * u) * v;
    }
    float base(float x, float z) const { return blend(x, z, [&](size_t k) { return height[k]; }); }
    float road(float x, float z) const { return base(x, z) + roadLift; }
    float paving(float x, float z) const {
        return blend(x, z, [&](size_t k) { return height[k] + lift[k] * .002f; });
    }
    V normal(float x, float z) const {
        float dx = (base(x + 3, z) - base(x - 3, z)) / 6, dz = (base(x, z + 3) - base(x, z - 3)) / 6;
        return simd_normalize(V{-dx, 1, -dz});
    }
    int coverAt(float x, float z) const {
        int i = int(floorf(x - x0)), j = int(floorf(z - z0));
        return i < 0 || j < 0 || i >= coverWidth || j >= coverHeight ? 0 : cover[size_t(j) * coverWidth + i];
    }
    bool onRoad(float x, float z) const { return coverAt(x, z) & OnRoad; }
    // The level a foot or a tyre finds, away from bridges.
    float surface(float x, float z) const {
        int c = coverAt(x, z);
        return c & OnRoad ? road(x, z) : paving(x, z) + (c & OnPath ? .015f : 0.f);
    }

    // Triangles for the renderer, tile by tile so that culling blocks stay compact.
    void build(const Pack &pack, Mesh &out) const {
        auto mesh = pack.get<int32_t>("mesh");
        auto xz = pack.get<uint16_t>("xz"), idx = pack.get<uint16_t>("idx"), line = pack.get<uint16_t>("line");
        auto turn = pack.get<uint8_t>("turn");
        auto run = pack.get<int32_t>("run");
        out.reserve(out.size() + idx.rows * 3);
        std::vector<Vert> v;
        size_t r = 0;
        for (size_t m = 0; m < mesh.rows; ++m) {
            const int32_t *q = mesh[m];
            float ox = x0 + q[0] * tile, oz = z0 + q[1] * tile;
            int kind = q[2];
            v.clear();
            for (int i = 0; i < q[4]; ++i) {
                float x = ox + xz[q[3] + i][0] * .01f, z = oz + xz[q[3] + i][1] * .01f;
                V n = normal(x, z);
                float y = kind == Road ? road(x, z) : paving(x, z) + (kind == Land ? 0 : .015f);
                v.push_back({x, y, z, float(Earth), n.x, n.y, n.z, float(kind), x, z});
            }
            for (int t = 0; t < q[6]; ++t) {
                const uint16_t *k = idx[q[5] + t];
                Vert a[3] = {v[k[0]], v[k[1]], v[k[2]]};
                for (auto &p : a) {
                    p.param = float(kind + 16 * turn.data[q[5] + t]);
                    out.push_back(p);
                }
            }
            bool last = m + 1 == mesh.rows || mesh[m + 1][0] != q[0] || mesh[m + 1][1] != q[1];
            if (last)
                for (; r < run.rows && run[r][0] == q[0] && run[r][1] == q[1]; ++r)
                    edge(out, line, run[r], ox, oz);
        }
    }

  private:
    // Kerbs, soft shoulders, beaches and the slopes from driveways up into car parks: a cross-section swept along the
    // boundary of the road or river.
    void edge(Mesh &out, const Pack::Array<uint16_t> &line, const int32_t *run, float ox, float oz) const {
        struct Row { float across, up; bool atRoad; };
        static const std::vector<Row> profile[] = {
            {{0, -.06f, true}, {.006f, -.022f, false}, {.026f, 0, false}, {.15f, .017f, false}},
            {{-.05f, -.02f, true}, {.75f, .02f, false}},
            {},
            {{-7, -2, true}, {-2.2f, -.95f, true}, {.5f, .02f, false}},
            {},
            {{-1.5f, .004f, true}, {.03f, .004f, false}}};
        const auto &rows = profile[run[2]];
        if (rows.empty() || run[4] < 2)
            return;
        std::vector<P> p;
        for (int i = 0; i < run[4]; ++i) {
            const uint16_t *q = line[run[3] + i];
            P c{ox + q[0] * .01f, oz + q[1] * .01f};
            if (p.empty() || simd_distance(p.back(), c) > .02f)
                p.push_back(c);
        }
        if (p.size() < 2)
            return;
        bool closed = simd_distance(p.front(), p.back()) < .05f;
        // Far suburbs only need the face of the kerb.
        bool fine = simd_length(p[0] - P{100, -300}) < 1500 || simd_length(p[0] - P{-250, 1400}) < 900;
        size_t count = p.size(), last = run[2] == 0 && !fine ? 2 : rows.size() - 1;
        std::vector<P> side(count);
        std::vector<float> at(count, 0);
        for (size_t i = 0; i < count; ++i) {
            P a{0, 0}, b{0, 0};
            bool before = i > 0 || closed, after = i + 1 < count || closed;
            if (before) a = simd_normalize(p[i] - p[i ? i - 1 : count - 2]);
            if (after) b = simd_normalize(p[i + 1 < count ? i + 1 : 1] - p[i]);
            P t = simd_length(a + b) > 1e-4f ? simd_normalize(a + b) : before ? a : b;
            float c = before && after ? std::max(.4f, simd_dot(t, a)) : 1.f;
            side[i] = P{t.y, -t.x} / c;
            if (i) at[i] = at[i - 1] + simd_distance(p[i], p[i - 1]);
        }
        for (size_t i = 0; i + 1 < count; ++i) {
            for (size_t k = 0; k < last; ++k) {
                auto corner = [&](size_t j, const Row &row, float w) -> Vert {
                    P q = p[j] + side[j] * row.across;
                    float y = (row.atRoad ? road(p[j].x, p[j].y) : paving(p[j].x, p[j].y)) + row.up;
                    if (run[2] == 5) return {q.x, y, q.y, float(Earth), 0, 1, 0, float(Road), q.x, q.y}; // asphalt
                    return {q.x, y, q.y, float(Kerb), 0, 1, 0, float(run[2] * 4 + k), at[j], w};
                };
                size_t to = last == 2 && k == 1 && !fine ? rows.size() - 2 : k + 1;
                Vert a = corner(i, rows[k], 0), b = corner(i + 1, rows[k], 0);
                float w = simd_length(V{rows[to].across - rows[k].across, .14f * (k == 0), 0});
                Vert c = corner(i + 1, rows[to], w), d = corner(i, rows[to], w);
                V n = simd_cross(V{c.x - a.x, c.y - a.y, c.z - a.z}, V{d.x - b.x, d.y - b.y, d.z - b.z});
                if (simd_length(n) < 1e-9f)
                    continue;
                n = simd_normalize(n);
                if (n.y < -.2f || simd_dot(n, V{side[i].x, 0, side[i].y}) > .3f)
                    n = -n;
                for (Vert q : {a, b, c, a, c, d}) {
                    q.nx = n.x; q.ny = n.y; q.nz = n.z;
                    out.push_back(q);
                }
            }
        }
    }
};
} // namespace street
