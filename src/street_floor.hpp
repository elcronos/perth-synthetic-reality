#pragma once
#include "street_pack.hpp"
#include <iterator>
#include <unordered_map>

namespace street {
// Exact heights of everything that can be stood or driven on, bridges and all. Tyres, feet and paint
// read the same triangles the renderer draws, so nothing floats or sinks.
class Floor {
    struct Face { float x, z, ux, uz, vx, vz, y, dy, dz; bool road; };
    std::vector<Face> faces;
    std::vector<uint32_t> start, items;
    std::unordered_map<uint32_t, std::vector<uint32_t>> late; // faces added since the index was built, by cell
    std::vector<uint32_t> patched, fresh;           // cells that got such faces so far and at the last count, in order
    static constexpr float cell = 4;
    float x0 = 0, z0 = 0;
    int columns = 0, rows = 0;

    bool enter(const Vert *t) {
        float ax = t[1].x - t[0].x, az = t[1].z - t[0].z, bx = t[2].x - t[0].x, bz = t[2].z - t[0].z, d = ax * bz - az * bx;
        if (fabsf(d) < 1e-6f) return false;
        V n = simd_normalize(simd_cross(V{ax, t[1].y - t[0].y, az}, V{bx, t[2].y - t[0].y, bz}));
        if (fabsf(n.y) < .35f) return false;
        float k = 1 / d;
        faces.push_back({t[0].x, t[0].z, bz * k, -bx * k, -az * k, ax * k, t[0].y, t[1].y - t[0].y, t[2].y - t[0].y, road(*t)});
        return true;
    }
    template <class Each> void cells(const Face &f, Each fn) const {
        // Recover the corners from the inverse to bound the face.
        float d = f.ux * f.vz - f.uz * f.vx, ax = f.vz / d, az = -f.vx / d, bx = -f.uz / d, bz = f.ux / d;
        float lx = std::min({0.f, ax, bx}) + f.x, hx = std::max({0.f, ax, bx}) + f.x;
        float lz = std::min({0.f, az, bz}) + f.z, hz = std::max({0.f, az, bz}) + f.z;
        int i0 = std::max(0, int(floorf((lx - x0) / cell))), i1 = std::min(columns - 1, int(floorf((hx - x0) / cell)));
        int j0 = std::max(0, int(floorf((lz - z0) / cell))), j1 = std::min(rows - 1, int(floorf((hz - z0) / cell)));
        for (int j = j0; j <= j1; ++j)
            for (int i = i0; i <= i1; ++i) fn(size_t(j) * columns + i);
    }
    void index() {
        // Count, then fill, one list per cell.
        start.assign(size_t(columns) * rows + 1, 0);
        for (auto &f : faces) cells(f, [&](size_t c) { ++start[c + 1]; });
        for (size_t i = 1; i < start.size(); ++i) start[i] += start[i - 1];
        items.resize(start.back());
        auto at = start;
        for (size_t k = 0; k < faces.size(); ++k) cells(faces[k], [&](size_t c) { items[at[c]++] = uint32_t(k); });
    }

  public:
    struct Hit { float y; V normal; bool found, road = false; };
    Floor() = default;
    // Asphalt for vehicles: in the streets and on their bridges, in the foreshore strip and on the baked bridges.
    static bool road(const Vert &v) {
        const int kind = int(v.kind + .5f);
        return (kind == Earth && int(v.param + .5f) % 16 == 1) || kind == 17 || (kind == 8 && v.r < .45f);
    }
    static bool walkable(int kind) {
        switch (kind) {
        case 5: case 8: case 15: case 16: case 17: case 23: case 26: case 27: case 31: case 34: case 38:
        case Earth: case Kerb: return true;
        }
        return false;
    }
    template <class Use> void build(const Vert *v, size_t count, float west, float north, float east, float south, Use use) {
        x0 = west; z0 = north;
        columns = int(ceilf((east - west) / cell)); rows = int(ceilf((south - north) / cell));
        faces.clear();
        late.clear();
        patched.clear();
        fresh.clear();
        for (size_t i = 0; i + 2 < count; i += 3) {
            const Vert *t = v + i;
            if (t[0].x >= west - 40 && t[0].x <= east + 40 && t[0].z >= north - 40 && t[0].z <= south + 40 && use(t)) enter(t);
        }
        index();
    }
    size_t size() const { return faces.size(); }
    // More surfaces, known at once. Call `settle` after the last of them.
    void add(const Vert *v, size_t count) {
        for (size_t i = 0; i + 2 < count; i += 3)
            if (walkable(int(v[i].kind + .5f)) && enter(v + i)) cells(faces.back(), [&](size_t c) { late[uint32_t(c)].push_back(uint32_t(faces.size() - 1)); });
    }
    void settle() {
        fresh.clear();
        for (auto &c : late) fresh.push_back(c.first);
        std::sort(fresh.begin(), fresh.end());
        std::vector<uint32_t> both;
        std::set_union(patched.begin(), patched.end(), fresh.begin(), fresh.end(), std::back_inserter(both));
        patched = std::move(both);
        late.clear();
        index();
    }
    // True near a surface that was added after the first ones, or just before the last call of `settle`.
    bool covered(float x, float z, bool lately = false) const {
        const auto &list = lately ? fresh : patched;
        int i = int(floorf((x - x0) / cell)), j = int(floorf((z - z0) / cell));
        return i >= 0 && j >= 0 && i < columns && j < rows && std::binary_search(list.begin(), list.end(), uint32_t(size_t(j) * columns + i));
    }
    // The highest surface no more than `step` above `from`.
    Hit under(float x, float z, float from, float step = .6f) const {
        Hit h{-1e9f, {0, 1, 0}, false};
        int i = int(floorf((x - x0) / cell)), j = int(floorf((z - z0) / cell));
        if (i < 0 || j < 0 || i >= columns || j >= rows) return h;
        size_t c = size_t(j) * columns + i;
        const Face *best = nullptr;
        auto test = [&](const Face &f) {
            float dx = x - f.x, dz = z - f.z, u = dx * f.ux + dz * f.uz, v = dx * f.vx + dz * f.vz;
            if (u < -1e-4f || v < -1e-4f || u + v > 1.0001f) return;
            float y = f.y + u * f.dy + v * f.dz;
            if (y > h.y && y <= from + step) { h.y = y; best = &f; }
        };
        for (uint32_t k = start[c]; k < start[c + 1]; ++k) test(faces[items[k]]);
        if (!late.empty())
            if (auto more = late.find(uint32_t(c)); more != late.end()) for (uint32_t k : more->second) test(faces[k]);
        if (best) {
            h.found = true;
            h.road = best->road;
            float gx = best->ux * best->dy + best->vx * best->dz, gz = best->uz * best->dy + best->vz * best->dz;
            h.normal = simd_normalize(V{-gx, 1, -gz});
        }
        return h;
    }
    // The highest surface that is no further than `reach` from a height.
    Hit about(float x, float z, float y, float reach) const {
        Hit h = under(x, z, y + reach, 0);
        if (h.y < y - reach) h.found = false;
        return h;
    }
    // The surface nearest to a height, no further from it than `reach`.
    Hit near(float x, float z, float y, float reach) const {
        Hit best{y, {0, 1, 0}, false};
        for (float top = y + reach; top > y - reach;) {
            Hit h = under(x, z, top, 0);
            if (!h.found || h.y < y - reach || (best.found && fabsf(h.y - y) > fabsf(best.y - y))) break;
            best = h;
            top = h.y - .01f;
        }
        return best;
    }
    float height(float x, float z, float from) const {
        Hit h = under(x, z, from);
        return h.found ? h.y : from;
    }
};

// Upright obstacles: walls as line segments, trunks and posts as circles, each with a height range.
class Obstacles {
  public:
    struct Wall { P a, b; float low, high; };
    struct Post { P at; float radius, low, high; int kind; }; // kind 0 fixed, 1 breaks away
    std::vector<Wall> walls;
    std::vector<Post> posts;
    // The vertices that draw each breakable post, by mesh: 1 marks, 2 fine.
    struct Piece { int post, sheet; size_t first, count; };
    std::vector<Piece> pieces;

    void finish(float west, float north, float east, float south) {
        x0 = west; z0 = north;
        columns = int(ceilf((east - west) / cell)); rows = int(ceilf((south - north) / cell));
        wallCells.assign(size_t(columns) * rows, {});
        postCells.assign(size_t(columns) * rows, {});
        for (size_t k = 0; k < walls.size(); ++k) enter(int(k));
        for (size_t k = 0; k < posts.size(); ++k) insert(int(k));
    }
    void addWall(Wall w) {
        walls.push_back(w);
        if (columns) enter(int(walls.size() - 1));
    }
    int addPost(Post p) {
        posts.push_back(p);
        if (columns) insert(int(posts.size() - 1));
        return int(posts.size() - 1);
    }
    template <class W, class Q> void near(P at, float reach, W wall, Q post) const {
        // Report each item once per query.
        static thread_local std::vector<int> seen;
        seen.clear();
        visit(at.x - reach, at.y - reach, at.x + reach, at.y + reach, [&](size_t c, P, P) {
            for (int k : wallCells[c])
                if (std::find(seen.begin(), seen.end(), k) == seen.end()) { seen.push_back(k); wall(walls[size_t(k)], k); }
            for (int k : postCells[c]) post(posts[size_t(k)], k);
        });
    }
    // First wall along a ray over the ground, as a distance. Used by cameras and by people looking ahead.
    float ray(P from, P dir, float most, float y) const {
        float best = most;
        P to = from + dir * most;
        visit(std::min(from.x, to.x), std::min(from.y, to.y), std::max(from.x, to.x), std::max(from.y, to.y), [&](size_t c, P lo, P hi) {
            if (!touches({from, to, 0, 0}, lo, hi)) return;
            for (int k : wallCells[c]) {
                const Wall &w = walls[size_t(k)];
                if (y < w.low || y > w.high) continue;
                P e = w.b - w.a, q = w.a - from;
                float d = dir.x * e.y - dir.y * e.x;
                if (fabsf(d) < 1e-6f) continue;
                float t = (q.x * e.y - q.y * e.x) / d, u = (q.x * dir.y - q.y * dir.x) / d;
                if (t > 0 && t < best && u >= 0 && u <= 1) best = t;
            }
        });
        return best;
    }
    // Whether one place can be seen from another: no wall stands across the line between them.
    bool open(V from, V to) const {
        const P a{from.x, from.z}, g = P{to.x, to.z} - a;
        bool shut = false;
        visit(std::min(from.x, to.x), std::min(from.z, to.z), std::max(from.x, to.x), std::max(from.z, to.z), [&](size_t c, P lo, P hi) {
            if (shut || !touches({a, a + g, 0, 0}, lo, hi)) return;
            for (int k : wallCells[c]) {
                const Wall &w = walls[size_t(k)];
                const P e = w.b - w.a, q = w.a - a;
                const float d = g.x * e.y - g.y * e.x;
                if (fabsf(d) < 1e-6f) continue;
                const float t = (q.x * e.y - q.y * e.x) / d, u = (q.x * g.y - q.y * g.x) / d;
                if (t < .001f || t > .999f || u < 0 || u > 1) continue;
                const float y = from.y + (to.y - from.y) * t;
                if (y > w.low && y < w.high) { shut = true; return; }
            }
        });
        return !shut;
    }

  private:
    static constexpr float cell = 8;
    float x0 = 0, z0 = 0;
    int columns = 0, rows = 0;
    std::vector<std::vector<int>> wallCells, postCells;
    void enter(int k) {
        const Wall &w = walls[size_t(k)];
        visit(std::min(w.a.x, w.b.x) - .2f, std::min(w.a.y, w.b.y) - .2f, std::max(w.a.x, w.b.x) + .2f, std::max(w.a.y, w.b.y) + .2f, [&](size_t c, P lo, P hi) {
            if (touches(w, lo, hi)) wallCells[c].push_back(k);
        });
    }
    void insert(int k) {
        const Post &p = posts[size_t(k)];
        int i = int(floorf((p.at.x - x0) / cell)), j = int(floorf((p.at.y - z0) / cell));
        if (i >= 0 && j >= 0 && i < columns && j < rows) postCells[size_t(j) * columns + i].push_back(k);
    }
    template <class F> void visit(float lx, float lz, float hx, float hz, F fn) const {
        int i0 = std::max(0, int(floorf((lx - x0) / cell))), i1 = std::min(columns - 1, int(floorf((hx - x0) / cell)));
        int j0 = std::max(0, int(floorf((lz - z0) / cell))), j1 = std::min(rows - 1, int(floorf((hz - z0) / cell)));
        for (int j = j0; j <= j1; ++j)
            for (int i = i0; i <= i1; ++i) fn(size_t(j) * columns + i, P{x0 + i * cell, z0 + j * cell}, P{x0 + (i + 1) * cell, z0 + (j + 1) * cell});
    }
    static bool touches(const Wall &w, P lo, P hi) { // slab test of a segment against a cell
        P d = w.b - w.a;
        float t0 = 0, t1 = 1;
        for (int k = 0; k < 2; ++k) {
            float a = lo[k] - .2f, b = hi[k] + .2f;
            if (fabsf(d[k]) < 1e-6f) {
                if (w.a[k] < a || w.a[k] > b) return false;
                continue;
            }
            float p = (a - w.a[k]) / d[k], q = (b - w.a[k]) / d[k];
            if (p > q) std::swap(p, q);
            t0 = std::max(t0, p);
            t1 = std::min(t1, q);
        }
        return t0 <= t1;
    }
};
} // namespace street
