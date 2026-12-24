#pragma once
#include "street_floor.hpp"
#include "street_ground.hpp"
#include "street_network.hpp"

namespace street {
// Places that belong to people on foot: Hay Street Mall, Murray Street Mall, Forrest Place and London Court. Cars stop
// before them, on the Terrace at the kerb, and rows of steel bollards close both ends of the two malls, where the City
// of Perth has them.
struct Malls {
    struct Strip { float ax, az, bx, bz, half; const char *name; }; // along a line, so many metres to either side
    static constexpr Strip strips[] = {{486, -601, 201, -708.5f, 9, "Hay Street Mall"},
                                       {533, -722, 248, -832, 10, "Murray Street Mall"},
                                       {384, -787, 430, -905, 17, "Forrest Place"},
                                       {349.6f, -517.2f, 395.5f, -633, 4.5f, "London Court"}};
    // The name of such a place, or nothing where cars may drive.
    static const char *at(P p) {
        for (auto &s : strips) {
            const P a{s.ax, s.az}, e = P{s.bx, s.bz} - a, r = p - a;
            const float u = simd_dot(r, e) / simd_length_squared(e);
            if (u > 0 && u < 1 && fabsf(simd_dot(r, leftOf(e))) < s.half * simd_length(e)) return s.name;
        }
        return nullptr;
    }
    // Stainless steel tubes from wall to wall, near enough to each other that no car fits between them.
    static void bollards(Mesh &out, const Ground &ground, const Floor &floor, Obstacles &things) {
        struct End { P at, in; };
        for (const End &e : {End{{482.5f, -602.4f}, {-.936f, -.351f}}, {{205.5f, -706.7f}, {.936f, .351f}}, {{526.5f, -724.6f}, {-.932f, -.361f}}, {{254.5f, -829.4f}, {.932f, .361f}}}) {
            const P n = leftOf(simd_normalize(e.in));
            const float g = ground.surface(e.at.x, e.at.y);
            float free[2] = {14, 14};
            for (auto &w : things.walls) {
                if (w.low > g + 1 || w.high < g + .4f || simd_distance(w.a, e.at) > 60 + simd_distance(w.a, w.b)) continue;
                const P d = w.b - w.a, r = w.a - e.at;
                const float k = n.x * d.y - n.y * d.x;
                if (fabsf(k) < 1e-4f) continue;
                const float t = (r.x * d.y - r.y * d.x) / k, u = (r.x * n.y - r.y * n.x) / k;
                if (u < 0 || u > 1) continue;
                if (t >= 0) free[0] = std::min(free[0], t);
                else free[1] = std::min(free[1], -t);
            }
            const float wide = free[0] + free[1] - 1.7f;
            const int gaps = std::max(1, int(ceilf(wide / 1.55f)));
            for (int i = 0; i <= gaps; ++i) {
                const P p = e.at + n * (free[0] - .85f - wide * float(i) / float(gaps));
                bool taken = false;
                for (auto &q : things.posts) taken |= simd_distance(q.at, p) < q.radius + .3f;
                if (taken) continue;
                const float y = floor.height(p.x, p.y, ground.surface(p.x, p.y) + .4f);
                Builder m(out);
                m.frame({p.x, y, p.y});
                m.paint({.80f, .81f, .82f}, Metal).lathe(0, 0, {P{.105f, -.1f}, P{.105f, .93f}, P{.098f, .965f}, P{.07f, .985f}, P{0, .99f}}, 16);
                m.paint({.30f, .30f, .31f}, Satin).lathe(0, 0, {P{.135f, -.05f}, P{.135f, .012f}, P{.105f, .014f}}, 16);
                things.posts.push_back({p, .105f, y - .5f, y + .99f, 0});
            }
        }
    }
};
} // namespace street
