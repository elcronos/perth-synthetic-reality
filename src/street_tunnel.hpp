#pragma once
#include "street_floor.hpp"
#include "street_font.hpp"
#include "street_ground.hpp"
#include "street_network.hpp"

namespace street {
// The Northbridge Tunnel (streets/tunnel.gz): two bores under the city with their walls, lamps, doors and signs, the
// portals at Fitzgerald Street and Lord Street, and the walled cuttings in front of them. Sizes, colours and the order
// of things follow photographs and dashcam footage. The leaves on the portals are drawn here, not copied.
class Tunnel {
  public:
    static constexpr float room = 5.2f; // from the road to the ceiling
    static constexpr float exposure = 10, lamps = .8f; // of a camera that has got used to it, and how bright its lamps are
    // Lamps hang this far from the right-hand wall: a line all the way, one that comes and goes, and the double rows that
    // help eyes adjust near the portals. street.metal lights the bores from the same places.
    static constexpr float lineA = 4.2f, lineB = 8.8f, rowsAt[3] = {2.9f, 6.5f, 10.1f};
    struct Station { V left, right; P dir; float s; }; // the feet of both walls, and the metres driven since the portal
    struct Bore { std::vector<Station> rows; float length = 0; };
    struct Opening { int mouth, bore; bool entry; float a, b, ya, yb; }; // along the portal, in metres from its middle
    struct Mouth { P at, out, along; float deep, from, to; };
    std::vector<Bore> bores;
    std::vector<Opening> openings;
    std::vector<Mouth> mouths;

    // For the shader and for the driver's eyes, a value a metre: metres from the right-hand wall, height of the road,
    // heading, and how far in: metres since the entrance up to 240, then 480 less the metres to the exit.
    float x0 = 0, z0 = 0;
    int columns = 0, rows = 0;
    std::vector<simd_float4> map;
    std::vector<uint8_t> hollow; // 1 between the walls

    explicit Tunnel(const Pack &p) : pack(p) {
        auto m = p.get<float>("mouth"), o = p.get<float>("opening"), r = p.get<float>("row");
        auto b = p.get<int32_t>("bore");
        for (size_t i = 0; i < m.rows; ++i) mouths.push_back({{m[i][0], m[i][1]}, {m[i][2], m[i][3]}, {m[i][4], m[i][5]}, m[i][6], m[i][7], m[i][8]});
        for (size_t i = 0; i < o.rows; ++i) openings.push_back({int(o[i][0]), int(o[i][1]), o[i][2] > .5f, o[i][3], o[i][4], o[i][5] + Ground::roadLift, o[i][6] + Ground::roadLift});
        for (size_t i = 0; i < b.rows; ++i) {
            Bore bore;
            for (int k = 0; k < b[i][1]; ++k) {
                const float *q = r[size_t(b[i][0] + k)];
                bore.rows.push_back({{q[0], q[2] + Ground::roadLift, q[1]}, {q[3], q[5] + Ground::roadLift, q[4]}, {0, 0}, q[6]});
            }
            auto middle = [&](size_t k) { V c = (bore.rows[k].left + bore.rows[k].right) / 2; return P{c.x, c.z}; };
            const size_t n = bore.rows.size();
            for (size_t k = 0; k < n; ++k) bore.rows[k].dir = simd_normalize(middle(std::min(n - 1, k + 1)) - middle(k ? k - 1 : 0));
            bore.length = bore.rows.back().s;
            bores.push_back(std::move(bore));
        }
        draw();
    }
    // Where a place is in the tunnel, if it is in it at all.
    struct Place { bool inside = false; float right = 0, up = 0, from = 0, to = 0; };
    Place at(V p) const {
        Place q;
        const int i = int(floorf(p.x - x0)), j = int(floorf(p.z - z0));
        if (i < 0 || j < 0 || i >= columns || j >= rows) return q;
        const size_t k = size_t(j) * size_t(columns) + size_t(i);
        const simd_float4 m = map[k];
        q.right = m.x; q.up = p.y - m.y; q.from = m.w; q.to = 480 - m.w;
        q.inside = hollow[k] && q.up > -.8f && q.up < room + .1f && std::min(q.from, q.to) > 0;
        return q;
    }
    // How deep in the dark: 0 in the open, 1 a few metres behind a portal.
    float dark(V p) const {
        const Place q = at(p);
        return q.inside ? smooth01((std::min(q.from, q.to) + 1) / 9) : 0;
    }

    // solid: always drawn. marks and fine: seen from near by. lights: lamps of the cuttings, for the hours after dark.
    void build(Mesh &solid, Mesh &marks, Mesh &fine, const Ground &ground, const Font &font, Obstacles &things, std::vector<simd_float4> &lights) const {
        for (size_t i = 0; i < bores.size(); ++i) lay(int(i), solid, marks, fine, font, things);
        cuttings(solid, marks, ground, things, lights);
        for (size_t i = 0; i < mouths.size(); ++i) portal(int(i), solid, marks, ground, font, things);
    }

  private:
    // Finishes that only the tunnel has, besides those of street_pack.hpp.
    enum { Tube = 10, Enamel = 11, DayTube = 12, Led = 13 };
    const Pack &pack;

    static Station blend(const Station &a, const Station &b, float s) {
        const float u = (s - a.s) / std::max(1e-3f, b.s - a.s);
        return {a.left + (b.left - a.left) * u, a.right + (b.right - a.right) * u, simd_normalize(a.dir + (b.dir - a.dir) * u), s};
    }
    static Station along(const Bore &b, float s) {
        size_t k = 1;
        while (k + 1 < b.rows.size() && b.rows[k].s < s) ++k;
        return blend(b.rows[k - 1], b.rows[k], s);
    }
    // A point on the profile of a wall: metres towards the road, and up.
    static V on(const Station &q, bool right, float in, float up) {
        const V foot = right ? q.right : q.left;
        const P n = leftOf(q.dir) * (right ? in : -in);
        return {foot.x + n.x, foot.y + up, foot.z + n.y};
    }
    static float width(const Station &q) { return simd_distance(P{q.left.x, q.left.z}, P{q.right.x, q.right.z}); }

    void draw() {
        float x1 = -1e9f, z1 = -1e9f;
        x0 = z0 = 1e9f;
        for (auto &b : bores)
            for (auto &q : b.rows)
                for (V v : {q.left, q.right}) { x0 = std::min(x0, v.x); z0 = std::min(z0, v.z); x1 = std::max(x1, v.x); z1 = std::max(z1, v.z); }
        x0 = floorf(x0) - 8; z0 = floorf(z0) - 8;
        columns = int(x1 - x0) + 9; rows = int(z1 - z0) + 9;
        map.assign(size_t(columns) * size_t(rows), simd_float4{-99, -1000, 0, 0});
        hollow.assign(map.size(), 0);
        for (size_t n = 0; n < bores.size(); ++n) {
            const Bore &b = bores[n];
            const Mouth *in = nullptr, *out = nullptr;
            for (auto &o : openings) if (o.bore == int(n)) (o.entry ? in : out) = &mouths[size_t(o.mouth)];
            for (size_t k = 0; k + 1 < b.rows.size(); ++k) {
                Station p = b.rows[k], q = b.rows[k + 1];
                const float span = std::max(.5f, q.s - p.s), over = 9;
                auto extend = [&](Station &e, const Station &f, float by) { // a little further, in front of the portal
                    e.left += (e.left - f.left) * (by / span); e.right += (e.right - f.right) * (by / span); e.s += (e.s > f.s ? by : -by);
                };
                const Station a = p, z = q;
                if (!k) extend(p, z, over);
                if (k + 2 == b.rows.size()) extend(q, a, over);
                const P r0{p.right.x, p.right.z}, r1{q.right.x, q.right.z}, l0{p.left.x, p.left.z}, l1{q.left.x, q.left.z}, c0 = (r0 + l0) / 2, d = (r1 + l1) / 2 - c0;
                const float size = simd_length_squared(d);
                const float lx = std::min({r0.x, r1.x, l0.x, l1.x}) - 3, hx = std::max({r0.x, r1.x, l0.x, l1.x}) + 3;
                const float lz = std::min({r0.y, r1.y, l0.y, l1.y}) - 3, hz = std::max({r0.y, r1.y, l0.y, l1.y}) + 3;
                for (int j = std::max(0, int(lz - z0)); j <= std::min(rows - 1, int(hz - z0)); ++j)
                    for (int i = std::max(0, int(lx - x0)); i <= std::min(columns - 1, int(hx - x0)); ++i) {
                        const P at{x0 + float(i) + .5f, z0 + float(j) + .5f};
                        // The rows at the portals are askew: find the share between the rows that this place lies on.
                        float u = simd_dot(at - c0, d) / size;
                        for (int it = 0; it < 4; ++it) {
                            const P r = r0 + (r1 - r0) * u, l = l0 + (l1 - l0) * u, across = simd_normalize(l - r), square{across.y, -across.x};
                            u += simd_dot(at - r, square) / simd_dot(d, square) * .9f;
                        }
                        if (u < -.02f || u > 1.02f) continue;
                        const P r = r0 + (r1 - r0) * u, l = l0 + (l1 - l0) * u;
                        const float right = simd_dot(at - r, simd_normalize(l - r)), wide = simd_distance(l, r);
                        if (right < -1.8f || right > wide + 1.8f) continue;
                        float from = p.s + (q.s - p.s) * u, to = b.length - from;
                        // Near a portal, count from its plane.
                        if (from < 60) from += (-simd_dot(at - in->at, in->out) - from) * (1 - smooth01((from - 15) / 45));
                        if (to < 60) to += (-simd_dot(at - out->at, out->out) - to) * (1 - smooth01((to - 15) / 45));
                        const size_t at_ = size_t(j) * size_t(columns) + size_t(i);
                        hollow[at_] = right > 0 && right < wide;
                        map[at_] = {right, p.right.y + (q.right.y - p.right.y) * u, yawOf(simd_normalize(d)), from < to ? std::min(from, 240.f) : 480 - std::min(to, 240.f)};
                    }
            }
        }
    }

    // Raw triangles in world space.
    struct Pen {
        Mesh &out;
        float param = 0, kind = Solid;
        V colour{1, 1, 1};
        Pen &paint(V c, int finish = Matte, int layer = Bare) { colour = c; param = code(layer, finish); kind = Solid; return *this; }
        void quad(V a, V b, V c, V d, float u0, float u1, float v0, float v1) const {
            V n = simd_cross(c - a, d - b);
            const float size = simd_length(n);
            if (size < 1e-7f) return;
            n /= size;
            auto put = [&](V p, float u, float v) { out.push_back({p.x, p.y, p.z, kind, n.x, n.y, n.z, param, u, v, 0, 0, colour.x, colour.y, colour.z, 0}); };
            put(a, u0, v0); put(b, u1, v0); put(c, u1, v1);
            put(a, u0, v0); put(c, u1, v1); put(d, u0, v1);
        }
    };
    static constexpr V concrete{.70f, .69f, .66f}, soot{.17f, .17f, .175f}, cream{.83f, .78f, .655f};

    void lay(int which, Mesh &solid, Mesh &marks, Mesh &fine, const Font &font, Obstacles &things) const {
        const Bore &b = bores[size_t(which)];
        const float L = b.length;
        // Doors to the passage between the bores, on the right of either direction.
        std::vector<float> doors;
        for (float s = 48; s < L - 30; s += 60) doors.push_back(s);
        std::vector<Station> path = b.rows;
        for (float s : doors) for (float e : {-.85f, .85f}) path.push_back(along(b, s + e));
        std::sort(path.begin(), path.end(), [](const Station &p, const Station &q) { return p.s < q.s; });
        Pen pen{solid};
        for (size_t k = 0; k + 1 < path.size(); ++k) {
            const Station &p = path[k], &q = path[k + 1];
            if (q.s - p.s < 1e-3f && k) continue;
            const float mid = (p.s + q.s) / 2;
            bool door = false;
            for (float s : doors) door |= fabsf(mid - s) < .84f;
            // The road.
            const V up = simd_normalize(simd_cross(q.right - p.right, p.left - p.right) * (simd_cross(q.right - p.right, p.left - p.right).y > 0 ? 1.f : -1.f));
            const int turn = int(fmodf(atan2f(p.dir.y, p.dir.x) + 2 * pi, pi) / pi * 256) & 255;
            for (V v : {p.left, p.right, q.right, p.left, q.right, q.left}) solid.push_back({v.x, v.y, v.z, float(Earth), up.x, up.y, up.z, float(Ground::Road + 16 * turn), v.x, v.z});
            for (bool right : {false, true}) {
                auto strip = [&](float in0, float up0, float in1, float up1) { pen.quad(on(p, right, in0, up0), on(q, right, in0, up0), on(q, right, in1, up1), on(p, right, in1, up1), p.s, q.s, up0, up1); };
                const bool gap = right && door;
                if (!gap) {
                    pen.paint(concrete, Matte, Concrete);
                    strip(.30f, 0, .30f, .08f);
                    strip(.30f, .08f, .14f, .34f);
                    strip(.14f, .34f, .09f, .94f);
                    strip(.09f, .94f, 0, .94f);
                }
                pen.paint(cream, Enamel);
                strip(.06f, gap ? 2.45f : .91f, .06f, 4.05f);
                pen.paint(soot, Matte, Concrete);
                strip(.06f, 4.05f, 0, 4.05f);
                pen.paint(soot, Matte, Concrete);
                strip(0, 4.05f, 0, room);
                pen.paint({.30f, .31f, .32f}, Satin); // cable tray
                strip(0, 4.42f, .26f, 4.42f);
                strip(.26f, 4.42f, .26f, 4.52f);
                const P a{on(p, right, .2f, 0).x, on(p, right, .2f, 0).z}, c{on(q, right, .2f, 0).x, on(q, right, .2f, 0).z};
                things.walls.push_back({a, c, std::min(p.left.y, q.left.y) - 1, std::max(p.left.y, q.left.y) + room});
            }
            pen.paint(soot, Matte, Concrete);
            pen.quad(on(p, false, 0, room), on(q, false, 0, room), on(q, true, 0, room), on(p, true, 0, room), p.s, q.s, 0, width(p));
            // The line of lamps that runs all the way.
            auto hang = [&](float right, float half, float low, float high) {
                for (float e : {-1.f, 1.f}) pen.quad(on(p, true, right + e * half, low), on(q, true, right + e * half, low), on(q, true, right + e * half, high), on(p, true, right + e * half, high), p.s, q.s, 0, high - low);
                pen.quad(on(p, true, right - half, low), on(q, true, right - half, low), on(q, true, right + half, low), on(p, true, right + half, low), p.s, q.s, 0, 2 * half);
            };
            pen.paint({.34f, .35f, .36f}, Satin);
            hang(lineA, .17f, room - .11f, room);
            pen.paint({1, .975f, .93f}, Tube);
            hang(lineA, .075f, room - .125f, room - .11f);
        }
        // Single lamps: a box with a bright underside.
        auto lamp = [&](float s, float right, float size, V colour, int finish) {
            const Station q = along(b, s);
            Builder m(solid);
            m.along(on(q, true, right, room), q.dir);
            m.paint({.34f, .35f, .36f}, Satin).box(0, -.13f, 0, size, .13f, .30f, "tb");
            m.paint({.34f, .35f, .36f}, Satin).quad({-size / 2, -.13f, -.15f}, {size / 2, -.13f, -.15f}, {size / 2, -.13f, .15f}, {-size / 2, -.13f, .15f});
            m.paint(colour, finish).quad({-size / 2 + .05f, -.136f, -.10f}, {size / 2 - .05f, -.136f, -.10f}, {size / 2 - .05f, -.136f, .10f}, {-size / 2 + .05f, -.136f, .10f});
        };
        for (float s = 4; s < L - 3; s += 3.6f)
            if (s < 205 || s > L - 150) lamp(s, lineB, 1.6f, V{1, .975f, .93f}, Tube);
        for (float at : rowsAt)
            for (float e : {-.36f, .36f}) {
                for (float s = 3; s < 220; s += s < 90 ? 1.5f : s < 150 ? 3.f : 6.f) lamp(s, at + e, 1.1f, V{1, .66f, .27f}, DayTube);
                for (float s = L - 60; s < L - 3; s += 1.5f) lamp(s, at + e, 1.1f, V{1, .975f, .93f}, DayTube);
            }
        for (float s : doors) {
            door(along(b, s), solid, marks, font);
            if (s + 30 < L - 12) cabinets(along(b, s + 30), marks, fine, font);
        }
        for (float s = 70; s < L - 40; s += 225) arrows(along(b, s), marks);
        for (float s : {150.f, 700.f, 1210.f}) limit(along(b, s), marks, font);
        for (float s : {238.f, 250.f, L - 262, L - 250, L - 178, L - 166}) fan(along(b, s), solid);
        // Which way each bore goes decides what its signs say.
        const bool east = b.rows.back().left.x > b.rows.front().left.x;
        struct Notice { float before; const char *top, *low; };
        const std::vector<Notice> texts = east ? std::vector<Notice>{{620, "East Pde", "EXIT 700 m"}, {120, "East Pde", "EXIT LEFT"}}
                                               : std::vector<Notice>{{1000, "Fwy Sth / James St", "EXIT 1 km"}, {550, "Loftus St", "EXIT 550 m"}, {130, "Fwy Sth / James St", "EXIT LEFT"}};
        for (auto &t : texts) board(along(b, L - t.before), marks, font, t.top, t.low);
    }
    // A recess with a door, and a lit sign that drivers see from afar. Local x runs along the road, z away from it.
    void door(const Station &q, Mesh &solid, Mesh &marks, const Font &font) const {
        Builder m(solid);
        m.along(q.right, q.dir);
        constexpr float w = .85f, h = 2.45f, deep = 1.1f;
        m.paint({.42f, .42f, .41f}, Matte, Concrete);
        m.quad({w, 0, deep}, {-w, 0, deep}, {-w, h, deep}, {w, h, deep});
        m.quad({-w, 0, deep}, {-w, 0, -.06f}, {-w, h, -.06f}, {-w, h, deep});
        m.quad({w, 0, -.06f}, {w, 0, deep}, {w, h, deep}, {w, h, -.06f});
        m.quad({-w, h, -.06f}, {w, h, -.06f}, {w, h, deep}, {-w, h, deep});
        m.quad({-w, .14f, deep}, {w, .14f, deep}, {w, .14f, 0}, {-w, .14f, 0});
        m.quad({w, 0, 0}, {-w, 0, 0}, {-w, .14f, 0}, {w, .14f, 0});
        m.paint(concrete, Matte, Concrete); // ends of the barrier
        for (float e : {-w, w}) {
            m.quad({e, 0, -.30f}, {e, 0, 0}, {e, .34f, 0}, {e, .34f, -.14f});
            m.quad({e, .34f, -.14f}, {e, .34f, 0}, {e, .94f, 0}, {e, .94f, -.09f});
        }
        m.paint({.33f, .42f, .47f}, Satin).box(0, .14f, deep - .03f, 1.0f, 2.1f, .05f);
        m.paint({.75f, .76f, .77f}, Metal).box(-.05f, 1.12f, deep - .10f, .74f, .05f, .05f);
        m.paint({.94f, .97f, 1}, Led).quad({-.35f, h - .01f, .25f}, {.35f, h - .01f, .25f}, {.35f, h - .01f, .45f}, {-.35f, h - .01f, .45f});
        Builder s(marks);
        s.along(q.right, q.dir);
        s.paint({.12f, .13f, .14f}, Satin).box(0, 3.02f, -.50f, .10f, .46f, .84f);
        s.paint({.75f, .76f, .77f}, Metal).box(0, 3.48f, -.45f, .04f, .04f, .9f);
        for (float e : {-1.f, 1.f}) {
            s.paint({.16f, .46f, .86f}, Led).quad({e * .053f, 3.05f, -.11f}, {e * .053f, 3.05f, -.89f}, {e * .053f, 3.45f, -.89f}, {e * .053f, 3.45f, -.11f});
            const V c = s.world({e * .058f, 3.165f, -.50f}), side = s.turn({0, 0, 1});
            font.write(marks, "EXIT", c, e < 0 ? side : -side, {0, 1, 0}, .19f, {1, 1, 1}, -.42f);
        }
    }
    void cabinets(const Station &q, Mesh &marks, Mesh &fine, const Font &font) const {
        Builder m(marks);
        m.along(q.right, q.dir);
        m.paint({.80f, .30f, .13f}, Satin).box(0, 1.16f, -.15f, .58f, .80f, .20f);
        m.paint({.62f, .22f, .10f}, Satin).box(0, 1.20f, -.253f, .50f, .72f, .012f);
        m.paint({.70f, .71f, .72f}, Metal).box(-.19f, 1.50f, -.268f, .035f, .12f, .02f);
        m.paint({.90f, .90f, .88f}, Satin).box(.03f, 1.72f, -.262f, .34f, .13f, .006f);
        font.write(fine, "FIRE HOSE", m.world({.03f, 1.762f, -.268f}), m.turn({-1, 0, 0}), {0, 1, 0}, .05f, {.62f, .10f, .08f}, 0, .5f, .30f);
        m.along(q.left, q.dir);
        m.paint({.80f, .81f, .80f}, Satin).box(0, 1.35f, .15f, .46f, .62f, .20f);
        m.paint({.10f, .30f, .62f}, Satin).box(0, 2.05f, .10f, .42f, .42f, .04f);
        font.write(fine, "SOS", m.world({0, 2.19f, .125f}), m.turn({1, 0, 0}), {0, 1, 0}, .14f, {.95f, .95f, .93f});
    }
    int lanes(const Station &q) const { return std::max(3, int((width(q) - 1.4f) / 3.6f)); }
    // A green arrow over every lane that is open.
    void arrows(const Station &q, Mesh &marks) const {
        for (int k = 0; k < lanes(q); ++k) {
            Builder m(marks);
            m.along(on(q, true, 2.8f + 3.6f * float(k), room), q.dir);
            m.paint({.30f, .31f, .32f}, Satin).box(0, -.12f, 0, .06f, .12f, .06f);
            m.paint({.10f, .10f, .105f}, Satin).box(0, -.78f, 0, .14f, .66f, .66f);
            m.paint({.28f, 1, .48f}, Led);
            constexpr float x = -.074f;
            m.quad({x, -.46f, -.065f}, {x, -.46f, .065f}, {x, -.19f, .065f}, {x, -.19f, -.065f});
            m.triangle({x, -.70f, 0}, {x, -.44f, .21f}, {x, -.44f, -.21f}, {0, 0}, {1, 1}, {0, 1});
        }
    }
    static void disc(Builder &m, V c, float r0, float r1, int sides = 26) { // facing -x
        for (int i = 0; i < sides; ++i) {
            const float a = 2 * pi * float(i) / float(sides), b = 2 * pi * float(i + 1) / float(sides);
            const V e{0, sinf(a), cosf(a)}, f{0, sinf(b), cosf(b)};
            if (r0 > 0) m.quad(c + e * r0, c + e * r1, c + f * r1, c + f * r0);
            else m.triangle(c, c + e * r1, c + f * r1, {0, 0}, {1, 0}, {1, 1});
        }
    }
    void limit(const Station &q, Mesh &marks, const Font &font) const {
        Builder m(marks);
        m.along(on(q, false, .48f, 2.9f), q.dir);
        m.paint({.60f, .61f, .62f}, Metal).box(.03f, -.05f, -.22f, .04f, .06f, .5f);
        m.paint({.80f, .80f, .79f}, Led); // headlights bring these signs out
        disc(m, {0, 0, 0}, 0, .36f);
        m.paint({.80f, .16f, .13f}, Led);
        disc(m, {-.006f, 0, 0}, .29f, .37f);
        font.write(marks, "80", m.world({-.012f, -.12f, 0}), m.turn({0, 0, 1}), {0, 1, 0}, .25f, {.04f, .04f, .045f});
    }
    // Jet fans move the air towards the exit.
    void fan(const Station &q, Mesh &solid) const {
        Builder m(solid);
        m.along(on(q, false, 1.0f, 4.66f), q.dir);
        m.paint({.52f, .54f, .55f}, Satin);
        m.tube({-1.7f, 0, 0}, {1.7f, 0, 0}, .40f, .40f, 16);
        for (float e : {-1.f, 1.f}) m.tube({e * 1.7f, 0, 0}, {e * 1.95f, 0, 0}, .40f, .47f, 16);
        m.paint({.08f, .08f, .085f}).tube({-1.6f, 0, 0}, {1.6f, 0, 0}, .39f, .39f, 16, true);
        m.paint({.40f, .41f, .42f}, Metal);
        for (float e : {-1.1f, 1.1f}) m.box(e, .36f, 0, .07f, .2f, .5f);
    }
    // Two lines of green light on a black board over the left lanes.
    void board(const Station &q, Mesh &marks, const Font &font, const char *top, const char *low) const {
        Builder m(marks);
        m.along(on(q, false, 4.6f, room), q.dir);
        m.paint({.09f, .09f, .095f}, Satin).box(0, -.86f, 0, .22f, .80f, 4.4f);
        m.paint({.40f, .41f, .42f}, Metal);
        for (float e : {-1.7f, 1.7f}) m.box(0, -.06f, e, .08f, .06f, .08f);
        const V side = m.turn({0, 0, 1});
        font.write(marks, top, m.world({-.115f, -.38f, 0}), side, {0, 1, 0}, .24f, {.42f, 1, .52f}, -.34f, .5f, 4.0f);
        font.write(marks, low, m.world({-.115f, -.76f, 0}), side, {0, 1, 0}, .24f, {.42f, 1, .52f}, -.34f, .5f, 4.0f);
    }

    static void railing(Mesh &out, const std::vector<V> &top) {
        Builder m(out);
        m.frame({0, 0, 0}).paint({.60f, .62f, .63f}, Metal);
        float due = 0;
        for (size_t k = 0; k + 1 < top.size(); ++k) {
            const V a = top[k], b = top[k + 1];
            const float L = simd_distance(a, b);
            for (float up : {.38f, .72f, 1.06f}) m.tube(a + V{0, up, 0}, b + V{0, up, 0}, up > 1 ? .030f : .018f, up > 1 ? .030f : .018f, 6);
            for (; due < L; due += 2) { const V p = a + (b - a) * (due / L); m.tube(p, p + V{0, 1.06f, 0}, .026f, .026f, 6); }
            due -= L;
        }
    }
    // Road, walls and median in the open, from the portal to where the freeway is level with the ground.
    void cuttings(Mesh &solid, Mesh &marks, const Ground &ground, Obstacles &things, std::vector<simd_float4> &lights) const {
        auto f = pack.get<float>("floor"), wa = pack.get<float>("wallat"), ka = pack.get<float>("kerbat"), md = pack.get<float>("median");
        auto wt = pack.get<int32_t>("wall"), kt = pack.get<int32_t>("kerb");
        constexpr float step = .12f; // of the paving between the carriageways
        for (size_t i = 0; i + 2 < f.rows; i += 3) {
            const bool paved = f[i][3] > .5f;
            V v[3];
            for (size_t k = 0; k < 3; ++k) v[k] = V{f[i + k][0], f[i + k][2] + Ground::roadLift + (paved ? step : 0), f[i + k][1]};
            V n = simd_normalize(simd_cross(v[1] - v[0], v[2] - v[0]));
            if (n.y < 0) n = -n;
            for (V p : v) solid.push_back({p.x, p.y, p.z, float(Earth), n.x, n.y, n.z, float(paved ? Ground::Red : Ground::Road), p.x, p.z});
        }
        Pen pen{solid};
        for (size_t i = 0; i < kt.rows; ++i) {
            float s = 0;
            for (int k = 0; k + 1 < kt[i][2]; ++k) {
                const float *a = ka[size_t(kt[i][1] + k)], *b = ka[size_t(kt[i][1] + k + 1)];
                const V p{a[0], a[2] + Ground::roadLift, a[1]}, q{b[0], b[2] + Ground::roadLift, b[1]}, up{0, step, 0}, low{0, -.06f, 0};
                const float L = simd_distance(p, q);
                pen.kind = Kerb; pen.param = 0; pen.colour = {1, 1, 1};
                pen.quad(p + low, q + low, q + up, p + up, s, s + L, 0, .15f);
                s += L;
            }
        }
        for (size_t i = 0; i < wt.rows; ++i) {
            const Mouth &m = mouths[size_t(wt[i][0])];
            const float side = wt[i][1] ? 1.f : -1.f;
            const V paint = wt[i][0] ? V{.43f, .47f, .53f} : V{.70f, .46f, .33f}; // blue-grey in the east, rust in the west
            std::vector<V> foot, rail;
            for (int k = 0; k < wt[i][3]; ++k) { const float *a = wa[size_t(wt[i][2] + k)]; foot.push_back(V{a[0], a[2] + Ground::roadLift, a[1]}); }
            auto away = [&](size_t k) { // from the road, square to the wall
                const V a = foot[k ? k - 1 : 0], b = foot[std::min(foot.size() - 1, k + 1)];
                const P n = leftOf(simd_normalize(P{b.x - a.x, b.z - a.z}));
                return simd_dot(n, m.along) * side > 0 ? n : -n;
            };
            auto top = [&](size_t k) { const P n = away(k); return std::max(foot[k].y + .95f, ground.paving(foot[k].x + n.x * .8f, foot[k].z + n.y * .8f) + .22f); };
            float s = 0;
            for (size_t k = 0; k + 1 < foot.size(); ++k) {
                const V a = foot[k], b = foot[k + 1];
                const P na = away(k), nb = away(k + 1);
                const float ta = top(k), tb = top(k + 1), L = simd_distance(P{a.x, a.z}, P{b.x, b.z});
                auto at = [&](bool end, float in, float y) { const V p = end ? b : a; const P n = end ? nb : na; return V{p.x - n.x * in, y, p.z - n.y * in}; };
                auto strip = [&](float in0, float up0, float in1, float up1) { pen.quad(at(false, in0, a.y + up0), at(true, in0, b.y + up0), at(true, in1, b.y + up1), at(false, in1, a.y + up1), s, s + L, up0, up1); };
                pen.paint(concrete, Matte, Concrete);
                strip(.30f, -.05f, .30f, .08f);
                strip(.30f, .08f, .14f, .34f);
                strip(.14f, .34f, .09f, .88f);
                strip(.09f, .88f, 0, .88f);
                pen.paint(paint, Matte, Concrete);
                pen.quad(at(false, 0, a.y + .8f), at(true, 0, b.y + .8f), at(true, 0, tb), at(false, 0, ta), s, s + L, .8f, ta - a.y);
                pen.paint(concrete, Matte, Precast); // coping
                pen.quad(at(false, .07f, ta - .02f), at(true, .07f, tb - .02f), at(true, .07f, tb + .14f), at(false, .07f, ta + .14f), s, s + L, 0, .16f);
                pen.quad(at(false, .07f, ta - .02f), at(true, .07f, tb - .02f), at(true, 0, tb - .02f), at(false, 0, ta - .02f), s, s + L, 0, .07f);
                pen.quad(at(false, .07f, ta + .14f), at(true, .07f, tb + .14f), at(true, -.42f, tb + .14f), at(false, -.42f, ta + .14f), s, s + L, 0, .49f);
                pen.quad(at(false, -.42f, ta - .5f), at(true, -.42f, tb - .5f), at(true, -.42f, tb + .14f), at(false, -.42f, ta + .14f), s, s + L, 0, .64f);
                if (ta - a.y > 1.8f) { // ribs where the panels meet
                    pen.paint(paint * .82f, Matte, Concrete);
                    pen.quad(at(false, .004f, a.y + .88f), at(false, .004f, a.y + .88f) + (b - a) * (.05f / L), at(false, .004f, ta) + (b - a) * (.05f / L), at(false, .004f, ta), 0, .05f, 0, ta - a.y);
                }
                if (std::max(ta - a.y, tb - b.y) > 1.7f) { if (rail.empty()) rail.push_back(at(false, -.17f, ta + .14f)); rail.push_back(at(true, -.17f, tb + .14f)); }
                const V c = at(false, .15f, 0), d = at(true, .15f, 0);
                things.walls.push_back({{c.x, c.z}, {d.x, d.z}, std::min(a.y, b.y) - 1, std::max(ta, tb) + (std::max(ta - a.y, tb - b.y) > 1.7f ? 1.1f : 0.f)});
                s += L;
            }
            // The end of the wall.
            const size_t e = foot.size() - 1;
            const P n = away(e);
            const V p = foot[e], x{n.x, 0, n.y};
            pen.paint(concrete, Matte, Concrete);
            pen.quad(p - x * .30f - V{0, .05f, 0}, p + x * .42f - V{0, .05f, 0}, p + x * .42f + V{0, top(e) + .14f - p.y, 0}, p - x * .09f + V{0, top(e) + .14f - p.y, 0}, 0, .7f, 0, 1);
            railing(marks, rail);
        }
        // The barrier between the directions, with lamps that reach over both.
        for (size_t i = 0; i + 1 < md.rows; ++i) {
            if (md[i][0] != md[i + 1][0]) continue;
            const V a{md[i][1], md[i][3] + Ground::roadLift, md[i][2]}, b{md[i + 1][1], md[i + 1][3] + Ground::roadLift, md[i + 1][2]};
            const float L = simd_distance(a, b);
            const P d = simd_normalize(P{b.x - a.x, b.z - a.z}), l = leftOf(d);
            const V n{l.x, 0, l.y};
            pen.paint(concrete, Matte, Concrete);
            for (float e : {-1.f, 1.f}) {
                pen.quad(a + n * (e * .30f), b + n * (e * .30f), b + n * (e * .30f) + V{0, .2f, 0}, a + n * (e * .30f) + V{0, .2f, 0}, 0, L, 0, .2f);
                pen.quad(a + n * (e * .30f) + V{0, .2f, 0}, b + n * (e * .30f) + V{0, .2f, 0}, b + n * (e * .14f) + V{0, .45f, 0}, a + n * (e * .14f) + V{0, .45f, 0}, 0, L, .2f, .45f);
                pen.quad(a + n * (e * .14f) + V{0, .45f, 0}, b + n * (e * .14f) + V{0, .45f, 0}, b + n * (e * .09f) + V{0, 1.02f, 0}, a + n * (e * .09f) + V{0, 1.02f, 0}, 0, L, .45f, 1.02f);
            }
            pen.quad(a + n * .09f + V{0, 1.02f, 0}, b + n * .09f + V{0, 1.02f, 0}, b - n * .09f + V{0, 1.02f, 0}, a - n * .09f + V{0, 1.02f, 0}, 0, L, 0, .18f);
            things.walls.push_back({{a.x, a.z}, {b.x, b.z}, std::min(a.y, b.y) - 1, std::max(a.y, b.y) + 1.02f});
            if (i + 2 == md.rows || md[i + 1][0] != md[i + 2][0]) pen.quad(b + n * .30f, b - n * .30f, b - n * .09f + V{0, 1.02f, 0}, b + n * .09f + V{0, 1.02f, 0}, 0, .6f, 0, 1);
            size_t since = 0;
            while (since < i && md[i - since - 1][0] == md[i][0]) ++since;
            if (since % 8 != 4) continue;
            Builder m(marks);
            m.along(a, l).paint({.68f, .70f, .71f}, Metal);
            m.tube({0, 1, 0}, {0, 10.6f, 0}, .10f, .065f, 9);
            for (float e : {-1.f, 1.f}) {
                m.paint({.68f, .70f, .71f}, Metal).tube({0, 10.4f, 0}, {e * 2.2f, 10.95f, 0}, .045f, .035f, 7);
                m.paint({.42f, .44f, .45f}, Satin).box(e * 2.5f, 10.90f, 0, .66f, .10f, .28f);
                m.paint({1, .90f, .74f}, Lamp).quad({e * 2.5f - .26f, 10.895f, -.1f}, {e * 2.5f + .26f, 10.895f, -.1f}, {e * 2.5f + .26f, 10.895f, .1f}, {e * 2.5f - .26f, 10.895f, .1f});
                const V p = m.world({e * 2.5f, 10.85f, 0});
                lights.push_back(simd_float4{p.x, p.y, p.z, 1.f});
            }
        }
    }

    // The wall with the two openings.
    void portal(int which, Mesh &solid, Mesh &marks, const Ground &ground, const Font &font, Obstacles &things) const {
        const Mouth &m = mouths[size_t(which)];
        const V x{m.along.x, 0, m.along.y}, out{m.out.x, 0, m.out.y}, home{m.at.x, 0, m.at.y};
        std::vector<Opening> holes;
        for (auto &o : openings) if (o.mouth == which) holes.push_back(o);
        std::sort(holes.begin(), holes.end(), [](const Opening &a, const Opening &b) { return a.a < b.a; });
        const float from = m.from - .55f, to = m.to + .55f;
        auto at = [&](float a, float y, float front = 0) { return home + x * a + out * front + V{0, y, 0}; };
        auto top = [&](float a) { const V p = at(a, 0, -.9f); return ground.paving(p.x, p.z) + .28f; };
        auto hole = [&](float a) -> const Opening * { for (auto &o : holes) if (a > o.a && a < o.b) return &o; return nullptr; };
        auto road = [&](const Opening &o, float a) { return o.ya + (o.yb - o.ya) * (a - o.a) / (o.b - o.a); };
        auto arch = [&](const Opening &o, float a) { const float u = (a - (o.a + o.b) / 2) / ((o.b - o.a) / 2); return road(o, a) + room - .06f - .42f * u * u * u * u; };
        float low = 1e9f, high = -1e9f;
        for (auto &o : holes) low = std::min({low, o.ya, o.yb});
        std::vector<float> cuts{from, to};
        for (auto &o : holes) for (int k = 0; k <= 24; ++k) cuts.push_back(o.a + (o.b - o.a) * float(k) / 24);
        for (float a = from; a < to; a += 1.5f) if (!hole(a)) cuts.push_back(a);
        std::sort(cuts.begin(), cuts.end());
        const V clay{.86f, .55f, .37f};
        Pen pen{solid};
        std::vector<V> rail;
        for (size_t k = 0; k + 1 < cuts.size(); ++k) {
            const float a = cuts[k], b = cuts[k + 1];
            if (b - a < 1e-3f) continue;
            const Opening *o = hole((a + b) / 2);
            const float ta = top(a), tb = top(b), la = o ? arch(*o, a) : low - .3f, lb = o ? arch(*o, b) : low - .3f;
            high = std::max({high, ta, tb});
            pen.paint(clay, Matte, Precast);
            pen.quad(at(a, la), at(b, lb), at(b, tb), at(a, ta), a, b, la, ta);
            if (o) {
                pen.paint({.38f, .37f, .36f}, Matte, Concrete); // the underside of the arch, and its back
                pen.quad(at(a, la), at(b, lb), at(b, lb, -.7f), at(a, la, -.7f), a, b, 0, .7f);
                pen.quad(at(a, la, -.7f), at(b, lb, -.7f), at(b, road(*o, b) + room + .05f, -.7f), at(a, road(*o, a) + room + .05f, -.7f), a, b, 0, .5f);
            }
            pen.paint({.80f, .79f, .76f}, Matte, Precast);
            pen.quad(at(a, ta - .03f, .08f), at(b, tb - .03f, .08f), at(b, tb + .16f, .08f), at(a, ta + .16f, .08f), a, b, 0, .19f);
            pen.quad(at(a, ta - .03f, .08f), at(b, tb - .03f, .08f), at(b, tb - .03f), at(a, ta - .03f), a, b, 0, .08f);
            pen.quad(at(a, ta + .16f, .08f), at(b, tb + .16f, .08f), at(b, tb + .16f, -.5f), at(a, ta + .16f, -.5f), a, b, 0, .58f);
            pen.quad(at(a, ta - .6f, -.5f), at(b, tb - .6f, -.5f), at(b, tb + .16f, -.5f), at(a, ta + .16f, -.5f), a, b, 0, .76f);
            if (rail.empty()) rail.push_back(at(a, ta + .16f, -.2f));
            if (b == to || simd_distance(rail.back(), at(b, tb + .16f, -.2f)) > 1.9f) rail.push_back(at(b, tb + .16f, -.2f));
            const V p = at(a, 0, -.1f), q = at(b, 0, -.1f);
            if (o) things.walls.push_back({{p.x, p.z}, {q.x, q.z}, std::min(la, lb) - .1f, std::max(ta, tb) + 1.2f});
            else things.walls.push_back({{p.x, p.z}, {q.x, q.z}, low - 1, std::max(ta, tb) + 1.2f});
        }
        for (float a : {from, to}) { // its ends
            pen.paint(clay, Matte, Precast);
            pen.quad(at(a, low - .3f), at(a, low - .3f, -.5f), at(a, top(a), -.5f), at(a, top(a)), 0, .5f, 0, 6);
        }
        railing(marks, rail);
        // Leaves in a darker clay drift across it, clear of the edges.
        Dice dice(uint32_t(91 + which));
        auto free = [&](float a, float y, float edge) {
            if (a < from + edge || a > to - edge || y > top(a) - edge || y < low + .2f) return false;
            for (auto &o : holes) if (a > o.a - edge && a < o.b + edge && y < arch(o, std::clamp(a, o.a, o.b)) + edge) return false;
            return true;
        };
        for (float a = from; a < to; a += .56f)
            for (float y = low; y < high; y += .50f) {
                const float s = a + dice.range(-.2f, .2f), t = y + dice.range(-.18f, .18f), turn = dice.range(0, pi), size = dice.range(.24f, .36f), wide = size * dice.range(.32f, .46f), shade = dice.range(.52f, .80f);
                if (dice() < .22f || !free(s, t, size)) continue;
                Pen leaf{marks};
                leaf.paint(clay * shade, Satin);
                const float c = cosf(turn), n = sinf(turn);
                auto edge = [&](float u, float w) { return at(s + c * u * size - n * w * wide, t + n * u * size + c * w * wide, .012f); };
                constexpr int parts = 6;
                for (int k = 0; k < parts; ++k) {
                    const float u = -1 + 2 * float(k) / parts, v = -1 + 2 * float(k + 1) / parts;
                    auto half = [](float q) { return powf(std::max(0.f, 1 - q * q), .8f); };
                    leaf.quad(edge(u, -half(u)), edge(v, -half(v)), edge(v, half(v)), edge(u, half(u)), 0, 1, 0, 1);
                }
            }
        // On the pier: a door for the crew, the direction, and who may not go in.
        const float a0 = holes[0].b, a1 = holes[1].a, mid = (a0 + a1) / 2, floor = (holes[0].yb + holes[1].ya) / 2 + .12f;
        Builder w(marks);
        w.along(at(mid, floor), -m.along); // local x to the right of whoever faces it, z towards them
        const V right = -x, up{0, 1, 0};
        w.paint({.62f, .64f, .65f}, Satin).box(1.1f, 0, .0f, 1.02f, 2.12f, .06f);
        w.paint({.30f, .31f, .32f}, Metal).box(1.46f, 1.0f, .05f, .05f, .16f, .05f);
        const bool east = which == 1;
        w.paint({.10f, .22f, .36f}, Satin).box(0, 4.35f, 0, 3.5f, .66f, .08f);
        font.write(marks, east ? "WESTBOUND" : "EASTBOUND", at(mid, floor + 4.52f, .046f), right, up, .36f, {.95f, .95f, .93f}, .5f, .5f, 3.2f);
        for (int k = 0; k < 2; ++k) {
            const float z = .03f, cx = -1.35f + .8f * float(k), cy = 2.5f;
            auto ring = [&](float r0, float r1, V colour, float front) {
                w.paint(colour, Satin);
                for (int i = 0; i < 24; ++i) {
                    const float p = 2 * pi * float(i) / 24, q = 2 * pi * float(i + 1) / 24;
                    w.quad({cx + r0 * cosf(p), cy + r0 * sinf(p), z + front}, {cx + r1 * cosf(p), cy + r1 * sinf(p), z + front}, {cx + r1 * cosf(q), cy + r1 * sinf(q), z + front}, {cx + r0 * cosf(q), cy + r0 * sinf(q), z + front});
                }
            };
            auto bar = [&](float ax, float ay, float bx, float by, float thick, V colour, float front) {
                const P a{ax, ay}, b{bx, by};
                const P d = simd_normalize(b - a), n{-d.y * thick / 2, d.x * thick / 2};
                w.paint(colour, Satin).quad({cx + a.x + n.x, cy + a.y + n.y, z + front}, {cx + b.x + n.x, cy + b.y + n.y, z + front}, {cx + b.x - n.x, cy + b.y - n.y, z + front}, {cx + a.x - n.x, cy + a.y - n.y, z + front});
            };
            const V white{.93f, .93f, .91f}, red{.85f, .10f, .09f}, black{.10f, .10f, .105f};
            ring(0, .36f, white, 0);
            if (k) { // a bicycle
                for (float e : {-.13f, .13f}) for (int i = 0; i < 14; ++i) { const float p = 2 * pi * float(i) / 14, q = 2 * pi * float(i + 1) / 14; bar(e + .075f * cosf(p), -.06f + .075f * sinf(p), e + .075f * cosf(q), -.06f + .075f * sinf(q), .018f, black, .003f); }
                bar(-.13f, -.06f, -.06f, .07f, .02f, black, .003f); bar(-.06f, .07f, .10f, .07f, .02f, black, .003f); bar(.13f, -.06f, .09f, .12f, .02f, black, .003f); bar(-.06f, .07f, .0f, -.06f, .02f, black, .003f);
            } else { // somebody walking
                ring(0, .001f, black, .003f);
                for (int i = 0; i < 10; ++i) { const float p = 2 * pi * float(i) / 10; bar(.0f, .165f, .045f * cosf(p), .165f + .045f * sinf(p), .035f, black, .003f); }
                bar(0, .11f, 0, -.02f, .075f, black, .003f); bar(0, -.02f, -.075f, -.18f, .032f, black, .003f); bar(0, -.02f, .075f, -.18f, .032f, black, .003f); bar(0, .09f, .09f, .0f, .025f, black, .003f); bar(0, .09f, -.09f, .01f, .025f, black, .003f);
            }
            bar(-.22f, .22f, .22f, -.22f, .05f, red, .006f);
            ring(.29f, .365f, red, .008f);
        }
        // Lit limits over the lanes that go in.
        for (auto &o : holes) {
            if (!o.entry) continue;
            const Station &q = bores[size_t(o.bore)].rows.front();
            for (int k = 0; k < lanes(q); ++k) {
                const V p = on(q, true, 2.8f + 3.6f * float(k), 0);
                const float a = simd_dot(P{p.x, p.z} - m.at, m.along), y = arch(o, a) + .16f;
                if (y + .86f > top(a)) continue;
                w.along(at(a, y, .06f), -m.along);
                w.paint({.07f, .07f, .075f}, Satin).box(0, 0, 0, .84f, .84f, .12f);
                w.paint({1, .16f, .10f}, Screen);
                for (int i = 0; i < 28; ++i) {
                    const float r = 2 * pi * float(i) / 28, r1 = r + .15f;
                    w.quad({.30f * cosf(r), .42f + .30f * sinf(r), .064f}, {.36f * cosf(r), .42f + .36f * sinf(r), .064f}, {.36f * cosf(r1), .42f + .36f * sinf(r1), .064f}, {.30f * cosf(r1), .42f + .30f * sinf(r1), .064f});
                }
                font.write(marks, "80", at(a, y + .31f, .126f), right, up, .23f, {1, 1, .96f}, 2.2f);
            }
        }
    }
};
} // namespace street
