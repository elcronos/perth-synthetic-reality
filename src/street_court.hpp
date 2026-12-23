#pragma once
#include "street_buildings.hpp"
#include "street_floor.hpp"
#include <array>

namespace street {
// London Court, 1937: a mock-Tudor lane between St Georges Terrace and Hay Street. Its line, length and slope come
// from the map and the terrain. Fronts, end walls and clocks were modelled after the photographs and videos credited in
// references/ATTRIBUTION.md. Which trade is behind which window, and the names on the signs, are made up.
class Court {
  public:
    static bool owns(int64_t id) {
        for (int64_t k : {147109113ll, 147109108ll, 147109110ll, 147109109ll, 147109111ll})
            if (id == k) return true;
        return false;
    }
    std::vector<simd_float4> lights;
    std::vector<Obstacles::Wall> rails;
    std::vector<Obstacles::Post> posts;

    Court(const Ground &g, const Font &f, Mesh &solid, Mesh &fine) : ground(g), font(f), far(solid), near(fine) {
        laneFloor();
        // Both sides as seen from the lane, each from its left end to its right.
        row(place(.25f, wall(.25f, false)), place(43.f, wall(43.f, false)), {7.3f, 5.7f, 8.0f, 6.2f, 7.2f, 6.2f}, 0, 7.2f);
        row(place(44.f, wall(44.f, false)), place(85.55f, wall(85.55f, false)), {6.4f, 8.1f, 5.6f, 7.4f, 6.0f, 7.8f}, 6, 4.8f);
        row(place(85.55f, wall(85.55f, true)), place(45.f, wall(45.f, true)), {7.6f, 5.8f, 7.9f, 6.3f, 5.6f, 7.2f}, 12, 4.4f);
        row(place(44.2f, wall(44.2f, true)), place(.25f, wall(.25f, true)), {6.0f, 7.8f, 6.4f, 5.6f, 8.0f, 6.6f}, 18, 4.6f);
        endWall(0, 1, 1.45f);
        endWall(85.8f, -1, 1.22f);
        passage(-13.5f, 0, 1.45f);
        passage(85.8f, 100.1f, 1.22f);
        front(place(-13.8f, .32f), -way, 10.1f, 7.3f, false);
        front(place(100.4f, -.30f), way, 6.5f, 6.5f, true);
    }

  private:
    const Ground &ground;
    const Font &font;
    Mesh &far, &near;
    static constexpr P foot{356.3f, -535.3f}, way{.3774f, -.9260f}, east{.9260f, .3774f}; // the lane runs from the foot along way
    static P place(float s, float z) { return foot + way * s + east * z; }
    // Where the walls stand beside the axis, from the outlines on the map.
    static float wall(float s, bool right) {
        auto line = [&](float s0, float z0, float s1, float z1) { return z0 + (z1 - z0) * (s - s0) / (s1 - s0); };
        if (right) return s < 44.6f ? line(-11.1f, 3.54f, 42.9f, 3.f) : line(46.1f, 2.7f, 85.8f, 2.06f);
        return s < 43.6f ? line(-11.25f, -3.f, 43.1f, -1.9f) : line(44.5f, -2.1f, 85.7f, -2.66f);
    }
    float level(P p) const { return ground.surface(p.x, p.y) + .025f; }

    static constexpr V cream{.965f, .888f, .72f}, pale{.975f, .915f, .775f}, carved{.945f, .885f, .735f}, oak{.285f, .232f, .208f},
        iron{.11f, .11f, .118f}, clay{.80f, .66f, .60f}, white{1, 1, 1}, gold{.86f, .66f, .28f}, brass{.80f, .62f, .32f};

    static Builder &coat(Builder &m, V colour, int layer, int finish = Matte) { return m.paint(colour * .786f, finish, layer); }
    static Builder &bare(Builder &m, V colour, int finish = Matte) { return m.paint(colour, finish); }
    static Builder &wood(Builder &m, V colour = oak) { return coat(m, colour, Adzed); }
    static void face(Builder &m, float x0, float x1, float y0, float y1, float z) { m.quad({x0, y0, z}, {x1, y0, z}, {x1, y1, z}, {x0, y1, z}, x0, y0); }
    // A box by its edges, with the picture running on from its neighbours.
    static void slab(Builder &m, float x0, float x1, float y0, float y1, float z0, float z1, const char *skip = "nb") {
        auto use = [&](char f) { return !strchr(skip, f); };
        face(m, x0, x1, y0, y1, z1);
        if (use('n')) m.quad({x1, y0, z0}, {x0, y0, z0}, {x0, y1, z0}, {x1, y1, z0}, x0, y0);
        if (use('e')) m.quad({x1, y0, z1}, {x1, y0, z0}, {x1, y1, z0}, {x1, y1, z1}, z0, y0);
        if (use('w')) m.quad({x0, y0, z0}, {x0, y0, z1}, {x0, y1, z1}, {x0, y1, z0}, z0, y0);
        if (use('t')) m.quad({x0, y1, z1}, {x1, y1, z1}, {x1, y1, z0}, {x0, y1, z0}, x0, z0);
        if (use('b')) m.quad({x0, y0, z0}, {x1, y0, z0}, {x1, y0, z1}, {x0, y0, z1}, x0, z0);
    }
    // A frame of its own on a slanting face: from a local point along a local direction.
    static Builder turned(const Builder &m, V at, P d) {
        Builder q(m.out);
        d = simd_normalize(d);
        V e = m.ex * d.x + m.ez * d.y;
        q.along(m.world(at), P{e.x, e.z});
        return q;
    }
    // A timber from p to q in the plane of a wall, w wide, standing out from z0 to z1. Its grain runs along it.
    static void beam(Builder &m, P p, P q, float w, float z0, float z1, bool ends = false) {
        P d = q - p;
        float l = simd_length(d);
        if (l < .01f) return;
        d /= l;
        P u{-d.y, d.x}, a = p + u * (w / 2), b = p - u * (w / 2), c = q - u * (w / 2), e = q + u * (w / 2);
        float v = p.x * 3.1f + p.y * 1.7f, s = p.x * .37f + p.y * .61f;
        auto four = [&](V n, V p0, V p1, V p2, V p3, float w0) {
            m.vertex(p0, n, s, v); m.vertex(p1, n, s, v + l); m.vertex(p2, n, s + w0, v + l);
            m.vertex(p0, n, s, v); m.vertex(p2, n, s + w0, v + l); m.vertex(p3, n, s + w0, v);
        };
        auto at = [](P t, float z) { return V{t.x, t.y, z}; };
        four(V{0, 0, 1}, at(b, z1), at(c, z1), at(e, z1), at(a, z1), w);
        four(V{-u.x, -u.y, 0}, at(b, z0), at(c, z0), at(c, z1), at(b, z1), z1 - z0);
        four(V{u.x, u.y, 0}, at(a, z1), at(e, z1), at(e, z0), at(a, z0), z1 - z0);
        if (ends) {
            m.quad({b.x, b.y, z0}, {b.x, b.y, z1}, {a.x, a.y, z1}, {a.x, a.y, z0});
            m.quad({c.x, c.y, z1}, {c.x, c.y, z0}, {e.x, e.y, z0}, {e.x, e.y, z1});
        }
    }
    static void ball(Builder &m, V c, float r, int sides = 7, int rows = 4, float squash = 1) {
        std::vector<P> q;
        for (int k = 0; k <= rows; ++k) { float a = pi * (float(k) / rows - .5f); q.push_back(P{std::max(0.f, cosf(a)) * r, c.y + sinf(a) * r * squash}); }
        m.lathe(c.x, c.z, q, sides);
    }
    // A line of short tubes through points.
    static void wire(Builder &m, const std::vector<V> &q, float r, int sides = 5) { for (size_t k = 0; k + 1 < q.size(); ++k) m.tube(q[k], q[k + 1], r, r, sides); }
    static void curl(Builder &m, V at, V right, float r, float from, float turns, float thick) {
        std::vector<V> q;
        for (int k = 0; k <= 12; ++k) { float t = k / 12.f, a = from + turns * 2 * pi * t; q.push_back(at + (right * cosf(a) + V{0, 1, 0} * sinf(a)) * (r * (1 - .62f * t))); }
        wire(m, q, thick, 4);
    }
    // A band of carved foliage, one scroll high.
    static void frieze(Builder &m, V colour, float x0, float x1, float y0, float y1, float z, int finish = Matte) {
        coat(m, colour, Carving, finish);
        float k = .3f / (y1 - y0), v = floorf(x0) * .3f;
        V n{0, 0, 1};
        auto put = [&](float x, float y) { m.vertex({x, y, z}, n, x * k, v + (y - y0) * k); };
        put(x0, y0); put(x1, y0); put(x1, y1); put(x0, y0); put(x1, y1); put(x0, y1);
    }
    // A carved bracket under something that stands out: its front swings in towards the wall.
    static void bracket(Builder &m, float x, float top, float z0, float out, float high, float w = .15f) {
        constexpr int n = 6;
        P q[n + 1];
        for (int k = 0; k <= n; ++k) { float t = float(k) / n; q[k] = P{z0 + out * (powf(1 - t, 1.5f) + .16f * sinf(t * 2 * pi)), top - high * t}; }
        for (int k = 0; k < n; ++k) {
            P a = q[k], b = q[k + 1];
            m.quad({x - w / 2, b.y, b.x}, {x + w / 2, b.y, b.x}, {x + w / 2, a.y, a.x}, {x - w / 2, a.y, a.x});
            for (float s : {-1.f, 1.f}) m.quad({x + s * w / 2, b.y, z0}, {x + s * w / 2, b.y, b.x}, {x + s * w / 2, a.y, a.x}, {x + s * w / 2, a.y, z0});
        }
    }

    // Leaded casements between dark mullions, set on the wall at z. Some stand open.
    void casement(Builder &m, float x0, float x1, float y0, float y1, float z, int count, Dice &dice, float ajar = .10f, int pattern = 0) {
        const float w = (x1 - x0) / count, f = .075f;
        wood(m);
        beam(m, {x0 - f / 2, y0 - f / 2}, {x1 + f / 2, y0 - f / 2}, f, z - .02f, z + .085f, true);
        beam(m, {x0 - f / 2, y1 + f / 2}, {x1 + f / 2, y1 + f / 2}, f, z - .02f, z + .075f, true);
        for (int k = 0; k <= count; ++k) beam(m, {x0 + w * k, y0}, {x0 + w * k, y1}, k % count ? .055f : f, z - .02f, z + .065f);
        const bool blinds = dice() < .34f;
        for (int k = 0; k < count; ++k) {
            float a = x0 + w * k + .03f, b = a + w - .06f, tone = dice();
            V behind = blinds ? V{.86f, .79f, .61f} * (.86f + .2f * tone) : V{.21f, .215f, .20f} * (.8f + .5f * tone);
            const bool open = dice() < ajar, left = dice() < .5f;
            const float turn = open ? dice.range(.6f, 1.3f) : 0, off = open ? 0 : .012f;
            if (open) { bare(m, V{.06f, .055f, .05f}); face(m, a, b, y0, y1, z + .006f); }
            Builder q = !open ? turned(m, {a, 0, z}, P{1, 0})
                        : left ? turned(m, {a, 0, z + .05f}, P{cosf(turn), sinf(turn)})
                               : turned(m, {b - cosf(turn) * (b - a), 0, z + .05f + sinf(turn) * (b - a)}, P{cosf(turn), -sinf(turn)});
            const float W = b - a, r = .032f;
            q.paint(behind, Leaded, pattern);
            q.quad({0, y0, off}, {W, y0, off}, {W, y1, off}, {0, y1, off}, a, y0);
            bare(q, oak * .95f, Satin);
            for (float x : {r / 2, W - r / 2}) beam(q, {x, y0}, {x, y1}, r, off - .02f, off + .022f);
            for (float y : {y0 + r / 2, y1 - r / 2}) beam(q, {0, y}, {W, y}, r, off - .02f, off + .022f);
        }
    }
    // Glass alone, for slanting faces.
    static void leads(Builder &m, float x0, float x1, float y0, float y1, float z, V behind, int pattern = 0) {
        m.paint(behind, Leaded, pattern);
        face(m, x0, x1, y0, y1, z);
    }
    static void sill(Builder &m, float x0, float x1, float y, float z) { coat(m, white, CourtBrick); slab(m, x0 - .06f, x1 + .06f, y - .16f, y, z - .02f, z + .10f, "n"); }

    // One storey of timber framing around a window, on stucco. Everything stands on the wall at z.
    void timbers(Builder &m, float x0, float x1, float y0, float y1, float z, P window, float sillY, float headY, int style) {
        const float t = z + .055f, b = z - .01f;
        wood(m);
        auto post = [&](float x, float w, float a, float e) { beam(m, {x, a}, {x, e}, w, b, t); };
        beam(m, {x0, y0 + .10f}, {x1, y0 + .10f}, .20f, b, t + .02f, true);
        beam(m, {x0, y1 - .09f}, {x1, y1 - .09f}, .18f, b, t + .015f, true);
        post(x0 + .11f, .22f, y0 + .2f, y1 - .18f); post(x1 - .11f, .22f, y0 + .2f, y1 - .18f);
        auto side = [&](float a, float e) { // what is left between the corner post and the window
            const float w = e - a;
            if (w < .25f) return;
            const float mid = sillY - .06f;
            beam(m, {a, mid}, {e, mid}, .13f, b, t - .004f);
            int n = std::max(1, int(lroundf(w / .82f)));
            for (int k = 1; k < n; ++k) post(a + w * k / n, .13f, y0 + .2f, y1 - .18f);
            for (int k = 0; k < n; ++k) {
                float l = a + w * k / n + .06f, r = a + w * (k + 1) / n - .06f, lo = y0 + .2f, hi = y1 - .18f;
                switch ((style + k) % 4) {
                case 0: // a pair that leans on the post
                    beam(m, {l, mid + .06f}, {r, hi}, .12f, b, t - .010f); break;
                case 1: // crossed
                    beam(m, {l, lo}, {r, mid - .06f}, .11f, b, t - .010f); beam(m, {l, mid - .06f}, {r, lo}, .11f, b, t - .014f); break;
                case 2: { // bowed
                    P p{l, mid + .06f};
                    for (int i = 1; i <= 5; ++i) { float s = i / 5.f; P q{l + (r - l) * powf(s, 1.7f), mid + .06f + (hi - mid - .06f) * s}; beam(m, p, q, .12f, b, t - .010f); p = q; }
                    beam(m, {l, lo}, {r, mid - .06f}, .11f, b, t - .010f);
                    break;
                }
                default: beam(m, {(l + r) / 2, lo}, {(l + r) / 2, hi}, .11f, b, t - .010f);
                }
            }
        };
        if (window.y > window.x) {
            side(x0 + .22f, window.x - .16f);
            side(window.y + .16f, x1 - .22f);
            for (float x : {window.x - .115f, window.y + .115f}) post(x, .13f, y0 + .2f, y1 - .18f);
            beam(m, {window.x - .05f, sillY - .12f}, {window.y + .05f, sillY - .12f}, .13f, b, t);
            if (headY < y1 - .32f) beam(m, {window.x - .05f, headY + .13f}, {window.y + .05f, headY + .13f}, .13f, b, t);
            // Short studs or quatrefoils under the window.
            const float w = window.y - window.x, lo = y0 + .2f, hi = sillY - .19f;
            int n = std::max(2, int(lroundf(w / .44f)));
            if (hi - lo > .25f)
                for (int k = 0; k < n; ++k) {
                    float a = window.x + w * k / n, e = a + w / n;
                    if (k) post(a, .10f, lo, hi);
                    if (style % 2) { P c{(a + e) / 2, (lo + hi) / 2}; float r = std::min(e - a - .1f, hi - lo) * .5f; for (int i = 0; i < 4; ++i) { float u = pi / 4 + i * pi / 2; beam(m, c + P{cosf(u), sinf(u)} * r * 1.15f, c + P{cosf(u), sinf(u)} * r * .55f, .10f, b, t - .012f); } }
                }
        } else side(x0 + .22f, x1 - .22f);
    }
    // Dark boards that overlap downwards.
    static void boards(Builder &m, float x0, float x1, float y0, float y1, float z) {
        coat(m, oak * 1.12f, Timber);
        int n = std::max(1, int(lroundf((y1 - y0) / .16f)));
        float h = (y1 - y0) / n;
        for (int k = 0; k < n; ++k) {
            float y = y0 + h * k;
            m.quad({x0, y, z + .04f}, {x1, y, z + .04f}, {x1, y + h, z + .008f}, {x0, y + h, z + .008f}, y * 3, x0);
            m.quad({x0, y, z}, {x1, y, z}, {x1, y, z + .04f}, {x0, y, z + .04f});
        }
    }
    // A bay of leaded lights that hangs on the wall, with boards above and below: one storey or two.
    void oriel(Builder &m, float x, float half, float y0, float y1, float z, float out, int storeys, Dice &dice) {
        const float cut = std::min(.34f, half * .45f), H = (y1 - y0) / storeys;
        const P plan[] = {{x - half, z}, {x - half + cut, z + out}, {x + half - cut, z + out}, {x + half, z}};
        for (int side = 0; side < 3; ++side) {
            P a = plan[side], b = plan[side + 1], d = b - a;
            float w = simd_length(d);
            Builder q = turned(m, {a.x, 0, a.y}, d);
            for (int s = 0; s < storeys; ++s) {
                float lo = y0 + H * s, g0 = lo + H * .30f, g1 = lo + H * .86f;
                boards(q, 0, w, lo, g0 - .08f, 0);
                boards(q, 0, w, g1 + .08f, lo + H, 0);
                casement(q, .06f, w - .06f, g0, g1, -.02f, side == 1 ? std::max(2, int(lroundf(w / .5f))) : 1, dice, side == 1 ? .08f : 0);
            }
        }
        // It narrows to a point on the wall below, and has a leaded lid.
        wood(m);
        const P c{x, z};
        for (int side = 0; side < 3; ++side) {
            P a = plan[side], b = plan[side + 1], s = c + (a - c) * .25f, e = c + (b - c) * .25f;
            m.quad({s.x, y0 - out * 1.1f, s.y}, {e.x, y0 - out * 1.1f, e.y}, {b.x, y0, b.y}, {a.x, y0, a.y});
        }
        coat(m, V{.50f, .50f, .52f}, Roofing);
        const float grow = 1.1f;
        for (int side = 0; side < 3; ++side) {
            P a = c + (plan[side] - c) * grow, b = c + (plan[side + 1] - c) * grow;
            m.quad({a.x, y1, a.y}, {b.x, y1, b.y}, {c.x + (b.x - c.x) * .5f, y1 + .34f, z}, {c.x + (a.x - c.x) * .5f, y1 + .34f, z});
        }
    }
    // Iron lantern with amber panes, its top at y, hanging clear of the wall.
    void lantern(Builder &m, float x, float y, float z, float k = 1, bool arm = true) {
        bare(m, iron, Satin);
        if (arm) { m.tube({x, y + .10f * k, z - .26f * k}, {x, y + .10f * k, z}, .012f, .012f, 5); curl(m, {x, y - .02f, z - .15f * k}, {0, 0, 1}, .10f * k, .4f, .8f, .008f); }
        m.lathe(x, z, {P{.012f * k, y + .12f * k}, P{.016f * k, y + .02f * k}, P{.135f * k, y - .16f * k}, P{.105f * k, y - .175f * k}}, 6);
        for (int i = 0; i < 6; ++i) { float a = i * pi / 3; m.tube({x + cosf(a) * .100f * k, y - .17f * k, z + sinf(a) * .100f * k}, {x + cosf(a) * .072f * k, y - .42f * k, z + sinf(a) * .072f * k}, .008f * k, .008f * k, 4); }
        m.lathe(x, z, {P{.085f * k, y - .415f * k}, P{.080f * k, y - .44f * k}, P{.02f, y - .47f * k}, P{.012f, y - .54f * k}, P{0, y - .555f * k}}, 6);
        m.paint(V{1.f, .70f, .34f}, Lamp).lathe(x, z, {P{.094f * k, y - .172f * k}, P{.068f * k, y - .418f * k}}, 6);
    }
    // A board that hangs across the lane from an iron arm. Both faces carry the same words.
    void hanging(Builder &m, float x, float y, float z, const std::string &one, const std::string &two, float w = 1.02f, V board = {.10f, .10f, .115f}, V ink = {.80f, .70f, .46f}) {
        const float h = two.empty() ? .30f : .46f, c = z + .12f + w / 2;
        bare(m, iron, Satin);
        m.tube({x, y + .16f, z - .02f}, {x, y + .16f, c + w / 2 + .10f}, .015f, .015f, 6);
        m.lathe(x, c + w / 2 + .14f, {P{0, y + .10f}, P{.035f, y + .16f}, P{0, y + .22f}}, 6);
        curl(m, {x, y + .29f, z + .16f}, {0, 0, 1}, .13f, -1.4f, .9f, .009f);
        wire(m, {V{x, y + .60f, z}, V{x, y + .45f, z + .22f}, V{x, y + .17f, z + w * .75f}}, .009f, 4);
        for (float s : {-.38f, .38f}) m.tube({x, y + .16f, c + s * w}, {x, y - .01f, c + s * w}, .006f, .006f, 4);
        bare(m, board, Satin).box(x, y - h, c, .035f, h, w);
        bare(m, ink * .8f, Satin);
        for (float s : {-1.f, 1.f}) for (float q : {0.f, 1.f}) m.box(x + s * .0185f, y - h + .022f + q * (h - .052f), c, .004f, .008f, w - .06f, s > 0 ? "w" : "e");
        for (float s : {-1.f, 1.f}) {
            V right = m.ez * -s, up{0, 1, 0};
            float size = two.empty() ? .15f : .135f;
            auto put = [&](const std::string &t, float at) { font.write(near, Font::gothic(t), m.world({x + s * .021f, at, c}), right, up, size, ink, 0, .5f, w - .14f); };
            if (two.empty()) put(one, y - h / 2 - size * .5f);
            else { put(one, y - .205f); put(two, y - .395f); }
        }
    }
    // The tenants' board, higher up.
    void directory(Builder &m, float x, float y, float z, int seed) {
        static const char *trades[] = {"Goldsmith", "Tailor", "Watch Repairs", "Dressmaker", "Engraver", "Photographer", "Violin Maker", "Stamps & Coins", "Bookbinder", "Milliner"};
        const float w = .86f, h = .92f, c = z + .22f + w / 2;
        bare(m, iron, Satin);
        m.tube({x, y + .16f, z}, {x, y + .16f, c + w / 2 + .16f}, .018f, .018f, 6);
        curl(m, {x, y + .22f, c + w / 2 + .14f}, {0, 0, 1}, .06f, -1.5f, .9f, .010f);
        for (float s : {-.4f, .4f}) m.tube({x, y + .16f, c + s * w}, {x, y - .01f, c + s * w}, .007f, .007f, 4);
        bare(m, V{.115f, .125f, .15f}, Satin).box(x, y - h, c, .045f, h, w);
        m.triangle({x, y - h, c - w * .3f}, {x, y - h, c + w * .3f}, {x, y - h - .13f, c}, P{0, 0}, P{1, 0}, P{0, 1});
        for (float s : {-1.f, 1.f}) {
            V right = m.ez * -s;
            for (int k = 0; k < 4; ++k) {
                font.write(near, trades[(seed * 3 + k * 7) % 10], m.world({x + s * .026f, y - .20f - k * .20f, c}), right, {0, 1, 0}, .055f, gold, 0, .5f, w - .1f);
                font.write(near, k < 2 ? "FIRST FLOOR" : "SECOND FLOOR", m.world({x + s * .026f, y - .265f - k * .20f, c}), right, {0, 1, 0}, .026f, gold * .8f, 0, .5f, w - .1f);
            }
        }
    }
    // A cloth banner across the lane.
    void banner(Builder &m, float x, float y, float z, int seed) {
        const float w = .92f, h = 2.05f, c = z + .34f + w / 2;
        bare(m, iron, Satin);
        for (float q : {0.f, 1.f}) { float at = y - q * h; m.tube({x, at, z}, {x, at, c + w / 2 + .12f}, .015f, .015f, 6); m.lathe(x, c + w / 2 + .17f, {P{0, at - .07f}, P{.032f, at}, P{0, at + .07f}}, 6); }
        curl(m, {x, y + .17f, z + .22f}, {0, 0, 1}, .16f, -1.5f, 1.f, .010f);
        constexpr int n = 6;
        for (int i = 0; i < n; ++i) for (int j = 0; j < 3; ++j) {
            auto at = [&](int a, int b) { float u = float(a) / n, v = b / 3.f; return V{x + .035f * sinf(u * 5 + v * 3 + seed) * sinf(v * pi), y - .03f - v * (h - .06f), c + (u - .5f) * w}; };
            coat(m, V{.70f, .68f, .70f} * (.92f + .1f * float(j % 2)), Render, Matte);
            m.quad(at(i, j + 1), at(i + 1, j + 1), at(i + 1, j), at(i, j));
        }
        for (float s : {-1.f, 1.f}) {
            V right = m.ez * -s, up{0, 1, 0};
            const float o = x + s * .045f;
            font.write(near, Font::gothic("London"), m.world({o, y - .42f, c}), right, up, .20f, {.10f, .09f, .10f}, 0, .5f, w - .12f);
            font.write(near, Font::gothic("Court"), m.world({o, y - .70f, c}), right, up, .20f, {.10f, .09f, .10f}, 0, .5f, w - .12f);
            font.write(near, "1937", m.world({o, y - 1.88f, c}), right, up, .10f, {.10f, .09f, .10f});
            Builder q = turned(m, {o, 0, c}, P{0, -s});
            shield(q, 0, y - 1.62f, .012f, .58f, seed % 4 == 3 ? 3 : 0);
        }
    }
    // Arms on a shield: 0 London's cross and sword, 1 a black lion on gold, 2 gold on black, 3 red on gold, 4 the plain cross.
    static void shield(Builder &m, float x, float y, float z, float w, int arms) {
        const float h = w * 1.18f;
        auto outline = [&](float k) {
            std::vector<P> q;
            for (int i = 0; i <= 6; ++i) { float t = i / 6.f; q.push_back(P{x + w * .5f * k * powf(sinf(t * pi / 2), .62f), y + h * (.5f - .5f * k) + h * k * powf(t, 1.6f) * .62f}); }
            q.push_back(P{x + w * .5f * k, y + h * (.5f + .5f * k)});
            size_t n = q.size();
            for (size_t i = n; i-- > 1;) q.push_back(P{2 * x - q[i].x, q[i].y});
            return q;
        };
        auto fill = [&](const std::vector<P> &q, float zz) { P c{x, y + h * .6f}; for (size_t i = 0; i < q.size(); ++i) { P a = q[i], b = q[(i + 1) % q.size()]; m.triangle({c.x, c.y, zz}, {a.x, a.y, zz}, {b.x, b.y, zz}, P{0, 0}, P{1, 0}, P{0, 1}); } };
        const V field = arms == 1 || arms == 3 ? V{.84f, .66f, .30f} : arms == 2 ? V{.09f, .09f, .10f} : V{.86f, .86f, .88f};
        bare(m, V{.12f, .12f, .13f}, Satin); fill(outline(1.12f), z);
        bare(m, field, Satin); fill(outline(1), z + .018f);
        const V red{.76f, .10f, .10f};
        if (arms == 0 || arms == 4) {
            bare(m, red, Satin);
            m.box(x, y + h * .10f, z + .026f, w * .17f, h * .88f, .012f); m.box(x, y + h * .52f, z + .026f, w * .94f, h * .16f, .012f);
            if (arms == 0) { m.box(x - w * .27f, y + h * .74f, z + .026f, w * .05f, h * .22f, .012f); m.box(x - w * .27f, y + h * .80f, z + .026f, w * .15f, h * .035f, .012f); }
        } else {
            // A lion on its hind legs, in flat strokes with round ends: x, y and half the width in a box of side one.
            bare(m, arms == 3 ? red : arms == 1 ? V{.07f, .07f, .08f} : V{.84f, .66f, .30f}, Satin);
            struct Dab { float x, y, z; };
            using Stroke = std::vector<Dab>;
            static const std::vector<Stroke> lion = {
                {{.605f, .40f, .080f}, {.585f, .47f, .070f}, {.555f, .55f, .062f}, {.505f, .63f, .082f}, {.465f, .70f, .105f}, {.455f, .79f, .115f}, {.440f, .87f, .090f}},
                {{.440f, .89f, .066f}, {.360f, .885f, .045f}, {.300f, .875f, .030f}}, {{.385f, .860f, .030f}, {.310f, .835f, .018f}}, {{.470f, .96f, .026f}, {.495f, 1.f, .008f}},
                {{.450f, .72f, .055f}, {.330f, .715f, .042f}, {.245f, .79f, .032f}, {.185f, .80f, .034f}, {.140f, .835f, .010f}}, {{.185f, .80f, .030f}, {.125f, .795f, .009f}}, {{.185f, .80f, .030f}, {.140f, .755f, .009f}},
                {{.450f, .64f, .055f}, {.330f, .585f, .040f}, {.235f, .625f, .030f}, {.170f, .61f, .034f}, {.115f, .64f, .010f}}, {{.170f, .61f, .030f}, {.105f, .60f, .009f}}, {{.170f, .61f, .030f}, {.125f, .565f, .009f}},
                {{.610f, .38f, .088f}, {.480f, .315f, .062f}, {.420f, .235f, .036f}, {.345f, .20f, .034f}, {.290f, .225f, .010f}}, {{.345f, .20f, .030f}, {.280f, .185f, .009f}}, {{.345f, .20f, .030f}, {.300f, .150f, .009f}},
                {{.625f, .38f, .080f}, {.640f, .27f, .062f}, {.585f, .175f, .036f}, {.600f, .09f, .034f}, {.520f, .055f, .034f}, {.465f, .075f, .010f}}, {{.520f, .055f, .030f}, {.455f, .035f, .009f}},
                {{.665f, .40f, .026f}, {.745f, .345f, .020f}, {.820f, .375f, .019f}, {.835f, .465f, .019f}, {.775f, .545f, .019f}, {.755f, .635f, .019f}, {.810f, .715f, .022f}, {.850f, .80f, .046f}, {.835f, .875f, .010f}}, {{.850f, .80f, .030f}, {.905f, .845f, .008f}}};
            const float size = w * .84f, zz = z + .026f;
            auto at = [&](float u, float v) { return V{x + (u - .47f) * size, y + h * .17f + v * size, zz}; };
            for (const Stroke &q : lion) for (size_t i = 0; i < q.size(); ++i) {
                const int n = q[i].z > .03f ? 10 : 6;
                for (int k = 0; k < n; ++k) { float a = k * 2 * pi / n, b = (k + 1) * 2 * pi / n; m.triangle(at(q[i].x, q[i].y), at(q[i].x + cosf(a) * q[i].z, q[i].y + sinf(a) * q[i].z), at(q[i].x + cosf(b) * q[i].z, q[i].y + sinf(b) * q[i].z), P{0, 0}, P{1, 0}, P{0, 1}); }
                if (i + 1 == q.size()) break;
                P d = simd_normalize(P{q[i + 1].x - q[i].x, q[i + 1].y - q[i].y}), u{d.y, -d.x}; // to the right of the way
                m.quad(at(q[i].x + u.x * q[i].z, q[i].y + u.y * q[i].z), at(q[i + 1].x + u.x * q[i + 1].z, q[i + 1].y + u.y * q[i + 1].z), at(q[i + 1].x - u.x * q[i + 1].z, q[i + 1].y - u.y * q[i + 1].z), at(q[i].x - u.x * q[i].z, q[i].y - u.y * q[i].z));
            }
        }
    }
    // Navy and white stripes on an iron frame, from the wall at y down to the edge above people's heads.
    void awning(Builder &m, float x0, float x1, float y, float z, float out = 1.16f, float fall = .80f) {
        const float drop = .17f;
        m.paint(white, Awning);
        const V n{0, 0, 1};
        const float e = y - fall, f = z + out + .004f;
        const int count = std::max(1, int(lroundf((x1 - x0) / .168f)));
        const float w = (x1 - x0) / count, wide = count * .168f, deep = hypotf(out, fall);
        const V up = simd_normalize(V{0, out, fall}), c[] = {{x0, y - fall, z + out}, {x1, y - fall, z + out}, {x1, y, z}, {x0, y, z}};
        const P t[] = {{0, 0}, {wide, 0}, {wide, deep}, {0, deep}};
        for (int i : {0, 1, 2, 0, 2, 3}) m.vertex(c[i], up, t[i].x, t[i].y);
        for (int k = 0; k < count; ++k) {
            float a = x0 + w * k, b = a + w, ua = k * .168f, ub = ua + .168f;
            V p[] = {{a, e, f}, {a, e - drop * .62f, f}, {a + w * .22f, e - drop * .92f, f}, {a + w * .5f, e - drop, f}, {b - w * .22f, e - drop * .92f, f}, {b, e - drop * .62f, f}, {b, e, f}};
            float u[] = {ua, ua, ua + .037f, ua + .084f, ub - .037f, ub, ub};
            for (int i = 1; i < 6; ++i) { m.vertex(p[0], n, u[0], 0); m.vertex(p[i], n, u[i], .1f); m.vertex(p[i + 1], n, u[i + 1], .1f); }
        }
        // Rods, and spear heads where they meet the front rail.
        bare(m, iron, Satin);
        m.tube({x0 - .16f, e, z + out}, {x1 + .16f, e, z + out}, .014f, .014f, 5);
        for (float s : {0.f, 1.f}) {
            float x = s ? x1 - .06f : x0 + .06f, o = s ? 1.f : -1.f;
            m.tube({x, y - fall - .12f, z}, {x, e, z + out}, .013f, .013f, 5);
            m.tube({x, y, z}, {x, e, z + out}, .011f, .011f, 5);
            V tip{s ? x1 + .16f : x0 - .16f, e, z + out};
            m.tube(tip, tip + V{o * .09f, 0, 0}, .045f, .002f, 4); m.tube(tip, tip - V{o * .05f, 0, 0}, .045f, .012f, 4);
            m.tube({x, e, z + out}, {x, e, z + out + .16f}, .012f, .012f, 4);
            m.tube({x, e, z + out + .16f}, {x, e, z + out + .26f}, .04f, .002f, 4);
        }
    }

    // Shops ----------------------------------------------------------------------------------------------------------
    enum Trade { Jeweller, Gifts, Clothes, Toys, Tea, Watches, Books, Leather, Hats, China, Sweets, TradeCount };
    struct Firm { const char *one, *two; Trade trade; };
    static const Firm &firm(int k) {
        static const Firm list[] = {
            {"The Watch", "House", Watches}, {"Fine Leather", "", Leather}, {"Old Perth", "Books", Books}, {"Gifts", "", Gifts}, {"Teas & Coffees", "", Tea}, {"Court", "Jeweller", Jeweller},
            {"Toys & Bears", "", Toys}, {"The Tailor", "", Clothes}, {"China & Glass", "", China}, {"Opals", "", Jeweller}, {"Woollens", "", Clothes}, {"Sweets", "", Sweets},
            {"Swan River", "Gifts", Gifts}, {"The Hatter", "", Hats}, {"Silversmith", "", Jeweller}, {"Linen & Lace", "", Clothes}, {"The Tea", "Room", Tea}, {"Antiques", "", China},
            {"Ye Olde", "Bookshop", Books}, {"Souvenirs", "", Gifts}, {"Boots & Bags", "", Leather}, {"Clocks", "", Watches}, {"The Glove", "Shop", Clothes}, {"Gems", "", Jeweller}};
        return list[k % 24];
    }
    static V dye(Dice &dice, float bright = .62f) {
        float h = dice() * 6, s = dice.range(.15f, .62f), v = bright * dice.range(.55f, 1.25f), f = h - floorf(h);
        V c;
        switch (int(h)) {
        case 0: c = {1, f, 0}; break;
        case 1: c = {1 - f, 1, 0}; break;
        case 2: c = {0, 1, f}; break;
        case 3: c = {0, 1 - f, 1}; break;
        case 4: c = {f, 0, 1}; break;
        default: c = {1, 0, 1 - f};
        }
        return (V{1, 1, 1} * (1 - s) + c * s) * v;
    }
    static V cover(Dice &dice) { // the back of a book
        static const V list[] = {{.42f, .10f, .10f}, {.12f, .17f, .30f}, {.14f, .25f, .18f}, {.36f, .24f, .15f}, {.70f, .64f, .50f}, {.52f, .44f, .30f}, {.10f, .10f, .12f}, {.24f, .30f, .38f}, {.55f, .22f, .12f}, {.80f, .78f, .72f}};
        return list[dice.below(10)] * dice.range(.8f, 1.15f);
    }
    // Everything drawn since `from` lies behind glass at z: bake the lamps over it, and note how far behind it is.
    void behindGlass(const Builder &m, Mesh &mesh, size_t from, float z, float x0, float x1, float high, V warm, float power = 1) {
        const V n = m.ez;
        float a = atan2f(n.z, n.x);
        const float turn = float((int(lroundf(a * 512 / pi)) + 1024) % 1024);
        int count = std::max(1, int(lroundf((x1 - x0) / .85f)));
        for (size_t i = from; i < mesh.size(); ++i) {
            Vert &v = mesh[i];
            V q = V{v.x, v.y, v.z} - m.origin, p{simd_dot(q, m.ex), q.y, simd_dot(q, m.ez)}, w{v.nx, v.ny, v.nz}, k{simd_dot(w, m.ex), w.y, simd_dot(w, m.ez)};
            int data = int(v.param + .5f);
            float e = .13f + .07f * std::max(k.z, 0.f);
            if (data / 32 != Lamp) {
                for (int s = 0; s < count; ++s) for (float back : {.32f, 1.35f}) {
                    V l = V{x0 + (x1 - x0) * (s + .5f) / count, high, z - back} - p;
                    float r2 = simd_dot(l, l);
                    e += std::max(0.f, simd_dot(k, l) / sqrtf(r2) * .85f + .15f) * .62f / (.45f + r2) * (back > 1 ? .7f : 1.f);
                }
                e = std::min(e, 1.5f) * power;
                v.r *= sqrtf(e * warm.x); v.g *= sqrtf(e * warm.y); v.b *= sqrtf(e * warm.z);
            }
            v.param = code(data % 32, Shown);
            v.aux = -16 * turn - std::clamp(z - p.z, 0.f, 2.45f); // below zero: large numbers mean a car on the Narrows Bridge
        }
    }
    static void garment(Builder &m, V at, V c, float k = 1, float swing = 0) { // on a rail along x: seen from its sleeve
        // Strips from the front hem to the back one, each with its own fold. rows: how far out, top and bottom.
        const float out[] = {-.235f, -.19f, -.12f, -.05f, .05f, .12f, .19f, .235f}, top[] = {-.10f, -.055f, -.03f, .0f, .0f, -.03f, -.055f, -.10f}, low[] = {-.34f, -.74f, -.76f, -.75f, -.75f, -.76f, -.74f, -.34f};
        const float t = .016f, cs = cosf(swing), sn = sinf(swing);
        bare(m, c, Matte);
        auto p = [&](int i, bool under, float s) { float z = out[i] * k, y = (under ? low[i] : top[i]) * k, wave = (i % 2 ? .010f : -.008f) * (under ? 1.6f : .3f), x = s * t + wave; return at + V{x * cs - z * sn, y, x * sn + z * cs}; };
        for (float s : {-1.f, 1.f}) for (int i = 0; i < 7; ++i) {
            auto fold = [&](int j) { return simd_normalize(V{s * cs, .05f, s * sn} + V{-sn, 0, cs} * ((j % 2 ? .55f : -.55f) * s)); };
            V a = p(i, true, s), b = p(i + 1, true, s), e = p(i + 1, false, s), f = p(i, false, s), n0 = fold(i), n1 = fold(i + 1);
            m.vertex(a, n0, 0, 0); m.vertex(b, n1, 1, 0); m.vertex(e, n1, 1, 1); m.vertex(a, n0, 0, 0); m.vertex(e, n1, 1, 1); m.vertex(f, n0, 0, 1);
        }
        for (int i : {0, 7}) m.quad(p(i, true, -1), p(i, true, 1), p(i, false, 1), p(i, false, -1));
        for (int i = 0; i < 7; ++i) m.quad(p(i, false, -1), p(i, false, 1), p(i + 1, false, 1), p(i + 1, false, -1));
        // Long sleeves that hang from the shoulders, a neckline, and a buttoned front on the side towards the street.
        auto w = [&](float x, float y, float z) { return at + V{x * cs - z * k * sn, y * k, x * sn + z * k * cs}; };
        for (float s : {-1.f, 1.f}) {
            const V q[] = {w(0, -.085f, s * .185f), w(.006f, -.20f, s * .238f), w(-.004f, -.38f, s * .262f), w(.004f, -.60f, s * .252f)};
            const float r[] = {.040f, .046f, .040f, .033f};
            for (int i = 0; i < 3; ++i) m.tube(q[i], q[i + 1], r[i] * k, r[i + 1] * k, 7, i == 2);
        }
        bare(m, c * .22f, Matte);
        for (float s : {-1.f, 1.f}) { V a = w(s * (t + .006f), -.004f, -.052f), b = w(s * (t + .006f), -.004f, .052f), e = w(s * (t + .008f), -.105f, 0); if (s > 0) m.triangle(b, a, e, P{0, 0}, P{1, 0}, P{0, 1}); else m.triangle(a, b, e, P{0, 0}, P{1, 0}, P{0, 1}); }
        bare(m, c * .74f, Matte);
        for (float s : {-1.f, 1.f}) { m.tube(w(s * (t + .010f), -.004f, -.056f), w(s * (t + .012f), -.112f, 0), .008f, .008f, 4); m.tube(w(s * (t + .010f), -.004f, .056f), w(s * (t + .012f), -.112f, 0), .008f, .008f, 4); m.tube(w(s * (t + .012f), -.112f, 0), w(s * (t + .014f), -.745f, 0), .006f, .006f, 4); m.tube(w(s * (t + .010f), -.735f, -.17f), w(s * (t + .010f), -.735f, .17f), .010f, .010f, 4); }
        bare(m, V{.55f, .55f, .57f}, Chrome); m.tube(at + V{0, 0, 0}, at + V{0, .055f, 0}, .004f, .004f, 3);
    }
    static V cloth(Dice &dice) { // what hangs in shops: wool, linen and denim, with a stronger colour here and there
        static const V bolt[] = {{.74f, .70f, .62f}, {.60f, .54f, .45f}, {.20f, .21f, .23f}, {.13f, .17f, .27f}, {.27f, .36f, .47f}, {.38f, .13f, .16f}, {.18f, .27f, .21f}, {.62f, .47f, .28f}, {.55f, .38f, .38f}, {.42f, .44f, .46f}, {.68f, .60f, .33f}, {.33f, .24f, .18f}, {.52f, .60f, .62f}, {.62f, .22f, .20f}};
        V c = bolt[dice.below(int(std::size(bolt)))];
        V grey = V{1, 1, 1} * simd_dot(c, V{.3f, .6f, .1f});
        return grey + (c - grey) * .62f;
    }
    void rack(Builder &m, float x0, float x1, float y, float z, Dice &dice) { // clothes on a rail that stands outside
        bare(m, V{.35f, .35f, .37f}, Chrome);
        const float top = y + 1.34f;
        m.tube({x0, top, z}, {x1, top, z}, .014f, .014f, 6);
        for (float x : {x0, x1}) { m.tube({x, y + .08f, z}, {x, top, z}, .014f, .014f, 6); m.tube({x, y + .08f, z - .22f}, {x, y + .08f, z + .22f}, .014f, .014f, 6); for (float q : {-.2f, .2f}) ball(m, {x, y + .04f, z + q}, .035f, 6, 4); }
        V c = cloth(dice);
        int run = 0;
        for (float x = x0 + .06f; x < x1 - .05f; x += dice.range(.055f, .09f)) {
            if (!run) { c = cloth(dice); run = 1 + dice.below(4); }
            --run;
            garment(m, {x, top - .05f, z}, c * dice.range(.88f, 1.06f), dice.range(.88f, 1.08f), dice.range(-.16f, .16f));
        }
    }
    static void tee(Builder &m, float x, float y, float z, float k, V c, V print) { // a shirt pinned up flat
        const P q[] = {{0, -.03f}, {.08f, 0}, {.19f, -.04f}, {.31f, -.22f}, {.23f, -.28f}, {.18f, -.20f}, {.18f, -.66f}, {-.18f, -.66f}, {-.18f, -.20f}, {-.23f, -.28f}, {-.31f, -.22f}, {-.19f, -.04f}, {-.08f, 0}};
        bare(m, c, Matte);
        V o{x, y - .3f * k, z};
        for (int i = 0; i < 13; ++i) { P a = q[i] * k, b = q[(i + 1) % 13] * k; m.triangle(o, V{x + b.x, y + b.y, z}, V{x + a.x, y + a.y, z}, P{0, 0}, P{1, 0}, P{0, 1}); }
        bare(m, print, Matte); face(m, x - .09f * k, x + .09f * k, y - .36f * k, y - .17f * k, z + .004f);
    }
    static void figure(Builder &m, float x, float y, float z, V top, V skirt, bool long_) { // a dressed bust on a stand
        bare(m, V{.30f, .24f, .18f}, Satin); m.lathe(x, z, {P{.15f, y}, P{.14f, y + .02f}, P{.02f, y + .04f}, P{.018f, y + .55f}}, 10);
        const float b = y + (long_ ? .72f : .60f);
        if (long_) bare(m, skirt, Matte).lathe(x, z, {P{.30f, y + .14f}, P{.24f, y + .42f}, P{.17f, b}, P{.125f, b + .22f}}, 12);
        bare(m, top, Matte).lathe(x, z, {P{.175f, b - .02f}, P{.165f, b + .06f}, P{.125f, b + .22f}, P{.15f, b + .36f}, P{.17f, b + .44f}, P{.165f, b + .52f}, P{.10f, b + .59f}, P{.052f, b + .62f}}, 12);
        for (float s : {-1.f, 1.f}) m.tube({x + s * .15f, b + .53f, z}, {x + s * .215f, b + .22f, z + .03f}, .05f, .036f, 7, true);
        bare(m, V{.80f, .72f, .60f}, Satin).lathe(x, z, {P{.050f, b + .60f}, P{.046f, b + .68f}, P{.03f, b + .70f}, P{0, b + .705f}}, 10);
    }
    static void bag(Builder &m, float x, float y, float z, float w, V c, bool close) {
        coat(m, c, Bare, Satin).box(x, y, z, w, w * .68f, w * .36f, "b");
        bare(m, c * .82f, Satin).box(x, y + w * .42f, z + w * .19f, w * .98f, w * .26f, .012f, "n");
        std::vector<V> q;
        const int n = close ? 7 : 4;
        for (int k = 0; k <= n; ++k) { float a = pi * k / n; q.push_back(V{x + cosf(a) * w * .26f, y + w * .66f + sinf(a) * w * .40f, z}); }
        wire(m, q, .009f, close ? 5 : 3);
        bare(m, brass, Metal).box(x, y + w * .38f, z + w * .20f, .03f, .03f, .012f, "n");
    }
    static void bear(Builder &m, float x, float y, float z, float k, V c, bool close) {
        bare(m, c, Matte);
        if (!close) {
            ball(m, {x, y + .13f * k, z}, .12f * k, 6, 3, 1.1f); ball(m, {x, y + .33f * k, z}, .095f * k, 6, 3);
            for (float s : {-1.f, 1.f}) { m.tube({x + s * .075f * k, y + .36f * k, z}, {x + s * .075f * k, y + .44f * k, z}, .040f * k, .02f * k, 4); m.tube({x + s * .06f * k, y + .05f * k, z + .05f * k}, {x + s * .10f * k, y + .045f * k, z + .19f * k}, .05f * k, .046f * k, 4, true); }
            return;
        }
        ball(m, {x, y + .13f * k, z}, .12f * k, 8, 5, 1.1f); ball(m, {x, y + .33f * k, z}, .095f * k, 8, 5);
        for (float s : {-1.f, 1.f}) { ball(m, {x + s * .075f * k, y + .415f * k, z}, .036f * k, 6, 3); m.tube({x + s * .09f * k, y + .20f * k, z + .02f * k}, {x + s * .15f * k, y + .10f * k, z + .09f * k}, .040f * k, .035f * k, 6, true); m.tube({x + s * .06f * k, y + .05f * k, z + .05f * k}, {x + s * .10f * k, y + .045f * k, z + .19f * k}, .05f * k, .046f * k, 6, true); }
        bare(m, c * 1.25f, Matte); ball(m, {x, y + .305f * k, z + .075f * k}, .042f * k, 6, 4);
        bare(m, V{.05f, .04f, .04f}, Satin); ball(m, {x, y + .32f * k, z + .115f * k}, .012f * k, 5, 3);
        for (float s : {-1.f, 1.f}) ball(m, {x + s * .034f * k, y + .355f * k, z + .085f * k}, .010f * k, 5, 3);
    }
    static void dial(Builder &m, float x, float y, float z, float r, V rim, V face_, float hour, bool close = true) { // a clock or a watch, facing the lane
        auto disc = [&](float q, float zz, V c, int finish) { bare(m, c, finish); const int n = close && r > .05f ? 18 : 8; for (int k = 0; k < n; ++k) { float a = k * 2 * pi / n, b = (k + 1) * 2 * pi / n; m.triangle({x, y, zz}, {x + cosf(a) * q, y + sinf(a) * q, zz}, {x + cosf(b) * q, y + sinf(b) * q, zz}, P{0, 0}, P{1, 0}, P{0, 1}); } };
        disc(r * 1.16f, z, rim, Metal); disc(r, z + .006f, face_, Satin);
        bare(m, V{.05f, .05f, .06f}, Matte);
        for (P h : {P{hour / 12, .5f}, P{hour - floorf(hour), .78f}}) { float a = pi / 2 - h.x * 2 * pi; beam(m, {x, y}, P{x, y} + P{cosf(a), sinf(a)} * r * h.y, r * .07f, z + .008f, z + .010f); }
        if (close && r > .06f) for (int k = 0; k < 12; ++k) { float a = k * pi / 6; V u{cosf(a), sinf(a), 0}, v{-u.y * r * .025f, u.x * r * .025f, 0}, o{x, y, z + .009f}; m.quad(o + u * r * .8f - v, o + u * r * .8f + v, o + u * r * .94f + v, o + u * r * .94f - v); }
    }
    static void bust(Builder &m, float x, float y, float z, float k, V cloth) { // a necklace on its stand
        bare(m, cloth, Satin).lathe(x, z, {P{.075f * k, y}, P{.085f * k, y + .06f * k}, P{.08f * k, y + .13f * k}, P{.035f * k, y + .20f * k}, P{.030f * k, y + .27f * k}, P{0, y + .275f * k}}, 9);
        bare(m, gold * 1.3f, Satin);
        std::vector<V> q;
        for (int i = 0; i <= 8; ++i) { float a = pi * (i / 8.f); q.push_back(V{x + cosf(a) * .066f * k, y + .175f * k - sinf(a) * .10f * k, z + .03f * k + sinf(a) * .062f * k}); }
        wire(m, q, .004f, 4);
        ball(m, {x, y + .07f * k, z + .10f * k}, .011f * k, 5, 3);
    }
    static void jar(Builder &m, float x, float y, float z, float k, V content, int sides) {
        bare(m, content, Satin).lathe(x, z, {P{.055f * k, y}, P{.060f * k, y + .02f * k}, P{.060f * k, y + .15f * k}, P{.045f * k, y + .175f * k}}, sides);
        bare(m, V{.62f, .55f, .40f}, Metal).lathe(x, z, {P{.046f * k, y + .175f * k}, P{.048f * k, y + .205f * k}, P{0, y + .225f * k}}, sides);
    }
    static void hat(Builder &m, float x, float y, float z, V c, V band, int sides) {
        bare(m, c, Matte).lathe(x, z, {P{.17f, y + .022f}, P{.10f, y + .012f}, P{.098f, y + .10f}, P{.075f, y + .125f}, P{0, y + .115f}}, sides);
        bare(m, band, Satin).lathe(x, z, {P{.1015f, y + .016f}, P{.1005f, y + .045f}}, sides);
    }
    static void vase(Builder &m, float x, float y, float z, float k, V c, int sides) { bare(m, c, Satin).lathe(x, z, {P{.045f * k, y}, P{.085f * k, y + .10f * k}, P{.075f * k, y + .17f * k}, P{.03f * k, y + .23f * k}, P{.045f * k, y + .27f * k}}, sides); }
    static void plate(Builder &m, float x, float y, float z, float r, V c, V rim, int sides) {
        for (int k = 0; k < sides; ++k) {
            float a = k * 2 * pi / sides, b = (k + 1) * 2 * pi / sides;
            auto at = [&](float t, float q, float zz) { return V{x + cosf(t) * r * q, y + r + sinf(t) * r * q, z + zz}; };
            bare(m, c, Satin); m.triangle({x, y + r, z}, at(a, .68f, .004f), at(b, .68f, .004f), P{0, 0}, P{1, 0}, P{0, 1});
            bare(m, rim, Satin); m.quad(at(a, .68f, .004f), at(a, 1, .022f), at(b, 1, .022f), at(b, .68f, .004f));
        }
    }
    // One thing for a shelf or the display, no wider than room. Returns the width that it took.
    static float goods(Builder &m, Trade trade, float x, float y, float z, float room, bool show, Dice &dice) {
        const V velvet[] = {{.90f, .88f, .84f}, {.12f, .12f, .16f}, {.86f, .80f, .70f}};
        auto box = [&](float w, float h, float d, V c, int finish = Matte) { bare(m, c, finish).box(x + w / 2, y, z, w, h, d, "nb"); return w; };
        float w = 0;
        switch (trade) {
        case Jeweller:
            if (show && dice() < .6f) { float k = dice.range(.8f, 1.25f); bust(m, x + .09f * k, y, z, k, velvet[dice.below(3)]); return .20f * k; }
            w = std::min(room, dice.range(.16f, .30f)); box(w, .03f, .18f, velvet[dice.below(3)]);
            for (int k = 0; k < 4; ++k) { bare(m, k % 2 ? gold * 1.4f : V{1.2f, 1.25f, 1.35f}, Satin).box(x + w * (k + .5f) / 4, y + .03f, z + dice.range(-.05f, .05f), .018f, .016f, .018f, "b"); }
            return w + .03f;
        case Watches:
            if (dice() < .45f) { float r = dice.range(.07f, .15f); dial(m, x + r * 1.2f, y + r * 1.2f, z, r, dice() < .5f ? brass : V{.30f, .17f, .10f}, {.93f, .91f, .84f}, 10.17f, show); return r * 2.5f; }
            w = .10f; bare(m, velvet[dice.below(3)], Satin).box(x + w / 2, y, z, .07f, .07f, .05f, "nb"); dial(m, x + w / 2, y + .075f, z + .032f, .024f, V{.75f, .76f, .78f}, {.10f, .12f, .2f}, 10.17f, show);
            return w + .02f;
        case Books:
            if (show && dice() < .5f) { w = dice.range(.17f, .24f); V c = cover(dice) * 1.2f; bare(m, c, Satin).quad({x, y, z + .07f}, {x + w, y, z + .07f}, {x + w, y + w * 1.4f, z - .04f}, {x, y + w * 1.4f, z - .04f}); bare(m, V{.92f, .88f, .74f}, Satin).quad({x + w * .15f, y + w * .85f, z + .004f + .07f - .067f}, {x + w * .85f, y + w * .85f, z + .007f}, {x + w * .85f, y + w * 1.15f, z - .016f}, {x + w * .15f, y + w * 1.15f, z - .016f}); return w + .04f; }
            for (; w < std::min(room - .05f, .42f);) { float t = show ? dice.range(.018f, .045f) : dice.range(.026f, .06f), h = dice.range(.18f, .27f); V c = cover(dice); bare(m, c, Satin).box(x + w + t / 2, y, z, t - .003f, h, .15f, "nb"); if (show && t > .03f) bare(m, gold, Satin).box(x + w + t / 2, y + h * .7f, z + .076f, t * .6f, .02f, .002f, "nb"); w += t; }
            return w + .01f;
        case Leather: { w = std::min(room, dice.range(.26f, .40f)); const V hide[] = {{.42f, .22f, .11f}, {.17f, .10f, .08f}, {.62f, .38f, .18f}, {.45f, .09f, .09f}, {.12f, .12f, .13f}}; bag(m, x + w / 2, y, z, w * .92f, hide[dice.below(5)], show); return w; }
        case Hats: { const V felt[] = {{.60f, .52f, .40f}, {.18f, .16f, .15f}, {.42f, .30f, .20f}, {.80f, .74f, .58f}, {.25f, .30f, .38f}}; if (room < .34f) return room; float s = show ? dice.range(.05f, .35f) : 0; if (s > .03f) { bare(m, V{.35f, .25f, .16f}, Satin); m.tube({x + .17f, y, z}, {x + .17f, y + s + .05f, z}, .012f, .012f, 6); } hat(m, x + .17f, y + s, z, felt[dice.below(5)], V{.10f, .08f, .08f}, show ? 14 : 8); return .36f; }
        case China:
            if (dice() < .5f) { float r = dice.range(.07f, .12f); if (room < 2 * r) return room; plate(m, x + r, y, z - .02f, r, {.90f, .90f, .88f}, dice() < .5f ? V{.14f, .22f, .50f} : V{.60f, .16f, .14f}, show ? 16 : 9); return 2 * r + .03f; }
            { float k = dice.range(.7f, 1.4f); if (room < .18f * k) return room; vase(m, x + .09f * k, y, z, k, dice() < .4f ? V{.88f, .88f, .86f} : dye(dice, .6f), show ? 12 : 7); return .19f * k; }
        case Sweets: { float k = dice.range(.9f, 1.3f); if (room < .13f * k) return room; jar(m, x + .063f * k, y, z, k, dye(dice, .85f), show ? 10 : 6); return .135f * k; }
        case Tea:
            if (dice() < .5f) { w = .11f; bare(m, dye(dice, .6f), Satin).box(x + w / 2, y, z, w, dice.range(.13f, .19f), .09f, "nb"); return w + .015f; }
            if (dice() < .5f) { bare(m, {.92f, .90f, .86f}, Satin).lathe(x + .10f, z, {P{.05f, y}, P{.095f, y + .06f}, P{.075f, y + .13f}, P{.02f, y + .15f}, P{.02f, y + .17f}, P{0, y + .175f}}, show ? 11 : 7); m.tube({x + .16f, y + .06f, z}, {x + .22f, y + .13f, z}, .018f, .010f, 6); return .24f; }
            bare(m, {.95f, .93f, .90f}, Satin).lathe(x + .12f, z, {P{.05f, y}, P{.012f, y + .02f}, P{.012f, y + .10f}, P{.13f, y + .11f}, P{.13f, y + .12f}}, 12); bare(m, dye(dice, .8f), Matte).lathe(x + .12f, z, {P{.095f, y + .12f}, P{.095f, y + .19f}, P{.0f, y + .20f}}, 12);
            return .27f;
        case Toys:
            if (room > .3f && dice() < .55f) { float k = dice.range(.7f, 1.15f); const V fur[] = {{.52f, .34f, .18f}, {.78f, .66f, .46f}, {.30f, .20f, .13f}, {.85f, .83f, .80f}}; bear(m, x + .17f * k, y, z, k, fur[dice.below(4)], show); return .34f * k; }
            w = dice.range(.10f, .22f); return box(std::min(w, room), dice.range(.10f, .26f), .12f, dye(dice, .85f), Satin) + .02f;
        case Clothes: { // folded in piles
            w = std::min(room, .30f); int n = 2 + dice.below(5);
            for (int k = 0; k < n; ++k) bare(m, dye(dice, .62f), Matte).box(x + w / 2, y + k * .042f, z, w * .92f, .038f, .22f, "nb");
            return w + .04f; }
        default: { // gifts: mugs, boxes, small bears, boomerangs
            float r = dice();
            if (r < .25f && room > .22f) { bear(m, x + .10f, y, z, .58f, {.60f, .52f, .46f}, show); return .21f; }
            if (r < .5f) { bare(m, dye(dice, .8f), Satin).lathe(x + .05f, z, {P{.040f, y}, P{.042f, y + .095f}, P{.034f, y + .095f}, P{.034f, y + .03f}}, show ? 10 : 6); return .11f; }
            if (r < .65f && room > .32f) { bare(m, V{.50f, .28f, .14f}, Satin); beam(m, {x + .02f, y + .02f}, {x + .15f, y + .15f}, .05f, z - .01f, z + .005f, true); beam(m, {x + .15f, y + .15f}, {x + .28f, y + .02f}, .05f, z - .01f, z + .005f, true); return .31f; }
            w = dice.range(.07f, .16f); return box(std::min(w, room), dice.range(.06f, .20f), .09f, dye(dice, .9f), Satin) + .015f; }
        }
    }
    static void fillShelf(Builder &m, Trade trade, float x0, float x1, float y, float z, bool show, Dice &dice) {
        for (float x = x0 + .02f; x < x1 - .08f;) x += std::max(.03f, goods(m, trade, x, y, z, x1 - x, show, dice)) + (show ? dice.range(.03f, .14f) : dice.range(0.f, .03f));
    }
    // A lit room behind glass at z, with its stock: a display in front, shelves behind.
    void room(Builder &m, float x0, float x1, float z, float deep, float high, Trade trade, Dice &dice, float doorA = 0, float doorB = 0) {
        const size_t from = m.out.size();
        const bool cool = trade == Jeweller || trade == Watches;
        const V plaster = cool ? V{.80f, .80f, .80f} : V{.84f, .76f, .62f}, joinery = cool ? V{.80f, .79f, .76f} : V{.42f, .27f, .17f};
        const float back = z - deep;
        // Walls, in pieces small enough for the light to vary.
        const int n = std::max(1, int(ceilf((x1 - x0) / .7f)));
        coat(m, plaster, Render);
        for (int i = 0; i < n; ++i) for (int j = 0; j < 4; ++j) face(m, x0 + (x1 - x0) * i / n, x0 + (x1 - x0) * (i + 1) / n, high * j / 4, high * (j + 1) / 4, back);
        for (float x : {x0, x1}) for (int i = 0; i < 3; ++i) for (int j = 0; j < 4; ++j) { float a = back + deep * i / 3, b = back + deep * (i + 1) / 3, lo = high * j / 4, hi = high * (j + 1) / 4, s = x == x0 ? 1.f : -1.f; m.quad({x, lo, s > 0 ? b : a}, {x, lo, s > 0 ? a : b}, {x, hi, s > 0 ? a : b}, {x, hi, s > 0 ? b : a}); }
        for (int i = 0; i < n; ++i) {
            float a = x0 + (x1 - x0) * i / n, b = x0 + (x1 - x0) * (i + 1) / n;
            coat(m, V{.56f, .40f, .28f}, Timber, Satin).quad({a, .02f, z}, {b, .02f, z}, {b, .02f, back}, {a, .02f, back});
            coat(m, V{.80f, .78f, .72f}, Render).quad({a, high, back}, {b, high, back}, {b, high, z}, {a, high, z});
        }
        // Lamps in the ceiling.
        const int spots = std::max(1, int(lroundf((x1 - x0) / .85f)));
        for (int s = 0; s < spots; ++s) for (float q : {.32f, 1.35f}) if (q < deep) {
            float x = x0 + (x1 - x0) * (s + .5f) / spots;
            m.paint(cool ? V{2.6f, 2.65f, 2.7f} : V{2.9f, 2.45f, 1.85f}, Lamp).lathe(x, z - q, {P{0, high - .012f}, P{.055f, high - .012f}}, 10);
            bare(m, V{.7f, .68f, .62f}, Metal).lathe(x, z - q, {P{.056f, high - .014f}, P{.075f, high - .004f}}, 10);
        }
        // The display behind the pane, on a stepped platform. It leaves the way to the door free.
        auto display = [&](float a, float b) {
            if (b - a < .4f) return;
            const V cloth = cool ? V{.88f, .87f, .84f} : dice() < .5f ? V{.62f, .12f, .11f} : V{.80f, .73f, .58f};
            const float step = trade == Clothes ? .12f : .46f;
            coat(m, cloth, Render); slab(m, a, b, 0, step, z - .62f, z - .03f, "n");
            if (trade == Clothes) {
                for (float x = a + .32f; x < b - .22f; x += dice.range(.62f, .85f)) figure(m, x, step, z - .34f, dye(dice, .6f), dye(dice, .5f), dice() < .6f);
                return;
            }
            fillShelf(m, trade, a, b, step, z - .17f, true, dice);
            coat(m, cloth, Render); slab(m, a, b, step, step + .20f, z - .62f, z - .34f, "n");
            fillShelf(m, trade, a, b, step + .20f, z - .47f, true, dice);
            // Glass shelves on brass rods, or things on strings from the ceiling.
            if (trade == Gifts || trade == Leather || trade == Toys) {
                for (float x = a + .12f; x < b - .1f; x += dice.range(.16f, .30f)) {
                    float y = dice.range(1.25f, 1.75f);
                    bare(m, V{.5f, .5f, .5f}, Metal).tube({x, y + .1f, z - .20f}, {x, high, z - .20f}, .0025f, .0025f, 3);
                    if (trade == Leather) bag(m, x, y - .12f, z - .20f, .20f, V{.48f, .27f, .13f} * dice.range(.6f, 1.4f), true);
                    else { V c = dye(dice, .85f); bare(m, c, Satin).box(x, y, z - .20f, dice.range(.05f, .12f), dice.range(.07f, .16f), .012f); }
                }
            } else for (float y : {1.16f, 1.52f, 1.88f}) {
                bare(m, V{.62f, .70f, .68f}, Satin).box((a + b) / 2, y - .008f, z - .30f, b - a - .08f, .008f, .20f);
                fillShelf(m, trade, a + .05f, b - .05f, y, z - .30f, y < 1.3f, dice);
            }
        };
        if (doorB > doorA) { display(x0 + .02f, doorA); display(doorB, x1 - .02f); }
        else display(x0 + .02f, x1 - .02f);
        // Shelves on the far wall.
        if (deep > 1.6f) {
            const int bays = std::max(1, int(lroundf((x1 - x0) / .95f)));
            for (int i = 0; i < bays; ++i) {
                float a = x0 + (x1 - x0) * i / bays, b = x0 + (x1 - x0) * (i + 1) / bays;
                coat(m, joinery, Timber, Satin); slab(m, a - .02f, a + .02f, 0, 2.35f, back + .01f, back + .30f, "nb");
                slab(m, a, b, 0, .55f, back + .01f, back + .34f, "nb");
                for (float y : {.55f, .95f, 1.35f, 1.75f, 2.12f}) {
                    if (y > .6f) { coat(m, joinery, Timber, Satin); slab(m, a, b, y - .025f, y, back + .01f, back + .28f, "n"); }
                    fillShelf(m, trade, a + .04f, b - .03f, y, back + .16f, false, dice);
                }
            }
            if (trade == Clothes) { float y = 1.62f; bare(m, V{.7f, .7f, .7f}, Chrome).tube({x0 + .3f, y, back + .75f}, {x1 - .3f, y, back + .75f}, .013f, .013f, 5); V c = dye(dice); int run = 0; for (float x = x0 + .36f; x < x1 - .34f; x += .085f) { if (!run) { c = dye(dice, .62f); run = 1 + dice.below(5); } --run; garment(m, {x, y - .04f, back + .75f}, c); } }
        }
        behindGlass(m, m.out, from, z, x0, x1, high, cool ? V{1.f, .98f, .95f} : V{1.f, .80f, .56f}, cool ? 1.25f : 1.05f);
    }
    // Iron and timber round the panes of a shopfront: stall riser, mullions, transom lights.
    void glazing(Builder &m, float x0, float x1, float z, float riser, float head, float top, V riserColour, int riserLayer) {
        coat(m, riserColour, riserLayer, riserLayer == CourtBrick ? Matte : Satin); slab(m, x0, x1, -.7f, riser, z - .10f, z + .03f, "nb");
        wood(m);
        beam(m, {x0, riser + .035f}, {x1, riser + .035f}, .07f, z - .06f, z + .07f, true);
        beam(m, {x0, head + .05f}, {x1, head + .05f}, .10f, z - .05f, z + .045f);
        beam(m, {x0, top - .05f}, {x1, top - .05f}, .10f, z - .05f, z + .045f);
        const int n = std::max(1, int(lroundf((x1 - x0) / 1.15f)));
        for (int k = 0; k <= n; ++k) { float x = x0 + (x1 - x0) * k / n; beam(m, {x, riser}, {x, top}, k % n ? .045f : .07f, z - .05f, z + .035f); }
        bare(m, iron, Satin); // the grid of small panes above
        const int c = std::max(2, int(lroundf((x1 - x0) / .165f)));
        for (int k = 1; k < c; ++k) { float x = x0 + (x1 - x0) * k / c; beam(m, {x, head + .10f}, {x, top - .10f}, .012f, z - .006f, z + .006f); }
        for (int k = 1; k < 4; ++k) { float y = head + .10f + (top - head - .20f) * k / 4; beam(m, {x0, y}, {x1, y}, .012f, z - .006f, z + .006f); }
    }
    void door(Builder &m, float x0, float x1, float z, float head) { // glazed, with a kick plate
        wood(m);
        for (float x : {x0 + .05f, x1 - .05f}) beam(m, {x, -.05f}, {x, head}, .10f, z - .04f, z + .03f);
        for (float y : {.14f, head - .06f}) beam(m, {x0, y}, {x1, y}, y < 1 ? .28f : .12f, z - .04f, z + .03f);
        beam(m, {(x0 + x1) / 2, .28f}, {(x0 + x1) / 2, head - .12f}, .03f, z - .03f, z + .02f); beam(m, {x0, 1.05f}, {x1, 1.05f}, .05f, z - .03f, z + .02f);
        bare(m, brass, Metal); m.tube({x1 - .12f, .95f, z + .07f}, {x1 - .12f, 1.25f, z + .07f}, .012f, .012f, 6); for (float y : {.97f, 1.23f}) m.tube({x1 - .12f, y, z + .02f}, {x1 - .12f, y, z + .07f}, .009f, .009f, 5);
    }
    void pier(Builder &m, float x0, float x1, float top, float z) {
        coat(m, white, CourtBrick); slab(m, x0, x1, -.7f, top, z - .5f, z + .07f, "nbt");
        bare(m, V{.09f, .09f, .095f}, Satin); slab(m, x0 - .012f, x1 + .012f, -.7f, .13f, z - .2f, z + .085f, "nb");
    }
    void table(Builder &m, float x, float z) { // with two chairs of bent iron
        bare(m, iron, Satin);
        m.lathe(x, z, {P{.21f, .02f}, P{.03f, .05f}, P{.025f, .70f}, P{.30f, .725f}, P{.34f, .735f}, P{.34f, .75f}, P{0, .752f}}, 16);
        posts.push_back({P{m.world({x, 0, z}).x, m.world({x, 0, z}).z}, .36f, m.origin.y - .3f, m.origin.y + .8f, 0});
        for (float s : {-1.f, 1.f}) {
            float cx = x + s * .60f;
            m.lathe(cx, z, {P{0, .455f}, P{.19f, .46f}, P{.20f, .445f}, P{.185f, .43f}}, 14);
            for (int k = 0; k < 4; ++k) { float a = pi / 4 + k * pi / 2; m.tube({cx + cosf(a) * .15f, .44f, z + sinf(a) * .15f}, {cx + cosf(a) * .20f, 0, z + sinf(a) * .20f}, .011f, .011f, 5); }
            std::vector<V> q;
            for (int k = 0; k <= 8; ++k) { float t = k / 8.f * pi; q.push_back(V{cx + s * (.17f + .05f * sinf(t)), .45f + .46f * sinf(t), z - cosf(t) * .17f}); }
            wire(m, q, .011f, 5);
            for (float o : {-.06f, .06f}) m.tube({cx + s * .175f, .46f, z + o}, {cx + s * .22f, .88f, z + o * .8f}, .006f, .006f, 4);
            V w = m.world({cx, 0, z});
            posts.push_back({P{w.x, w.z}, .22f, m.origin.y - .3f, m.origin.y + .8f, 0});
        }
        bare(m, V{.93f, .92f, .90f}, Satin).lathe(x + .10f, z + .05f, {P{.055f, .752f}, P{.06f, .76f}, P{.022f, .762f}, P{.036f, .81f}, P{.030f, .81f}}, 10);
    }
    void topiary(Builder &m, float x, float z, Dice &dice) { // a clipped tree in a pot
        coat(m, V{.62f, .42f, .33f}, Render).lathe(x, z, {P{.13f, 0}, P{.17f, .26f}, P{.19f, .27f}, P{.19f, .32f}, P{.15f, .32f}, P{.15f, .28f}, P{0, .28f}}, 12);
        bare(m, V{.35f, .25f, .17f}).tube({x, .28f, z}, {x, .80f, z}, .016f, .013f, 6);
        const V green{.24f, .34f, .13f};
        for (int k = 0; k < 420; ++k) { // small leaves on a ball
            float u = dice.range(-1, 1), a = dice() * 2 * pi, r = .23f * dice.range(.86f, 1.05f), q = sqrtf(1 - u * u);
            V n{cosf(a) * q, u, sinf(a) * q}, c = V{x, 1.0f, z} + n * r, s = simd_normalize(simd_cross(n, V{.3f, .9f, .2f} + V{dice(), dice(), dice()})) * .018f, t = simd_normalize(n * .6f + V{dice() - .5f, dice() - .3f, dice() - .5f}) * .034f;
            m.paint(green * dice.range(.7f, 1.35f), LeafFinish);
            m.triangle(c - s, c + s, c + t, P{0, 0}, P{1, 0}, P{0, 1});
        }
        V w = m.world({x, 0, z});
        posts.push_back({P{w.x, w.z}, .2f, m.origin.y - .3f, m.origin.y + 1.2f, 0});
    }
    // The ground floor of a house: piers, panes, a door that stands back, an awning, a sign.
    void shopfront(Builder &m, float w, int number, Dice &dice) {
        const Firm &f = firm(number);
        const float p = .46f, z = -.20f, head = 2.36f, top = 3.22f;
        pier(m, 0, p, 3.42f, 0); pier(m, w - p, w, 3.42f, 0);
        const float a = p, b = w - p, wide = b - a, dw = .96f;
        const int plan = number % 3; // where the door is: middle, left, right
        const float d0 = plan == 0 ? a + (wide - dw) / 2 : plan == 1 ? a + .02f : b - dw - .02f, d1 = d0 + dw;
        const V stall = number % 4 == 1 ? V{1, 1, 1} : oak * 1.05f;
        const int stallLayer = number % 4 == 1 ? CourtBrick : Adzed;
        auto pane = [&](float x0, float x1) { if (x1 - x0 > .3f) glazing(m, x0, x1, z, .40f, head, top, stall, stallLayer); };
        pane(a, d0); pane(d1, b);
        // The door stands back between cheeks of timber.
        const float back = z - .78f;
        door(m, d0, d1, back, head);
        wood(m);
        for (float x : {d0, d1}) { float s = x == d0 ? 1.f : -1.f; for (float y : {.20f, 1.2f, 2.1f}) { m.quad({x + s * .004f, y - .22f, s > 0 ? z : back}, {x + s * .004f, y - .22f, s > 0 ? back : z}, {x + s * .004f, y + .22f, s > 0 ? back : z}, {x + s * .004f, y + .22f, s > 0 ? z : back}); } }
        for (float x : {d0, d1}) beam(m, {x, -.6f}, {x, top}, .08f, z - .05f, z + .05f);
        beam(m, {d0, head + .05f}, {d1, head + .05f}, .10f, z - .05f, z + .045f); beam(m, {d0, top - .05f}, {d1, top - .05f}, .10f, z - .05f, z + .045f);
        coat(m, V{.45f, .40f, .36f}, Concrete); m.quad({d0, 0, z + .05f}, {d1, 0, z + .05f}, {d1, 0, back}, {d0, 0, back}, d0, 0); m.quad({d0, -.7f, z + .05f}, {d1, -.7f, z + .05f}, {d1, 0, z + .05f}, {d0, 0, z + .05f});
        room(m, a, b, z - .01f, 2.25f, 3.08f, f.trade, dice, d0 - .02f, d1 + .02f);
        // The board over the window.
        wood(m); beam(m, {a - .02f, 3.33f}, {b + .02f, 3.33f}, .24f, z - .1f, .02f, true);
        awning(m, .30f, w - .30f, 3.42f, .06f);
        hanging(m, plan == 1 ? w * .70f : w * .30f, 2.60f, .02f, f.one, f.two);
        // Things in the lane.
        const float side = plan == 0 ? a + (d0 - a) / 2 : plan == 1 ? (d1 + b) / 2 : (a + d0) / 2;
        if (f.trade == Clothes || (f.trade == Gifts && number % 2)) { float h = std::min(.75f, (plan == 0 ? d0 - a : wide - dw) * .42f); rack(m, side - h, side + h, ramp(m, side), .50f, dice); V q = m.world({side, 0, .5f}); for (float s : {-.6f, 0.f, .6f}) { V e = m.world({side + s * h, 0, .5f}); posts.push_back({P{e.x, e.z}, .26f, q.y - .5f, q.y + 1.4f, 0}); } }
        else if (f.trade == Tea) { Builder q = m; q.origin.y += ramp(m, side); table(q, side, .62f); }
        else if (f.trade == Jeweller) { for (float x : {d0 - .22f, d1 + .22f}) if (x > a && x < b) { Builder q = m; q.origin.y += ramp(m, x); topiary(q, x, .22f, dice); } }
        else if (f.trade == Gifts || f.trade == Books) { Builder q = m; q.origin.y += ramp(m, side); spinner(q, side, .45f, dice); }
        else if (f.trade == Sweets || f.trade == China) { Builder q = m; q.origin.y += ramp(m, side); easel(q, side, .60f, f.one); }
        lantern(m, number % 2 ? .23f : w - .23f, 2.42f, .40f, 1.f);
    }
    // How far the lane lies below the house's own floor at x.
    float ramp(const Builder &m, float x) const { V p = m.world({x, 0, .5f}); return level(P{p.x, p.z}) - m.origin.y; }
    void spinner(Builder &m, float x, float z, Dice &dice) { // postcards on a turning stand
        bare(m, V{.16f, .16f, .17f}, Satin); m.lathe(x, z, {P{.20f, .02f}, P{.03f, .04f}, P{.02f, 1.72f}, P{0, 1.73f}}, 10);
        for (int side = 0; side < 4; ++side) for (int row = 0; row < 7; ++row) for (int k = 0; k < 2; ++k) {
            float a = side * pi / 2 + .4f, y = .50f + row * .17f;
            V r{cosf(a), 0, sinf(a)}, n{-r.z, 0, r.x}, c = V{x, y, z} + n * .15f + r * (k ? .065f : -.065f), w = r * .055f, h{0, .13f, 0};
            static const V skies[] = {{.42f, .62f, .84f}, {.66f, .78f, .88f}, {.86f, .62f, .40f}, {.30f, .46f, .70f}}, lands[] = {{.30f, .42f, .24f}, {.72f, .62f, .44f}, {.20f, .38f, .52f}, {.55f, .34f, .24f}, {.40f, .42f, .44f}};
            const V back = -n * .02f, edge = r * .006f, foot = h * .05f, line = h * dice.range(.35f, .6f), up = n * .0015f;
            bare(m, V{.90f, .89f, .86f}, Satin); m.quad(c - w, c + w, c + w + h + back, c - w + h + back);
            bare(m, lands[dice.below(5)] * dice.range(.8f, 1.1f), Satin); m.quad(c - w + edge + foot + up, c + w - edge + foot + up, c + w - edge + line + back * .5f + up, c - w + edge + line + back * .5f + up);
            bare(m, skies[dice.below(4)], Satin); m.quad(c - w + edge + line + back * .5f + up, c + w - edge + line + back * .5f + up, c + w - edge + h - foot + back + up, c - w + edge + h - foot + back + up);
        }
        V w = m.world({x, 0, z});
        posts.push_back({P{w.x, w.z}, .24f, m.origin.y - .3f, m.origin.y + 1.7f, 0});
    }
    void easel(Builder &m, float x, float z, const std::string &word) { // a folding board
        for (float s : {-1.f, 1.f}) {
            V a{x - .28f, 0, z + s * .22f}, b{x + .28f, 0, z + s * .22f}, up{0, .92f, -s * .18f};
            bare(m, oak, Satin).quad(a, b, b + up, a + up);
            V in{.035f, 0, 0}, lift = up * .05f, o{0, .004f, s * .006f};
            bare(m, V{.10f, .11f, .11f}, Matte).quad(a + in + lift + o, b - in + lift + o, b - in + up * .95f + o, a + in + up * .95f + o);
            V n = simd_normalize(simd_cross(b - a, up)) * (s > 0 ? 1.f : -1.f), right = m.turn(s > 0 ? V{1, 0, 0} : V{-1, 0, 0}), u = m.turn(simd_normalize(up));
            font.write(near, Font::gothic(word), m.world(V{x, 0, z + s * .22f} + up * .68f + n * .012f), right, u, .085f, {.93f, .90f, .82f}, 0, .5f, .46f);
            font.write(near, "OPEN TODAY", m.world(V{x, 0, z + s * .22f} + up * .48f + n * .012f), right, u, .040f, {.90f, .74f, .40f}, 0, .5f, .46f);
        }
        V w = m.world({x, 0, z});
        posts.push_back({P{w.x, w.z}, .28f, m.origin.y - .3f, m.origin.y + .9f, 0});
    }
    // The way up to the offices: a porch with carved bargeboards before iron gates.
    void doorway(Builder &m, float w, int number) {
        const float c = w / 2, g = .72f, z = -.05f;
        pier(m, 0, .46f, 3.42f, 0); pier(m, w - .46f, w, 3.42f, 0);
        coat(m, pale, Render); slab(m, .46f, c - g - .16f, -.7f, 3.42f, z - .3f, z, "nb"); slab(m, c + g + .16f, w - .46f, -.7f, 3.42f, z - .3f, z, "nb");
        bare(m, V{.09f, .09f, .095f}, Satin); slab(m, .46f, c - g - .16f, -.7f, .10f, z - .1f, z + .014f, "nb"); slab(m, c + g + .16f, w - .46f, -.7f, .10f, z - .1f, z + .014f, "nb");
        bare(m, V{.45f, .38f, .27f}); // joints of the painted blocks
        for (float y = .40f; y < 3.f; y += .40f) for (float s : {-1.f, 1.f}) { float a = s < 0 ? .46f : c + g + .16f, b = s < 0 ? c - g - .16f : w - .46f; face(m, a, b, y, y + .006f, z + .002f); }
        wood(m);
        for (float s : {-1.f, 1.f}) beam(m, {c + s * (g + .08f), -.6f}, {c + s * (g + .08f), 3.05f}, .20f, z - .3f, z + .10f);
        beam(m, {c - g - .2f, 2.42f}, {c + g + .2f, 2.42f}, .18f, z - .3f, z + .09f); beam(m, {c - g - .2f, 3.05f}, {c + g + .2f, 3.05f}, .20f, z - .3f, z + .12f, true);
        // Stairs in the half dark behind.
        const size_t from = m.out.size();
        const float back = z - 2.3f;
        coat(m, V{.70f, .62f, .48f}, Render); face(m, c - g, c + g, 0, 3.f, back);
        for (float s : {-1.f, 1.f}) m.quad({c + s * g, 0, s < 0 ? z : back}, {c + s * g, 0, s < 0 ? back : z}, {c + s * g, 3, s < 0 ? back : z}, {c + s * g, 3, s < 0 ? z : back});
        for (int k = 0; k < 9; ++k) { coat(m, V{.62f, .58f, .52f}, Concrete); slab(m, c - g + .02f, c + g - .02f, k * .18f, (k + 1) * .18f, back + .1f, z - .55f - k * .19f, "nb"); }
        behindGlass(m, m.out, from, z - .02f, c - g, c + g, 2.9f, V{1.f, .82f, .58f}, .42f);
        bare(m, iron, Satin); // the gates
        for (int k = 0; k <= 14; ++k) { float x = c - g + 2 * g * k / 14; m.tube({x, .06f, z}, {x, 2.30f, z}, k == 7 ? .016f : .008f, k == 7 ? .016f : .008f, 5); }
        for (float y : {.08f, .30f, 1.10f, 2.10f, 2.30f}) m.tube({c - g, y, z}, {c + g, y, z}, .011f, .011f, 5);
        for (float s : {-1.f, 1.f}) for (float y : {.70f, 1.60f}) { curl(m, {c + s * g * .5f, y, z + .01f}, {1, 0, 0}, .17f, 0, 1.f, .009f); curl(m, {c + s * g * .5f, y, z + .01f}, {-1, 0, 0}, .17f, pi, 1.f, .009f); }
        for (int k = 1; k < 9; ++k) { float x = c - g + 2 * g * k / 9; wire(m, {V{x, 2.52f, z}, V{x + .04f, 2.62f, z}, V{x - .04f, 2.80f, z}, V{x, 2.94f, z}}, .007f, 4); }
        // The porch roof.
        const float half = std::min(1.55f, c - .2f), y = 2.98f, rise = 1.42f, o = .72f;
        coat(m, white, CourtBrick); m.triangle({c - half * .8f, y + .24f, .10f}, {c + half * .8f, y + .24f, .10f}, {c, y + rise * .92f, .10f}, P{0, 0}, P{half * 1.6f, 0}, P{half * .8f, rise * .7f});
        wood(m); beam(m, {c - half * .92f, y + .16f}, {c + half * .92f, y + .16f}, .20f, 0, .20f, true);
        for (float s : {-1.f, 1.f}) { beam(m, {c + s * half * .36f, y + .24f}, {c + s * half * .36f, y + rise * .56f}, .10f, .05f, .16f); }
        for (float s : {-1.f, 1.f}) {
            P a{c + s * (half + .08f), y - .06f}, t{c, y + rise + .06f};
            coat(m, oak * 1.1f, Carving); beam(m, a, t, .24f, o - .06f, o);
            coat(m, clay, RoofTile);
            V e{c + s * (half + .20f), y - .08f, o + .05f}, r{c, y + rise + .20f, o + .05f}, b{0, 0, -o - .1f};
            m.quad(e, r, r + b, e + b); m.quad(r, e, e + b, r + b);
            wood(m); m.quad(e - V{0, .06f, 0}, r - V{0, .06f, 0}, r + b - V{0, .06f, 0}, e + b - V{0, .06f, 0});
            bracket(m, c + s * (half - .06f), y + .06f, 0, o - .08f, .85f, .13f);
        }
        wood(m); beam(m, {c, y + rise * .62f}, {c, y + rise + .10f}, .13f, o - .05f, o + .04f, true); m.lathe(c, o, {P{0, y + rise * .40f}, P{.05f, y + rise * .47f}, P{.03f, y + rise * .53f}, P{.055f, y + rise * .60f}, P{.05f, y + rise * .64f}}, 8);
        for (float s : {-1.f, 1.f}) { // directories beside the door
            float x = c + s * (g + .16f + (w / 2 - g - .62f) / 2);
            if (w / 2 - g - .62f < .5f) continue;
            bare(m, V{.10f, .10f, .11f}, Satin).box(x, 1.45f, z + .02f, .54f, .56f, .04f); m.box(x, 2.01f, z + .02f, .62f, .035f, .06f); m.box(x, 1.41f, z + .02f, .62f, .035f, .06f);
            V right = m.ex;
            for (int k = 0; k < 4; ++k) font.write(near, k == 1 ? "THE TAILOR" : k == 2 ? "STAMPS & COINS" : k == 3 ? "ENGRAVER" : "DIRECTORY", m.world({x, 1.90f - k * .115f, z + .043f}), right, {0, 1, 0}, .035f, gold, 0, .5f, .48f);
        }
        lantern(m, c, 2.92f, o - .12f, .9f, false);
        if (number % 2) { // an iron bin with scrolls
            float x = c - g - .52f; Builder q = m; q.origin.y += ramp(m, x);
            bare(q, iron, Satin).box(x, .05f, .30f, .42f, .82f, .34f); q.box(x, .87f, .15f, .46f, .26f, .04f); curl(q, {x, .55f, .48f}, {1, 0, 0}, .12f, 0, 1.f, .010f); curl(q, {x, .28f, .48f}, {-1, 0, 0}, .12f, pi, 1.f, .010f);
        }
        hanging(m, w * .12f, 3.05f, .06f, firm(number + 5).one, firm(number + 5).two, .92f);
    }
    // A gable towards the lane with its roof running back.
    void gable(Builder &m, Builder &g, float x0, float x1, float y, float z, float rise, float deep, bool window, Dice &dice) {
        const float c = (x0 + x1) / 2, h = (x1 - x0) / 2, over = .30f, k = rise / h;
        coat(g, cream, Roughcast); g.triangle({x0, y, z}, {x1, y, z}, {c, y + rise, z}, P{x0, y}, P{x1, y}, P{c, y + rise});
        const float t = z + .055f, b = z - .01f;
        wood(m);
        beam(m, {x0 - .1f, y + .08f}, {x1 + .1f, y + .08f}, .22f, b, t + .05f, true);
        beam(m, {x0 + h * .42f, y + rise * .42f}, {x1 - h * .42f, y + rise * .42f}, .14f, b, t);
        if (window) {
            const float w = std::min(.95f, h * .5f);
            casement(m, c - w / 2, c + w / 2, y + .28f, y + std::min(rise * .42f - .12f, 1.15f), z, 2, dice, .2f);
        } else beam(m, {c, y + .18f}, {c, y + rise * .42f}, .13f, b, t);
        beam(m, {c, y + rise * .48f}, {c, y + rise * .93f}, .13f, b, t);
        for (float s : {-1.f, 1.f}) {
            beam(m, {c + s * h * .60f, y + .18f}, {c + s * h * .28f, y + rise * .42f}, .12f, b, t - .01f);
            beam(m, {c + s * h * .30f, y + rise * .48f}, {c + s * h * .06f, y + rise * .82f}, .11f, b, t - .01f);
        }
        // Bargeboards, roof planes, finial.
        for (float s : {-1.f, 1.f}) {
            P a{c + s * (h + over), y - over * k + .05f}, e{c, y + rise + .05f};
            coat(m, oak * 1.15f, Carving); beam(m, a, e, .27f, z + over - .05f, z + over);
            V p{a.x + s * .05f, a.y + .13f, z + over + .06f}, q{c, e.y + .19f, z + over + .06f}, r{0, 0, -deep - over};
            coat(g, clay, RoofTile);
            float l = simd_length(P{q.x - p.x, q.y - p.y}), d = deep + over;
            V n = simd_normalize(V{s * (q.y - p.y), fabsf(q.x - p.x), 0});
            for (auto t : {std::array<int, 3>{0, 1, 2}, std::array<int, 3>{0, 2, 3}}) for (int i : t) { V at = i == 0 ? p : i == 1 ? q : i == 2 ? q + r : p + r; g.vertex(at, n, i == 0 || i == 1 ? 0 : d, i == 1 || i == 2 ? l : 0); }
            wood(m); m.quad(p - V{0, .07f, 0}, q - V{0, .07f, 0}, q - V{0, .07f, 0} + r, p - V{0, .07f, 0} + r);
        }
        wood(m); beam(m, {c, y + rise * .80f}, {c, y + rise + .30f}, .13f, z + over - .06f, z + over + .05f, true);
        bare(m, oak, Satin).lathe(c, z + over, {P{.05f, y + rise + .30f}, P{.02f, y + rise + .40f}, P{.06f, y + rise + .50f}, P{.015f, y + rise + .60f}, P{.004f, y + rise + 1.05f}}, 7);
    }
    // One house of the row, w wide. Its floor is level with the higher end of its piece of the lane.
    void house(Builder m, Builder g, float w, float depth, int number) {
        Dice dice(uint32_t(number * 977 + 41));
        const int style = number % 6;
        const float f1 = 3.45f, f2 = 6.35f, f3 = 9.05f, z1 = .06f, z2 = z1 + .18f;
        const bool entrance = number % 8 == 3 || number % 8 == 6;
        if (entrance) doorway(m, w, number); else shopfront(m, w, number, dice);
        // The upper floors stand out over the lower on carved ends of beams.
        frieze(m, oak * 1.2f, 0, w, f1 - .02f, f1 + .24f, z1 + .10f);
        wood(m); slab(m, 0, w, f1 - .06f, f1 - .02f, -.3f, z1 + .12f, "n"); slab(m, 0, w, f1 + .24f, f1 + .29f, z1 - .05f, z1 + .13f, "n");
        m.quad({0, f1 - .06f, -.35f}, {w, f1 - .06f, -.35f}, {w, f1 - .06f, z1 + .1f}, {0, f1 - .06f, z1 + .1f});
        for (float x : {.23f, w - .23f}) bracket(m, x, f1 - .05f, .06f, .26f, .52f, .26f);
        const float a = f1 + .27f;
        auto stucco = [&](float y0, float y1, float z, V c) { coat(g, c, Roughcast); face(g, 0, w, y0, y1, z); };
        auto cheeks = [&](float y0, float y1, float z) { coat(g, cream, Roughcast); for (float x : {0.f, w}) g.quad({x, y0, -.4f}, {x, y0, z}, {x, y1, z}, {x, y1, -.4f}); };
        const float mid = w * dice.range(.44f, .56f);
        if (style == 0 || style == 3) {
            // Timber framing on both floors.
            stucco(a, f2, z1, cream); cheeks(a, f2, z1);
            const float hw = std::min(w * .30f, 1.75f);
            timbers(m, 0, w, a, f2, z1, P{mid - hw, mid + hw}, a + .88f, f2 - .36f, number);
            casement(m, mid - hw, mid + hw, a + .88f, f2 - .36f, z1, std::max(3, int(lroundf(hw * 2 / .58f))), dice, .14f);
            wood(m); slab(m, 0, w, f2 - .02f, f2 + .02f, z1 - .1f, z2 + .06f, "n"); for (float x = .35f; x < w; x += .62f) bracket(m, x, f2, z1 + .05f, .16f, .26f, .12f);
            stucco(f2, f3, z2, cream); cheeks(f2, f3, z2);
            const float hv = std::min(w * .24f, 1.35f);
            timbers(m, 0, w, f2, f3, z2, P{mid - hv, mid + hv}, f2 + .85f, f3 - .42f, number + 1);
            casement(m, mid - hv, mid + hv, f2 + .85f, f3 - .42f, z2, std::max(2, int(lroundf(hv * 2 / .58f))), dice, .14f);
        } else if (style == 1 || style == 4) {
            // Brick below an oriel, stucco above.
            coat(g, white, CourtBrick); face(g, 0, w, a, f2 - .5f, z1); cheeks(a, f2, z1);
            stucco(f2 - .5f, f3, z1, cream); cheeks(f2, f3, z1);
            wood(m); beam(m, {0, f2 - .5f}, {w, f2 - .5f}, .14f, z1 - .01f, z1 + .05f, true);
            const float ox = style == 1 ? w * .36f : w * .62f;
            oriel(m, ox, std::min(1.15f, w * .2f), a + .55f, f3 - .25f, z1, .68f, 2, dice);
            const float cx = style == 1 ? w * .80f : w * .20f, cw = std::min(.75f, w * .12f);
            casement(m, cx - cw, cx + cw, a + .80f, f2 - .85f, z1, 2, dice, .2f); sill(m, cx - cw, cx + cw, a + .76f, z1);
            casement(m, cx - cw, cx + cw, f2 + .75f, f3 - .55f, z1, 2, dice, .2f); sill(m, cx - cw, cx + cw, f2 + .71f, z1);
        } else {
            // Cream stucco with courses of brick, casements, and a carved box on brackets.
            stucco(a, f3, z1, pale); cheeks(a, f3, z1);
            coat(m, white, CourtBrick); slab(m, 0, w, f2 - .10f, f2 + .06f, z1 - .02f, z1 + .05f, "n");
            const int n = w > 6.6f ? 3 : 2;
            for (int k = 0; k < n; ++k) {
                float x = w * (k + .5f) / n, cw = std::min(.72f, w * .11f);
                casement(m, x - cw, x + cw, a + .80f, a + 2.02f, z1, 2, dice, .22f); sill(m, x - cw, x + cw, a + .76f, z1);
                casement(m, x - cw * .9f, x + cw * .9f, f2 + .82f, f2 + 1.95f, z1, 2, dice, .22f); sill(m, x - cw * .9f, x + cw * .9f, f2 + .78f, z1);
                if (k == number % n) { // shutters and the box
                    coat(m, oak * 1.05f, Timber, Satin); for (float s : {-1.f, 1.f}) m.box(x + s * (cw + .30f), a + .78f, z1 + .03f, .40f, 1.28f, .045f);
                    frieze(m, oak * 1.2f, x - cw - .35f, x + cw + .35f, a + .30f, a + .72f, z1 + .42f);
                    wood(m); for (float s : {-1.f, 1.f}) { float e = x + s * (cw + .35f); m.quad({e, a + .30f, z1}, {e, a + .30f, z1 + .42f}, {e, a + .72f, z1 + .42f}, {e, a + .72f, z1}); }
                    slab(m, x - cw - .39f, x + cw + .39f, a + .72f, a + .77f, z1, z1 + .46f, "n"); slab(m, x - cw - .39f, x + cw + .39f, a + .25f, a + .30f, z1, z1 + .46f, "n");
                    for (float s : {-1.f, 0.f, 1.f}) bracket(m, x + s * cw, a + .26f, z1, .36f, .34f, .11f);
                }
            }
        }
        // Roofs: a gable towards the lane, or eaves, or a wall with teeth.
        const float zt = style == 0 || style == 3 ? z2 : z1;
        const float ridge = f3 + 2.9f, hz = -depth / 2;
        auto mainRoof = [&](float eave) {
            coat(g, clay, RoofTile);
            float l = hypotf(ridge - f3, eave - hz);
            V n = simd_normalize(V{0, eave - hz, ridge - f3});
            auto slope = [&](float z0, V nn) { V p[] = {{0, f3, z0}, {w, f3, z0}, {w, ridge, hz}, {0, ridge, hz}}; P t[] = {{0, 0}, {w, 0}, {w, l}, {0, l}}; for (int i : {0, 1, 2, 0, 2, 3}) g.vertex(p[i], nn, t[i].x, t[i].y); };
            slope(eave, n); slope(-depth - .2f, V{0, n.y, -n.z});
            coat(g, white, CourtBrick); for (float x : {0.f, w}) g.triangle({x, f3, zt}, {x, f3, -depth}, {x, ridge, hz}, P{0, 0}, P{depth, 0}, P{depth / 2, 2.9f});
        };
        switch (style) {
        case 0: mainRoof(zt + .30f); gable(m, g, .12f, w - .12f, f3, zt + .16f, std::min(w * .46f, 3.0f), 3.4f, true, dice); break;
        case 3: mainRoof(zt + .30f); for (int k = 0; k < 2; ++k) gable(m, g, w * k / 2 + .1f, w * (k + 1) / 2 - .1f, f3, zt + .12f, w * .26f, 2.6f, k == 0, dice); break;
        case 1: mainRoof(zt + .35f); gable(m, g, w * .10f, w * .64f, f3 - .1f, zt + .22f, w * .28f, 2.8f, false, dice); break;
        case 4: mainRoof(zt + .35f); gable(m, g, w * .36f, w * .90f, f3 - .1f, zt + .22f, w * .28f, 2.8f, true, dice); break;
        case 2: { // battlements
            stucco(f3, f3 + .75f, z1, pale); coat(g, pale, Roughcast); g.quad({w, f3 - .5f, -.35f}, {0, f3 - .5f, -.35f}, {0, f3 + .75f, -.35f}, {w, f3 + .75f, -.35f});
            coat(m, white, CourtBrick); slab(m, 0, w, f3 - .02f, f3 + .10f, z1 - .02f, z1 + .06f, "n");
            for (float x = .30f; x < w - .1f; x += .95f) { coat(g, pale, Roughcast); slab(g, x - .26f, x + .26f, f3 + .75f, f3 + 1.25f, -.35f, z1 + .001f, "b"); coat(m, carved, Render); slab(m, x - .29f, x + .29f, f3 + 1.25f, f3 + 1.31f, -.38f, z1 + .03f, ""); }
            coat(g, V{.5f, .5f, .5f}, Roofing).quad({0, f3 + .1f, -.3f}, {w, f3 + .1f, -.3f}, {w, f3 + .1f, -depth}, {0, f3 + .1f, -depth});
            break;
        }
        default: mainRoof(zt + .45f); wood(m); m.quad({0, f3 - .02f, zt}, {w, f3 - .02f, zt}, {w, f3 - .02f, zt + .46f}, {0, f3 - .02f, zt + .46f}); beam(m, {0, f3 + .02f}, {w, f3 + .02f}, .16f, zt + .40f, zt + .47f, true); for (float x = .2f; x < w; x += .5f) bracket(m, x, f3 - .03f, zt, .34f, .22f, .08f);
        }
        // The back of the row.
        coat(g, V{.85f, .80f, .78f}, CourtBrick); g.quad({w, -.8f, -depth}, {0, -.8f, -depth}, {0, f3, -depth}, {w, f3, -depth});
        // Pipes, boards, banners.
        bare(m, V{.12f, .11f, .11f}, Satin);
        const float px = w - .07f;
        m.tube({px, 3.5f, z1 + .11f}, {px, f3 - .7f, z1 + .11f}, .048f, .048f, 8); for (float y = 4.1f; y < f3 - 1; y += 1.5f) m.lathe(px, z1 + .11f, {P{.05f, y}, P{.066f, y + .01f}, P{.066f, y + .07f}, P{.05f, y + .08f}}, 8);
        m.box(px, f3 - .72f, z1 + .15f, .26f, .32f, .24f); m.box(px, f3 - .42f, z1 + .15f, .32f, .05f, .30f);
        if (number % 3 == 0) directory(m, w * .10f, 4.95f, z1 + .06f, number);
        if (number % 5 == 1) banner(m, w * .12f, 7.10f, z1 + .06f, number);
        if (number % 4 == 2) lantern(m, w * .88f, 5.3f, z1 + .55f, 1.25f);
    }
    void row(P a, P b, std::vector<float> widths, int number, float depth) {
        P d = b - a;
        const float length = simd_length(d);
        d /= length;
        float sum = 0, at = 0;
        for (float w : widths) sum += w;
        for (float w : widths) {
            w *= length / sum;
            P p = a + d * at, q = a + d * (at + w);
            const float y0 = level(p), y1 = level(q), y = std::max(y0, y1) + .02f;
            Builder m(near), g(far);
            m.along({p.x, y, p.y}, d); g.along({p.x, y, p.y}, d);
            house(m, g, w, depth, number);
            if (number % 3 == 0) lights.push_back(simd_float4{(p.x + q.x) / 2 - d.y * 1.1f, y + 3.f, (p.y + q.y) / 2 + d.x * 1.1f, .34f});
            at += w;
            ++number;
        }
    }

    // The two ends ---------------------------------------------------------------------------------------------------
    struct Rib { P at, out; }; // a point of an arch, and the way out of it
    // A four-centred arch: tight shoulders, then nearly straight to its point. From the right foot over to the left.
    static std::vector<Rib> tudor(float half, float spring, float rise) {
        const float r = half * .50f, R = hypotf(half - r, rise), end = acosf(-r / R) - atan2f(rise, half - r);
        std::vector<Rib> q{{P{half, 0}, P{1, 0}}};
        for (int k = 0; k <= 7; ++k) { float a = end * k / 7; P n{cosf(a), sinf(a)}; q.push_back({P{half - r + r * n.x, spring + r * n.y}, n}); }
        P last = q.back().at, n = q.back().out;
        for (int k = 1; k < 4; ++k) q.push_back(Rib{last + (P{0, spring + rise} - last) * (k / 4.f), n});
        q.push_back({P{0, spring + rise}, P{0, 1 / std::max(.3f, n.y)}});
        for (size_t k = q.size() - 1; k-- > 0;) q.push_back({P{-q[k].at.x, q[k].at.y}, P{-q[k].out.x, q[k].out.y}});
        return q;
    }
    // The arch with its carved border, and the carved field above it up to `top`. Everything stands before the wall at 0.
    void archway(Builder &m, float half, float spring, float rise, float field, float top, float proud, float deep, float under) {
        auto q = tudor(half, spring, rise);
        q.front().at.y = q.back().at.y = -under;
        const float w = .30f;
        float run = 0;
        for (size_t k = 0; k + 1 < q.size(); ++k) {
            Rib a = q[k], b = q[k + 1];
            float l = simd_length(b.at - a.at);
            auto at = [&](const Rib &r, float o, float z) { P p = r.at + r.out * o; return V{p.x, p.y, z}; };
            auto strip = [&](float o0, float z0, float o1, float z1, float u0, float u1) { // round the arch
                V p0 = at(a, o0, z0), p1 = at(b, o0, z0), p2 = at(b, o1, z1), p3 = at(a, o1, z1), n = simd_cross(p1 - p0, p3 - p0);
                n = simd_normalize(n) * (n.z + 1e-6f < 0 ? -1.f : 1.f);
                m.vertex(p0, n, u0, run); m.vertex(p1, n, u0, run + l); m.vertex(p2, n, u1, run + l); m.vertex(p0, n, u0, run); m.vertex(p2, n, u1, run + l); m.vertex(p3, n, u1, run);
            };
            coat(m, carved, Render); strip(0, -deep, 0, proud - .06f, 0, .2f); strip(0, proud - .06f, .05f, proud, 0, .08f);
            coat(m, carved, Carving); strip(.05f, proud, w - .05f, proud, 0, .30f);
            coat(m, carved, Render); strip(w - .05f, proud, w - .02f, proud + .04f, 0, .05f); strip(w - .02f, proud + .04f, w + .02f, proud + .04f, 0, .05f); strip(w + .02f, proud + .04f, w + .05f, proud - .07f, 0, .1f);
            // The field above.
            P c = a.at + a.out * (w + .04f), e = b.at + b.out * (w + .04f);
            if (std::max(c.y, e.y) > spring - .01f && fabsf(c.x - e.x) > 1e-4f) {
                coat(m, carved, Carving);
                V n{0, 0, 1};
                float z = proud - .07f;
                auto put = [&](P p) { m.vertex({p.x, p.y, z}, n, p.x, p.y); };
                P t0{c.x, top}, t1{e.x, top};
                put(c); put(t0); put(t1); put(c); put(t1); put(e);
            }
            run += l;
        }
        coat(m, carved, Carving);
        const float edge = half + w + .04f;
        for (float s : {-1.f, 1.f}) if (field > edge) face(m, std::min(s * edge, s * field), std::max(s * edge, s * field), spring, top, proud - .07f);
        coat(m, carved, Render);
        for (float s : {-1.f, 1.f}) if (field > edge) face(m, std::min(s * edge, s * field), std::max(s * edge, s * field), -under, spring, proud - .07f);
        // Keystone and frame.
        const float y = spring + rise;
        slab(m, -.10f, .10f, y - .03f, y + .36f, 0, proud + .09f, "n");
        frieze(m, carved, -.07f, .07f, y + .05f, y + .28f, proud + .092f);
        coat(m, carved, Render);
        slab(m, -field, field, top, top + .07f, 0, proud + .02f, "n");
        for (float s : {-1.f, 1.f}) slab(m, s * field - .04f, s * field + .04f, -under, top, 0, proud - .02f, "n");
    }
    // A man of stone in doublet and hose, one hand on his chest.
    static void statue(Builder &m, float y, float z, float k, bool cat) {
        coat(m, V{.97f, .96f, .92f}, Render);
        auto at = [&](float x, float h, float d) { return V{x * k, y + h * k, z + d * k}; };
        auto body = [&](float x, float d, std::vector<P> q, int sides = 12) { for (P &p : q) p = P{p.x * k, y + p.y * k}; m.lathe(x * k, z + d * k, q, sides); };
        body(0, 0, {P{.26f, 0}, P{.26f, .05f}, P{0, .05f}});
        for (float s : {-1.f, 1.f}) {
            m.tube(at(s * .10f, .12f, 0), at(s * .095f, .50f, .01f), .050f * k, .062f * k, 9); m.tube(at(s * .095f, .50f, .01f), at(s * .085f, .92f, 0), .060f * k, .090f * k, 9);
            m.tube(at(s * .10f, .08f, -.03f), at(s * .12f, .07f, .15f), .05f * k, .035f * k, 8, true); m.tube(at(s * .10f, .05f, 0), at(s * .10f, .14f, 0), .052f * k, .048f * k, 8);
            body(s * .09f, 0, {P{.085f, .74f}, P{.135f, .80f}, P{.145f, .88f}, P{.11f, .98f}}, 10); // puffed breeches
        }
        body(0, 0, {P{.18f, .96f}, P{.205f, 1.00f}, P{.13f, 1.10f}, P{.165f, 1.26f}, P{.185f, 1.38f}, P{.155f, 1.47f}, P{.06f, 1.52f}, P{.055f, 1.56f}});
        body(0, .01f, {P{.06f, 1.535f}, P{.135f, 1.55f}, P{.14f, 1.575f}, P{.06f, 1.585f}}, 16); // ruff
        body(0, .02f, {P{0, 1.56f}, P{.06f, 1.60f}, P{.078f, 1.68f}, P{.080f, 1.74f}, P{.06f, 1.81f}, P{0, 1.835f}});
        body(0, 0, {P{.13f, 1.765f}, P{.135f, 1.775f}, P{.085f, 1.785f}, P{.088f, 1.86f}, P{.06f, 1.885f}, P{0, 1.89f}});
        m.tube(at(.19f, 1.40f, 0), at(.27f, 1.14f, .03f), .062f * k, .050f * k, 8, true); m.tube(at(.27f, 1.14f, .03f), at(.08f, 1.26f, .18f), .046f * k, .034f * k, 8, true);
        m.tube(at(-.19f, 1.40f, 0), at(-.27f, 1.12f, 0), .062f * k, .050f * k, 8, true); m.tube(at(-.27f, 1.12f, 0), at(-.24f, .88f, .08f), .046f * k, .034f * k, 8, true);
        ball(m, at(.07f, 1.26f, .19f), .042f * k, 7, 5); ball(m, at(-.24f, .85f, .09f), .042f * k, 7, 5);
        if (cat) { ball(m, at(.22f, .20f, .10f), .085f * k, 8, 5, 1.3f); ball(m, at(.22f, .36f, .15f), .055f * k, 8, 5); m.tube(at(.22f, .10f, .02f), at(.30f, .34f, -.05f), .022f * k, .014f * k, 6); for (float s : {-1.f, 1.f}) m.tube(at(.22f + s * .03f, .40f, .15f), at(.22f + s * .035f, .45f, .15f), .018f * k, .002f, 4); }
    }
    // The castle-like wall that closes the lane: an arch below, a statue in its niche, a round tower on either hand.
    void endWall(float s, float dir, float half) {
        const P c = place(s, (wall(s, false) + wall(s, true)) / 2), out = way * dir, d{out.y, -out.x};
        const float reach = (wall(s, true) - wall(s, false)) / 2 + .25f, y = level(place(s, 0)) + .01f;
        Builder m(near), g(far);
        m.along({c.x, y, c.y}, d); g.along({c.x, y, c.y}, d);
        Dice dice(uint32_t(s) + 77u);
        const float bay = half + .40f, spring = 1.95f, rise = .98f, top = 4.20f, high = 12.3f;
        // The arch and its carved field.
        archway(m, half, spring, rise, bay, top, .16f, .32f, .6f);
        for (P q : {P{0, 3.38f}, P{-bay * .70f, 2.92f}, P{bay * .70f, 2.92f}}) shield(m, q.x, q.y, .10f, q.x == 0 ? .42f : .32f, 0);
        frieze(m, carved, -bay, bay, top + .07f, top + .36f, .14f);
        coat(m, carved, Render); slab(m, -bay - .02f, bay + .02f, top + .36f, top + .50f, 0, .22f, "n");
        coat(g, pale, Roughcast); face(g, -reach, reach, top, high, 0);
        // Beside the arch: painted blocks, a small window, and a row of shields.
        for (float e : {-1.f, 1.f}) {
            float a = e * (bay + .04f), b = e * reach;
            coat(g, pale, Render); face(g, std::min(a, b), std::max(a, b), -.6f, top, .02f);
            bare(m, V{.62f, .54f, .40f}); for (float h = .42f; h < 3.2f; h += .42f) face(m, std::min(a, b), std::max(a, b), h, h + .007f, .024f);
            bare(m, V{.09f, .09f, .095f}, Satin); slab(m, std::min(a, b), std::max(a, b), -.6f, .13f, 0, .045f, "n");
            float x = (a + b) / 2, w = std::min(.62f, (reach - bay) * .55f);
            if (reach - bay > .55f) {
                leads(m, x - w / 2, x + w / 2, 1.15f, 2.15f, .03f, V{.16f, .13f, .11f});
                wood(m); for (float t : {-1.f, 1.f}) beam(m, {x + t * w / 2, 1.1f}, {x + t * w / 2, 2.2f}, .07f, .0f, .09f); for (float t : {1.1f, 2.2f}) beam(m, {x - w / 2 - .035f, t}, {x + w / 2 + .035f, t}, .07f, 0, .09f, true);
                sill(m, x - w / 2, x + w / 2, 1.06f, .02f);
            }
            for (int k = 0; k < 2; ++k) shield(m, e * (bay + .28f + k * .40f), 2.62f, .035f, .30f, 1 + (k + (e > 0 ? 2 : 0)) % 4);
        }
        // Windows beside the statue, and one above it.
        const float wx = std::min(bay * .62f, bay - .42f), ww = .27f;
        for (float e : {-1.f, 1.f}) for (float h : {5.05f, 7.05f}) {
            casement(m, e * wx - ww, e * wx + ww, h, h + (h > 6 ? 1.45f : 1.15f), 0, 1, dice, .3f);
            sill(m, e * wx - ww, e * wx + ww, h - .04f, 0);
        }
        casement(m, -.70f, .70f, 9.75f, 10.75f, 0, 3, dice, .1f); sill(m, -.70f, .70f, 9.71f, 0);
        coat(m, pale, Render); for (float e : {-1.f, 1.f}) { slab(m, e * bay * .62f - .34f, e * bay * .62f + .34f, 6.72f, 6.79f, 0, .05f, "n"); }
        slab(m, -.42f, .42f, 9.32f, 9.38f, 0, .05f, "n");
        // The niche: a corbel with little windows, blue behind the figure, twisted columns, a gothic canopy and its spire.
        coat(m, carved, Render);
        auto ring = [&](float y0, float y1, float r0, float r1) { for (int k = 0; k < 4; ++k) { float a = pi * k / 4, b = pi * (k + 1) / 4; V p{cosf(a) * r0, y0, sinf(a) * r0 * .8f}, q{cosf(b) * r0, y0, sinf(b) * r0 * .8f}, u{cosf(b) * r1, y1, sinf(b) * r1 * .8f}, v{cosf(a) * r1, y1, sinf(a) * r1 * .8f}; m.quad(p, q, u, v); } };
        ring(4.45f, 4.72f, .10f, .40f); ring(4.72f, 5.12f, .40f, .40f); ring(5.12f, 5.18f, .40f, .47f); ring(5.18f, 5.26f, .47f, .47f); ring(5.26f, 5.262f, .47f, 0);
        m.paint(V{.14f, .11f, .09f}, Leaded, 0); for (int k = 0; k < 4; ++k) { float a = pi * (k + .5f) / 4; V n{cosf(a), 0, sinf(a) * .8f}, r{-sinf(a), 0, cosf(a) * .8f}; V q = n * .385f; m.quad(q - r * .08f + V{0, 4.80f, 0}, q + r * .08f + V{0, 4.80f, 0}, q + r * .08f + V{0, 5.05f, 0}, q - r * .08f + V{0, 5.05f, 0}); }
        bare(m, V{.60f, .80f, .92f}, Matte); face(m, -.34f, .34f, 5.26f, 7.42f, .012f);
        statue(m, 5.27f, .20f, 1.02f, dir < 0);
        coat(m, carved, Render);
        for (float e : {-1.f, 1.f}) { m.tube({e * .385f, 5.26f, .13f}, {e * .385f, 7.30f, .13f}, .038f, .038f, 8); m.box(e * .385f, 7.28f, .13f, .12f, .10f, .12f); for (int k = 0; k < 9; ++k) { float a = k * 1.3f; m.tube({e * .385f + cosf(a) * .03f, 5.36f + k * .21f, .13f + sinf(a) * .03f}, {e * .385f + cosf(a + 1.3f) * .03f, 5.57f + k * .21f, .13f + sinf(a + 1.3f) * .03f}, .020f, .020f, 5); } }
        ring(7.36f, 7.40f, .44f, .50f); ring(7.40f, 7.78f, .50f, .50f); ring(7.78f, 7.88f, .50f, .56f); ring(7.88f, 7.93f, .56f, .50f); ring(7.93f, 8.55f, .30f, .11f); ring(8.55f, 9.30f, .11f, .01f);
        for (int k = 0; k <= 4; ++k) { float a = pi * k / 4; m.tube({cosf(a) * .49f, 7.42f, sinf(a) * .39f}, {cosf(a) * .47f, 7.16f, sinf(a) * .37f}, .035f, .006f, 5); }
        for (float e : {-1.f, 1.f}) lantern(m, e * bay * .58f, 6.55f, .30f, .95f);
        // Towers.
        const float r = std::min(1.22f, reach - bay * .72f), tx = bay + r * .62f, tz = -.10f;
        for (float e : {-1.f, 1.f}) {
            auto drum = [&](Builder &b, float y0, float y1, float r0, float r1) { std::vector<P> q{P{r0, y0}, P{r1, y1}}; b.lathe(e * tx, tz, q, 32); };
            coat(g, pale, Roughcast); drum(g, 4.05f, 11.55f, r, r); drum(g, 3.40f, 4.05f, .12f, r);
            coat(g, pale, Render); for (float h : {8.95f, 10.95f}) { drum(g, h, h + .10f, r, r + .10f); drum(g, h + .10f, h + .20f, r + .10f, r + .10f); drum(g, h + .20f, h + .30f, r + .10f, r + .20f); drum(g, h + .30f, h + .42f, r + .20f, r + .20f); }
            coat(g, pale, Roughcast); drum(g, 11.35f, 12.45f, r + .20f, r + .20f); drum(g, 9.37f, 10.95f, r + .12f, r);
            for (int k = 0; k < 10; ++k) { float a = k * 2 * pi / 10; Builder b = turned(g, {e * tx + cosf(a) * (r + .06f), 0, tz + sinf(a) * (r + .06f)}, P{-sinf(a), cosf(a)}); coat(b, pale, Roughcast).box(0, 12.45f, 0, .44f, .52f, .30f); }
            coat(m, white, CourtBrick); for (int k = 0; k < 12; ++k) { float a = -.3f + k * .30f, b = a + .30f; float h = 8.42f + (k % 2 ? .16f : 0); V p{e * tx + cosf(a) * (r + .012f), h, tz + sinf(a) * (r + .012f)}, q{e * tx + cosf(b) * (r + .012f), h, tz + sinf(b) * (r + .012f)}, u{0, .08f, 0}; m.quad(p, q, q + u, p + u); }
            // The tall window, turned a little towards the middle.
            float a = pi / 2 + e * .30f;
            Builder b = turned(m, {e * tx + cosf(a) * (r + .01f), 0, tz + sinf(a) * (r + .01f)}, P{sinf(a), -cosf(a)});
            const float w = std::min(.33f, r * .30f), y0 = 4.75f, y1 = 7.75f;
            b.paint(V{.62f, .60f, .55f}, Leaded, 2); face(b, -w, w, y0, y1 - w * 1.2f, .035f);
            for (int k = 0; k < 6; ++k) { auto pt = [&](float t) { return V{w * (1 - t), y1 - w * 1.2f + w * 1.2f * sinf(t * pi / 2), .035f}; }; V p = pt(k / 6.f), q = pt((k + 1) / 6.f), base{0, y1 - w * 1.2f, .035f}; for (float o : {-1.f, 1.f}) { b.vertex({base.x, base.y, base.z}, {0, 0, 1}, 0, base.y); b.vertex({o * p.x, p.y, p.z}, {0, 0, 1}, o * p.x, p.y); b.vertex({o * q.x, q.y, q.z}, {0, 0, 1}, o * q.x, q.y); } }
            wood(b); for (float o : {-1.f, 1.f}) { beam(b, {o * (w + .02f), y0}, {o * (w + .02f), y1 - w * 1.2f}, .08f, -.02f, .09f); P last{o * (w + .02f), y1 - w * 1.2f}; for (int k = 1; k <= 6; ++k) { float t = k / 6.f; P next{o * (w + .02f) * (1 - t), y1 - w * 1.2f + (w * 1.2f + .05f) * sinf(t * pi / 2)}; beam(b, last, next, .08f, -.02f, .09f); last = next; } }
            beam(b, {-w - .06f, y0 - .03f}, {w + .06f, y0 - .03f}, .08f, -.02f, .11f, true);
            coat(b, white, CourtBrick); b.quad({-w - .10f, y0 - .55f, .02f}, {w + .10f, y0 - .55f, .02f}, {w + .04f, y0 - .06f, .15f}, {-w - .04f, y0 - .06f, .15f}); for (float o : {-1.f, 1.f}) b.triangle({o * (w + .10f), y0 - .55f, .02f}, {o * (w + .04f), y0 - .06f, .15f}, {o * (w + .04f), y0 - .06f, -.05f}, P{0, 0}, P{.5f, 0}, P{0, .2f});
        }
        // Teeth on the wall between them, and its back.
        for (float x = -bay; x <= bay + .01f; x += bay * 2 / 3) { coat(g, pale, Roughcast); slab(g, x - .30f, x + .30f, high, high + .50f, -.35f, 0, "b"); }
        coat(g, pale, Roughcast); g.quad({reach, 5, -.35f}, {-reach, 5, -.35f}, {-reach, high, -.35f}, {reach, high, -.35f}); g.quad({-reach, high, 0}, {reach, high, 0}, {reach, high, -.35f}, {-reach, high, -.35f});
        lantern(m, 0, 11.75f, .42f, 1.3f);
    }
    // The way through the building at either end: striped marble between lit windows, under dark beams.
    void passage(float s0, float s1, float half) {
        const float w = half + .42f, L = s1 - s0, y1 = std::max(level(place(s0, 0)), level(place(s1, 0)));
        const bool south = s1 < 10;
        const float z0 = south ? .32f : -.30f, high = 3.55f; // the axis of this passage beside the lane's
        // Floor: whole stripes across, following the slope.
        const int turn = int(lroundf(atan2f(way.y, way.x) / pi * 256)) + 256;
        Builder f(far);
        f.frame({0, 0, 0});
        f.paint(white); f.kind = Earth; f.param = float(11 + 16 * (turn % 256));
        const int n = int(ceilf(L));
        for (int k = 0; k < n; ++k) {
            float a = s0 + L * k / n, b = s0 + L * (k + 1) / n;
            auto at = [&](float s, float z) { P p = place(s, z0 + z); return V{p.x, level(p) + .004f, p.y}; };
            f.quad(at(a, -w - .1f), at(a, w + .1f), at(b, w + .1f), at(b, -w - .1f));
        }
        for (float e : {-1.f, 1.f}) {
            P a = place(e > 0 ? s1 : s0, z0 + e * w), b = place(e > 0 ? s0 : s1, z0 + e * w), d = simd_normalize(b - a); // seen from the passage, to the right
            rails.push_back({a, b, y1 - 2, y1 + 3});
            const int bays = std::max(2, int(lroundf(L / 3.6f)));
            for (int k = 0; k < bays; ++k) {
                P p = a + d * (L * k / bays), q = a + d * (L * (k + 1) / bays);
                Dice dice(uint32_t(1000 + k + (e > 0 ? 40 : 0) + (south ? 100 : 0)));
                const float y = std::max(level(p), level(q)) + .02f, l = L / bays, h = y1 + high - y;
                Builder m(near);
                m.along({p.x, y, p.y}, d);
                pier(m, 0, .34f, h, -.02f); if (k == bays - 1) pier(m, l - .30f, l, h, -.02f);
                const float x0 = .34f, x1 = k == bays - 1 ? l - .30f : l;
                glazing(m, x0, x1, -.10f, .42f, 2.40f, std::min(h, 3.05f), oak, Adzed);
                room(m, x0, x1, -.11f, .95f, 2.95f, k % 2 ? Watches : Jeweller, dice);
                wood(m); slab(m, 0, l, std::min(h, 3.05f), h + .02f, -.25f, .02f, "n");
                lantern(m, .17f, 2.75f, .28f, .85f);
            }
        }
        // Beams and boards of the ceiling.
        for (int k = 0; k <= n / 2; ++k) {
            float s = s0 + .25f + (L - .5f) * k / (n / 2);
            Builder m(near);
            P p = place(s, z0);
            m.along({p.x, y1 + high, p.y}, east);
            wood(m).box(0, -.24f, 0, 2 * w + .2f, .24f, .20f);
        }
        Builder m(near);
        P c = place((s0 + s1) / 2, z0);
        m.along({c.x, y1 + high, c.y}, way);
        coat(m, pale, Render).quad({-L / 2, 0, -w - .1f}, {L / 2, 0, -w - .1f}, {L / 2, 0, w + .1f}, {-L / 2, 0, w + .1f});
        for (int k = 0; k < 4; ++k) { float x = L * ((k + .5f) / 4 - .5f); m.paint(V{1.7f, 1.45f, 1.05f}, Lamp).lathe(x, 0, {P{0, -.05f}, P{.10f, -.05f}}, 12); bare(m, iron, Satin).lathe(x, 0, {P{.10f, -.052f}, P{.13f, -.02f}, P{.13f, 0}}, 12); }
        for (float t : {.25f, .75f}) { P p = place(s0 + L * t, z0); lights.push_back(simd_float4{p.x, y1 + 2.9f, p.y, .30f}); }
    }
    // The street fronts: brick piers and a carved arch, a clock in its bay above them, gables on either side.
    void front(P at, P outward, float left, float right, bool hay) {
        const P d{outward.y, -outward.x};
        const float y = level(at + outward * .6f) + .01f, y2 = level(at - outward * 1.f), lift = std::max(0.f, y2 - y);
        Builder m(near), g(far);
        m.along({at.x, y, at.y}, d); g.along({at.x, y, at.y}, d);
        Dice dice(hay ? 501u : 502u);
        const float half = 1.52f, spring = 2.10f + lift * .5f, rise = 1.12f, bay = half + .55f, top = 4.95f, pw = .86f;
        archway(m, half, spring, rise, bay, top, .30f, .5f, .6f);
        for (float e : {-1.f, 1.f}) shield(m, e * (bay - .52f), 3.62f, .24f, .40f, 0);
        // Iron teeth in the arch, and gates that stand open.
        bare(m, iron, Satin);
        auto ribs = tudor(half, spring, rise);
        for (int k = -4; k <= 4; ++k) { float x = k * half * .19f, ytop = spring; for (size_t i = 0; i + 1 < ribs.size(); ++i) { P a = ribs[i].at, b = ribs[i + 1].at; if ((a.x - x) * (b.x - x) <= 0 && fabsf(a.x - b.x) > 1e-4f) ytop = std::max(ytop, a.y + (b.y - a.y) * (x - a.x) / (b.x - a.x)); } m.box(x, spring + .22f, .02f, .055f, ytop - spring - .2f, .02f); m.tube({x, spring + .24f, .02f}, {x, spring + .08f, .02f}, .040f, .004f, 4); }
        m.box(0, spring + .42f, .03f, half * 1.72f, .055f, .02f);
        for (float e : {-1.f, 1.f}) { for (int k = 0; k <= 8; ++k) m.tube({e * half * .97f, .08f, -.10f - k * .17f}, {e * half * .97f, 1.98f, -.10f - k * .17f}, .012f, .012f, 5); for (float h : {.10f, .42f, 1.60f, 1.95f}) m.tube({e * half * .97f, h, -.06f}, {e * half * .97f, h, -1.50f}, .013f, .013f, 5); }
        // Brick piers with small tiled gables.
        for (float e : {-1.f, 1.f}) {
            float x = e * (bay + pw / 2);
            coat(m, white, CourtBrick); slab(m, x - pw / 2, x + pw / 2, -.6f, 4.75f, -.2f, .46f, "nb");
            m.triangle({x - pw / 2 - .05f, 4.75f, .46f}, {x + pw / 2 + .05f, 4.75f, .46f}, {x, 5.75f, .46f}, P{0, 0}, P{pw, 0}, P{pw / 2, 1});
            coat(m, clay, RoofTile); for (float o : {-1.f, 1.f}) { V p{x + o * (pw / 2 + .14f), 4.66f, .54f}, q{x, 5.90f, .54f}, b{0, 0, -.74f}; m.quad(p, q, q + b, p + b); coat(m, clay * .8f, RoofTile); m.quad(p, q, q - V{0, .07f, 0}, p - V{0, .07f, 0}); coat(m, clay, RoofTile); }
            bare(m, V{.09f, .09f, .095f}, Satin); slab(m, x - pw / 2 - .015f, x + pw / 2 + .015f, -.6f, .20f, 0, .475f, "nb");
            shield(m, x, hay ? 2.55f : 3.95f, .465f, .50f, e < 0 ? 1 : 2);
            // The iron sign on its long plate.
            bare(m, iron, Satin); slab(m, x - .10f, x + .10f, hay ? 3.25f : 2.05f, hay ? 4.60f : 3.75f, .46f, .50f, "");
            hanging(m, x, hay ? 4.05f : 3.15f, .50f, "Ye London", "Court", .74f, V{.075f, .075f, .08f});
            // The bronze plate.
            bare(m, V{.34f, .35f, .32f}, Metal); slab(m, x - .27f, x + .27f, 1.15f, 1.95f, .46f, .49f, "");
            for (int k = 0; k < 5; ++k) { static const char *words[] = {"London Court", "opened in", "1937", "for shops", "and offices"}; font.write(near, Font::gothic(words[k]), m.world({x, 1.79f - k * .135f, .494f}), m.ex, {0, 1, 0}, k ? .052f : .068f, V{.62f, .63f, .58f}, 0, .5f, .48f); }
        }
        // Shops beside the arch.
        const float inner = bay + pw, f1 = 5.0f, f2 = 8.05f, f3 = 10.9f;
        for (float e : {-1.f, 1.f}) {
            const float a = e < 0 ? -left : inner, b = e < 0 ? -inner : right, w = b - a;
            Builder q = m, h = g;
            q.origin = m.world({a, 0, 0}); h.origin = q.origin;
            if (w > 1.6f) {
                pier(q, 0, .34f, 4.4f, 0); pier(q, w - .34f, w, 4.4f, 0);
                glazing(q, .34f, w - .34f, -.12f, .42f, 2.55f, 3.45f, oak, Adzed);
                room(q, .34f, w - .34f, -.13f, 2.1f, 3.25f, e < 0 ? Jeweller : Leather, dice);
                wood(q); slab(q, .3f, w - .3f, 3.40f, 3.75f, -.3f, .04f, "nb");
                font.write(near, Font::gothic(hay ? (e < 0 ? "Goldsmith" : "The Luggage Shop") : (e < 0 ? "Diamonds" : "Fine Leather")), q.world({w / 2, 3.50f, .05f}), q.ex, {0, 1, 0}, .20f, gold, 0, .5f, w - .9f);
                awning(q, .10f, w - .10f, 4.05f, .06f, 1.35f, .95f);
            }
            coat(h, white, CourtBrick); face(h, 0, w, 3.75f, f1, .02f);
            // First floor: stucco with leaded windows between courses of brick.
            coat(h, cream, Roughcast); face(h, 0, w, f1, f2, .0f);
            coat(q, white, CourtBrick); slab(q, 0, w, f1 - .12f, f1 + .06f, -.02f, .10f, "n");
            const int n = w > 3.4f ? 2 : 1;
            for (int k = 0; k < n; ++k) {
                float x = w * (k + .5f) / n, c = std::min(.78f, w / n * .36f);
                casement(q, x - c, x + c, f1 + .75f, f1 + 2.35f, 0, 2, dice, .15f); sill(q, x - c, x + c, f1 + .71f, 0);
                coat(q, cream, Render); slab(q, x - c - .22f, x + c + .22f, f1 + 2.52f, f1 + 2.60f, 0, .06f, "n");
            }
            // Second floor and gable: timber, standing out on brackets.
            const float zt = .42f;
            frieze(q, oak * 1.2f, 0, w, f2 - .02f, f2 + .26f, zt + .06f);
            wood(q); q.quad({0, f2 - .02f, 0}, {w, f2 - .02f, 0}, {w, f2 - .02f, zt + .06f}, {0, f2 - .02f, zt + .06f});
            for (float x = .25f; x < w; x += std::max(.6f, (w - .5f) / 4)) bracket(q, x, f2 - .02f, 0, zt, .55f, .14f);
            coat(h, cream, Roughcast); face(h, 0, w, f2 + .26f, f3, zt); for (float x : {0.f, w}) h.quad({x, f2, -.2f}, {x, f2, zt}, {x, f3, zt}, {x, f3, -.2f});
            const float hw = std::min(w * .30f, 1.35f);
            timbers(q, 0, w, f2 + .26f, f3, zt, P{w / 2 - hw, w / 2 + hw}, f2 + .98f, f3 - .42f, 1 + (e > 0));
            casement(q, w / 2 - hw, w / 2 + hw, f2 + .98f, f3 - .42f, zt, std::max(3, int(lroundf(hw * 2 / .56f))), dice, .1f);
            if (hay && e > 0) oriel(q, w * .5f, std::min(1.05f, w * .3f), f1 + .45f, f2 - .15f, .0f, .72f, 1, dice);
            gable(q, h, .08f, w - .08f, f3, zt + .14f, std::min(3.1f, w * .52f), 7.f, true, dice);
            bare(q, V{.12f, .11f, .11f}, Satin); const float px = e < 0 ? w - .10f : .10f; q.tube({px, 4.4f, .13f}, {px, f3 - .5f, .13f}, .055f, .055f, 8); q.box(px, f3 - .55f, .16f, .30f, .36f, .26f);
        }
        // The middle: a plain wall with three tall lights behind the clock, and teeth on top.
        coat(g, pale, Roughcast); face(g, -inner, inner, top, 13.2f, -.05f); g.quad({inner, 5, -.6f}, {-inner, 5, -.6f}, {-inner, 13.2f, -.6f}, {inner, 13.2f, -.6f}); for (float x : {-inner, inner}) g.quad({x, top, -.6f}, {x, top, -.05f}, {x, 13.2f, -.05f}, {x, 13.2f, -.6f});
        for (float x = -inner + .35f; x < inner; x += (2 * inner - .7f) / 5) slab(g, x - .30f, x + .30f, 13.2f, 13.75f, -.6f, -.05f, "b");
        for (float x : {-.78f, 0.f, .78f}) casement(m, x - .24f, x + .24f, 10.6f, 12.5f, -.05f, 1, dice, 0);
        clockBay(m, hay);
        // What stands behind the front, over the passage: walls and a flat roof between the gables.
        const float back = -12.5f;
        coat(g, V{.85f, .80f, .78f}, CourtBrick);
        for (float x : {-left, right}) g.quad({x, 4.3f, back}, {x, 4.3f, 0}, {x, f3, 0}, {x, f3, back});
        for (float x : {-left, right}) g.quad({x, -.6f, back}, {x, -.6f, 0}, {x, 4.3f, 0}, {x, 4.3f, back});
        coat(g, V{.5f, .5f, .5f}, Roofing).quad({-left, f3 - .2f, -.6f}, {right, f3 - .2f, -.6f}, {right, f3 - .2f, back}, {-left, f3 - .2f, back});
        P light = at + outward * 1.6f;
        lights.push_back(simd_float4{light.x, y + 3.4f, light.y, .45f});
    }
    // Half an octagon of carved stone: a motto, the clock, and an open stage above it for the knights.
    void clockBay(Builder &m, bool hay) {
        const float r = 1.72f, z = .10f;
        auto corner = [](int k, float q) { float a = pi / 8 + k * pi / 4; return P{-cosf(a) * q, sinf(a) * q}; }; // 0 to 3 from left to right
        auto stage = [&](float y0, float y1, float q0, float q1, V c, int layer, float grow = 1) {
            coat(m, c, layer);
            for (int k = -1; k < 4; ++k) {
                P a0 = k < 0 ? P{corner(0, q0).x, 0} : corner(k, q0), a1 = k < 0 ? P{corner(0, q1).x, 0} : corner(k, q1), b0 = k == 3 ? P{corner(3, q0).x, 0} : corner(k + 1, q0), b1 = k == 3 ? P{corner(3, q1).x, 0} : corner(k + 1, q1);
                m.quad({a0.x, y0, z + a0.y}, {b0.x, y0, z + b0.y}, {b1.x, y1, z + b1.y}, {a1.x, y1, z + a1.y}, float(k) * grow, y0);
            }
        };
        auto plate = [&](float y, float q0, float q1) { stage(y, y + .001f, q0, q1, carved, Render); };
        const float R = r;
        stage(4.35f, 5.30f, .15f, R * .98f, carved, Render);          // it hangs on a point
        stage(5.30f, 5.42f, R * 1.04f, R * 1.08f, carved, Render); plate(5.30f, R * .9f, R * 1.04f);
        stage(5.42f, 5.98f, R * 1.02f, R * 1.02f, carved, Carving);   // the motto's band
        stage(5.98f, 6.10f, R * 1.08f, R * 1.12f, carved, Render); plate(5.98f, R * 1.0f, R * 1.08f); plate(6.10f, R * 1.12f, R * .98f);
        stage(6.10f, 8.55f, R * .97f, R * .97f, carved, Render);      // the clock's own stage
        stage(8.55f, 8.66f, R * 1.03f, R * 1.06f, carved, Render); plate(8.55f, R * .95f, R * 1.03f); stage(8.66f, 8.96f, R * 1.03f, R * 1.03f, carved, Carving); stage(8.96f, 9.08f, R * 1.08f, R * 1.12f, carved, Render); plate(8.96f, R * 1.0f, R * 1.08f); plate(9.08f, R * 1.12f, R * .5f);
        stage(10.05f, 10.45f, R * .99f, R * .99f, carved, Render); stage(10.45f, 10.58f, R * 1.05f, R * 1.10f, carved, Render); plate(10.45f, R * .97f, R * 1.05f); plate(10.58f, R * 1.10f, 0);
        plate(10.05f, R * .99f, R * .80f);
        // The open stage: posts at the corners, a dark room behind, arched heads.
        coat(m, carved, Render);
        for (int k = 0; k < 4; ++k) { P p = corner(k, R * .93f); m.tube({p.x, 9.08f, z + p.y}, {p.x, 10.1f, z + p.y}, .13f, .13f, 8); }
        bare(m, V{.05f, .055f, .065f}); m.quad({-1.3f, 9.08f, z + .35f}, {1.3f, 9.08f, z + .35f}, {1.3f, 10.1f, z + .35f}, {-1.3f, 10.1f, z + .35f});
        // Frames of faces, in their own plane.
        for (int k = 0; k < 3; ++k) {
            P a = corner(k, R * .97f), b = corner(k + 1, R * .97f), d = b - a;
            const float w = simd_length(d);
            Builder q = turned(m, {a.x, 0, z + a.y}, d);
            coat(q, carved, Render);
            for (float y : {6.16f, 8.43f}) slab(q, .06f, w - .06f, y, y + .06f, 0, .05f, "n");
            for (float x : {.06f, w - .12f}) slab(q, x, x + .06f, 6.16f, 8.49f, 0, .05f, "n");
            // Ogee heads of the opening above.
            for (int s = 0; s < 8; ++s) { float t0 = s / 8.f, t1 = (s + 1) / 8.f; auto head = [&](float t) { float u = fabsf(t - .5f) * 2; return 9.98f - .30f * powf(u, 3.f) - .05f * u; }; q.quad({w * t0, head(t0), -.02f}, {w * t1, head(t1), -.02f}, {w * t1, 10.1f, -.02f}, {w * t0, 10.1f, -.02f}); }
            for (float x : {.02f, w / 2, w - .02f}) { ball(q, {x, 10.32f, .06f}, .085f, 7, 5); }
            if (k == 1) {
                static const char *numerals[] = {"XII", "I", "II", "III", "IIII", "V", "VI", "VII", "VIII", "IX", "X", "XI"};
                const float cx = w / 2, cy = 7.33f, D = std::min(w * .43f, .98f);
                auto disc = [&](float r0, float r1, float zz, V c, int finish) { bare(q, c, finish); for (int i = 0; i < 40; ++i) { float u = i * pi / 20, v = (i + 1) * pi / 20; q.quad({cx + cosf(u) * r0, cy + sinf(u) * r0, zz}, {cx + cosf(u) * r1, cy + sinf(u) * r1, zz}, {cx + cosf(v) * r1, cy + sinf(v) * r1, zz}, {cx + cosf(v) * r0, cy + sinf(v) * r0, zz}); } };
                coat(q, carved, Render); for (int i = 0; i < 40; ++i) { float u = i * pi / 20, v = (i + 1) * pi / 20; for (auto t : {std::array<float, 4>{D * 1.16f, .0f, D * 1.12f, .09f}, {D * 1.12f, .09f, D * 1.04f, .09f}, {D * 1.04f, .09f, D * .99f, .03f}}) q.quad({cx + cosf(u) * t[0], cy + sinf(u) * t[0], t[1]}, {cx + cosf(v) * t[0], cy + sinf(v) * t[0], t[1]}, {cx + cosf(v) * t[2], cy + sinf(v) * t[2], t[3]}, {cx + cosf(u) * t[2], cy + sinf(u) * t[2], t[3]}); }
                const V ringColour = hay ? V{.83f, .89f, .95f} : V{.10f, .10f, .115f}, ink = hay ? V{.08f, .09f, .12f} : gold, heart = hay ? V{.80f, .88f, .96f} : V{.76f, .66f, .46f};
                disc(D * .64f, D, .032f, ringColour, Satin); disc(0, D * .64f, .030f, heart, Satin);
                disc(D * .625f, D * .65f, .036f, ink, Satin); disc(D * .955f, D * .975f, .036f, ink, Satin);
                for (int i = 0; i < 12; ++i) {
                    float t = i * pi / 6; V u{sinf(t), cosf(t), 0}, s{cosf(t), -sinf(t), 0}, p{cx + u.x * D * .72f, cy + u.y * D * .72f, .040f};
                    font.write(near, numerals[i], q.world(p), q.turn(s), q.turn(u), D * .17f, ink, 0, .5f, D * .34f);
                    bare(q, ink, Satin); float e = t + pi / 12; ball(q, {cx + sinf(e) * D * .80f, cy + cosf(e) * D * .80f, .036f}, D * .018f, 5, 3);
                }
                bare(q, ink, Satin);
                if (hay) for (int i = 0; i < 24; ++i) { float t = i * pi / 12; P last{cx + sinf(t) * D * .10f, cy + cosf(t) * D * .10f}; for (int s = 1; s <= 4; ++s) { float o = D * (.10f + .50f * s / 4), v = t + (s % 2 ? .035f : -.02f); P next{cx + sinf(v) * o, cy + cosf(v) * o}; beam(q, last, next, D * (.028f - .005f * s), .034f, .036f); last = next; } }
                Font::hands(near, q.world({cx, cy, .046f}), q.turn({0, 0, 1}), D, hay ? V{.36f, .33f, .27f} : V{.17f, .14f, .11f});
                bare(q, gold, Metal); ball(q, {cx, cy, .05f}, D * .06f, 8, 5);
                // The words below, and carving in the corners.
                font.write(near, "NO MINUTE GONE COMES EVER BACK AGAIN", turnedWorld(m, R * 1.02f, 5.73f, z), q.ex, {0, 1, 0}, .085f, V{.40f, .32f, .20f}, 0, .5f, w - .1f);
                font.write(near, "TAKE HEED AND SEE YE NOTHING DO IN VAIN", turnedWorld(m, R * 1.02f, 5.57f, z), q.ex, {0, 1, 0}, .085f, V{.40f, .32f, .20f}, 0, .5f, w - .1f);
                coat(q, carved, Carving);
                for (float sx : {-1.f, 1.f}) for (float sy : {-1.f, 1.f}) { float x = cx + sx * (w / 2 - .14f), yy = cy + sy * 1.05f; q.triangle({x, yy, .012f}, {x - sx * .44f, yy, .012f}, {x, yy - sy * .44f, .012f}, P{0, 0}, P{.44f, 0}, P{0, .44f}); }
            } else { coat(q, carved, Carving); face(q, .16f, w - .16f, 6.28f, 8.36f, .014f); }
        }
        // Knights on their horses, or St George, as dark shapes in the opening.
        bare(m, V{.62f, .62f, .60f}, Metal);
        for (float s : hay ? std::vector<float>{0} : std::vector<float>{-.45f, .45f}) { V c{s, 9.35f, z + 1.0f}; m.tube(c + V{-.22f, 0, 0}, c + V{.20f, .02f, 0}, .10f, .11f, 8, true); m.tube(c + V{.18f, .02f, 0}, c + V{.32f, .22f, 0}, .07f, .05f, 7, true); m.tube(c + V{.30f, .22f, 0}, c + V{.42f, .15f, 0}, .05f, .03f, 6, true); for (float o : {-.18f, .15f}) for (float t : {-.05f, .05f}) m.tube(c + V{o, -.05f, t}, c + V{o + .03f, -.27f, t}, .028f, .018f, 5); m.tube(c + V{0, .10f, 0}, c + V{0, .36f, 0}, .075f, .06f, 7, true); ball(m, c + V{0, .43f, 0}, .055f, 7, 5); m.tube(c + V{-.2f, .30f, .08f}, c + V{.55f, .20f, .08f}, .012f, .008f, 5); }
    }
    static V turnedWorld(const Builder &m, float r, float y, float z) { return m.world({0, y, z + r * cosf(pi / 8) + .012f}); }

    // Concrete slabs from wall to wall, with a drain down one side and fine cracks.
    void laneFloor() {
        const int turn = int(lroundf(atan2f(way.y, way.x) / pi * 256)) + 256;
        Builder m(far);
        m.frame({0, 0, 0});
        m.paint(white); m.kind = Earth; m.param = float(10 + 16 * (turn % 256));
        constexpr int across = 5;
        const int n = 86;
        for (int k = 0; k < n; ++k) for (int j = 0; j < across; ++j) {
            float a = 85.8f * k / n, b = 85.8f * (k + 1) / n;
            auto at = [&](float s, int i) { float l = wall(s, false) - .5f, r = wall(s, true) + .5f; P p = place(s, l + (r - l) * i / across); return V{p.x, level(p), p.y}; };
            m.quad(at(a, j), at(a, j + 1), at(b, j + 1), at(b, j));
        }
    }
};
} // namespace street
