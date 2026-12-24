#pragma once
#include "street_avoid.hpp"
#include "street_physics.hpp"

namespace street {
// The player on foot: a capsule that steps over kerbs, slides along walls, bumps into people and gives way to vehicles.
struct Walker {
    V p{0, 0, 0}, v{0, 0, 0};
    float facing = 0;     // which way the body points
    float gait = 0;       // metres covered, which sets the stride
    float pace = 0;       // speed over the ground
    float down = 0;       // seconds left on the ground after being hit
    float blow = 0;       // strength of a hit in this step, for sound
    float landed = 0;     // vertical speed at the latest landing
    bool grounded = true;
    static constexpr float radius = .27f, height = 1.76f, eye = 1.64f;

    struct Want { P go{0, 0}; bool run = false, jump = false; };
    static constexpr float walking = 1.7f, sprint = 5.4f;
    struct Bump { int id; P n; float into; }; // into whom, in which direction, and how fast
    std::vector<Bump> bumps;                  // of this step

    void step(const Floor &floor, const Obstacles &things, const std::vector<Vehicle *> &bodies, const std::vector<Bystander> &people, Want w, float dt) {
        blow = landed = 0;
        bumps.clear();
        down = std::max(0.f, down - dt);
        float size = simd_length(w.go);
        P want = size > 1e-3f && down <= 0 ? w.go / std::max(1.f, size) * (w.run ? sprint : walking) : P{0, 0};
        P flat{v.x, v.z};
        flat += (want - flat) * (1 - expf(-dt * (down > 0 ? 3.f : grounded ? 10.f : 1.2f)));
        v.x = flat.x;
        v.z = flat.y;
        if (w.jump && grounded && down <= 0) { v.y = 3.9f; grounded = false; }
        int n = std::max(1, int(ceilf(simd_length(flat) * dt / .09f)));
        float h = dt / n;
        for (int i = 0; i < n; ++i) move(floor, things, bodies, people, h);
        pace = hypotf(v.x, v.z);
        if (grounded) gait += pace * dt;
        if (size > .05f && down <= 0) facing += remainderf(yawTo(w.go) - facing, 2 * pi) * (1 - expf(-dt * 9));
    }
    static float yawTo(P d) { return atan2f(d.x, -d.y); }

  private:
    void move(const Floor &floor, const Obstacles &things, const std::vector<Vehicle *> &bodies, const std::vector<Bystander> &people, float h) {
        P from{p.x, p.z}, to = from + P{v.x, v.z} * h;
        for (int pass = 0; pass < 3; ++pass) {
            for (auto &q : people) meet(q, to);
            things.near(to, radius + .1f,
                [&](const Obstacles::Wall &w, int) {
                    if (p.y + .45f > w.high || p.y + height < w.low) return;
                    P e = w.b - w.a, r = to - w.a;
                    float u = std::clamp(simd_dot(r, e) / std::max(simd_length_squared(e), 1e-6f), 0.f, 1.f);
                    push(to, w.a + e * u, radius);
                },
                [&](const Obstacles::Post &q, int) {
                    if (q.kind < 0 || p.y + .45f > q.high || p.y + height < q.low) return;
                    push(to, q.at, radius + q.radius);
                });
            for (auto *b : bodies) against(*b, to);
        }
        // Step onto whatever is underfoot, or fall.
        auto g = floor.under(to.x, to.y, p.y, grounded ? .46f : .12f);
        bool drop = !g.found || (grounded && p.y - g.y > 2.6f);
        if (drop) { // a quay edge or the end of the map: stay on this side of it
            auto back = floor.under(from.x, from.y, p.y, .46f);
            if (grounded || !back.found) { v.x = v.z = 0; to = from; g = back; if (!g.found) { v.y = 0; return; } }
            else { to = from; g = back; }
        }
        if (g.normal.y < .55f && g.y > p.y + .02f) { v.x *= .2f; v.z *= .2f; to = from; g = floor.under(to.x, to.y, p.y, .46f); }
        p.x = to.x;
        p.z = to.y;
        if (grounded && p.y - g.y < .50f) {
            // Ease over kerbs and steps so the view does not jolt.
            float d = g.y - p.y;
            p.y += fabsf(d) < .012f ? d : d * std::min(1.f, h * (d > 0 ? 16.f : 13.f) + .02f);
            v.y = 0;
        } else {
            grounded = false;
            v.y -= 9.81f * h;
            p.y += v.y * h;
            if (p.y <= g.y) { landed = -v.y; p.y = g.y; v.y = 0; grounded = true; if (landed > 8.5f) down = 1.6f; }
        }
    }
    static void push(P &to, P from, float reach) {
        P d = to - from;
        float l = simd_length(d);
        if (l >= reach) return;
        to = l > 1e-4f ? from + d / l * reach : from + P{reach, 0};
    }
    // Nobody walks through anybody. Two people of the same weight share the speed at which they met.
    void meet(const Bystander &q, P &to) {
        P d = to - q.at;
        const float l = simd_length(d);
        if (l >= 2 * bodyRadius || fabsf(q.y - p.y) > 1.3f) return;
        d = l > 1e-4f ? d / l : heading(facing + pi);
        to = q.at + d * (2 * bodyRadius);
        const float into = simd_dot(q.v - P{v.x, v.z}, d);
        if (into <= .02f) return;
        v.x += d.x * into * .55f; v.z += d.y * into * .55f;
        for (auto &b : bumps) if (b.id == q.id) { if (into > b.into) b = {q.id, -d, into}; return; }
        bumps.push_back({q.id, -d, into});
    }
    void against(const Vehicle &b, P &to) {
        const Machine &m = *b.machine;
        float reach = hypotf(m.length, m.width) / 2 + radius;
        P d = to - P{b.p.x, b.p.z};
        if (simd_length_squared(d) > reach * reach || p.y > b.p.y - m.cg + m.height - .15f || p.y + height < b.p.y - m.cg) return;
        P f = simd_normalize(P{b.forward().x, b.forward().z} + P{1e-6f, 0}), r{-f.y, f.x};
        float u = simd_dot(d, r), w = simd_dot(d, f), hx = m.width / 2 - .04f + radius, hz = m.length / 2 - .04f + radius;
        if (fabsf(u) >= hx || fabsf(w) >= hz) return;
        P n;
        float deep;
        if (hx - fabsf(u) < hz - fabsf(w)) { n = r * (u > 0 ? 1.f : -1.f); deep = hx - fabsf(u); }
        else { n = f * (w > 0 ? 1.f : -1.f); deep = hz - fabsf(w); }
        to += n * deep;
        V at{to.x, p.y + .6f, to.y}, u3 = b.velocity(at);
        float into = simd_dot(P{u3.x, u3.z} - P{v.x, v.z}, n);
        if (into > 2.4f && down <= 0) {
            blow = into;
            down = 1.5f + std::min(2.f, into * .15f);
            v = V{n.x * into * .75f + u3.x * .25f, std::min(3.4f, 1.f + into * .22f), n.y * into * .75f + u3.z * .25f};
            grounded = false;
        } else if (into > 0) { v.x += n.x * into; v.z += n.y * into; }
        else { float s = v.x * n.x + v.z * n.y; if (s < 0) { v.x -= n.x * s; v.z -= n.y * s; } }
    }
};
} // namespace street
