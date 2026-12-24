#pragma once
#include "street_pack.hpp"

namespace street {
// Somebody on foot, as whoever might bump into them needs to know.
struct Bystander { P at, v; float y; int id; };
constexpr float bodyRadius = .22f; // half the room that a person takes

// How people keep out of each other's way. Everybody works out some seconds ahead whom and what they are going to walk
// into. Each of these rules out half of the velocities they could choose, and they take the one left that is nearest to
// where they want to go: a small change of direction early on instead of a stop at the last moment.
// After van den Berg, Guy, Lin and Manocha, "Reciprocal n-body collision avoidance" (2011).
class Course {
    struct Rule { P n; float least; bool firm; }; // the velocity along n has to be at least this much
    static constexpr int room = 26;
    Rule rules[room];
    int count = 0;

  public:
    // Somebody whose middle is `gap` away. apart: metres to keep between the two. horizon: how many seconds to look
    // ahead. share: how much of the change is mine, when they do the rest.
    void person(P gap, P mine, P theirs, float apart, float horizon, float share) {
        if (count == room) return;
        const P u = mine - theirs;
        const float far = simd_length_squared(gap), near = apart * apart;
        P n, change;
        auto part = [&](float time) { // be clear of them after this time
            const P w = u - gap / time;
            const float l = std::max(1e-5f, simd_length(w));
            n = w / l;
            change = n * (apart / time - l);
        };
        if (far <= near) part(.35f);
        else {
            const P w = u - gap / horizon;
            const float along = simd_dot(w, gap);
            if (along < 0 && along * along > near * simd_length_squared(w)) part(horizon);
            else { // pass them on the side that takes less
                const float leg = sqrtf(far - near);
                const P d = gap.x * w.y - gap.y * w.x > 0 ? P{gap.x * leg - gap.y * apart, gap.x * apart + gap.y * leg} / far
                                                          : P{gap.x * leg + gap.y * apart, gap.y * leg - gap.x * apart} / -far;
                change = d * simd_dot(u, d) - u;
                n = P{-d.y, d.x};
            }
        }
        rules[count++] = {n, simd_dot(n, mine + change * share), false};
    }
    // Somebody in front who goes the same way: no faster than this towards f.
    void behind(P f, float most) {
        if (count < room) rules[count++] = {-f, -most, false};
    }
    // Something solid. away: the direction from it to here. free: metres left before touching it. closer: how fast it
    // comes this way by itself.
    void wall(P away, float free, float closer = 0) {
        if (count < room) rules[count++] = {away, std::min(.9f, -free / .45f + closer), true};
    }
    P best(P want, float most) const {
        P v = limit(want, most);
        for (int i = 0; i < count; ++i) {
            const Rule &r = rules[i];
            if (simd_dot(r.n, v) >= r.least - 1e-4f) continue;
            if (r.least > most) return compromise(want, most);
            // Along the edge of this half, as near to the wish as the rules before it allow.
            const P at = r.n * r.least, d{-r.n.y, r.n.x};
            float hi = sqrtf(std::max(0.f, most * most - r.least * r.least)), lo = -hi;
            for (int k = 0; k < i; ++k) {
                const float slope = simd_dot(rules[k].n, d), need = rules[k].least - simd_dot(rules[k].n, at);
                if (fabsf(slope) < 1e-5f) { if (need > 1e-4f) return compromise(want, most); }
                else if (slope > 0) lo = std::max(lo, need / slope);
                else hi = std::min(hi, need / slope);
            }
            if (lo > hi) return compromise(want, most);
            v = at + d * std::clamp(simd_dot(want - at, d), lo, hi);
        }
        return v;
    }
    static P limit(P v, float most) {
        const float l = simd_length(v);
        return l > most ? v * (most / l) : v;
    }

  private:
    // In a crush no velocity keeps every rule. Give each of them some way, but never the walls.
    P compromise(P want, float most) const {
        P v = limit(want, most);
        for (int k = 0; k < 16; ++k) {
            const Rule *worst = nullptr;
            float miss = .02f;
            for (int i = 0; i < count; ++i) if (float m = rules[i].least - simd_dot(rules[i].n, v); m > miss) { miss = m; worst = &rules[i]; }
            if (!worst) break;
            v += worst->n * (miss * (worst->firm ? 1.f : .55f));
        }
        v = limit(v, most);
        for (int i = 0; i < count; ++i) if (rules[i].firm) v += rules[i].n * std::max(0.f, rules[i].least - simd_dot(rules[i].n, v));
        return v;
    }
};
} // namespace street
