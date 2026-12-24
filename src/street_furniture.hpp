#pragma once
#include "street_signals.hpp"
#include "street_ways.hpp"

namespace street {
// Bridges, road markings, signal posts, street lights and name plates, all placed from the lane network.
struct Furniture {
    const Ground &ground;
    const Network &net;
    const Signals &signals;
    const Font &font;
    Floor &floor;
    Obstacles &things;
    const Ways &ways;
    std::vector<simd_float4> lights;

    // True where the ground, or a deck other than the one given, lies within half a metre of a point.
    bool landing(V w, const Network::Deck *but, const std::vector<simd_float4> &boxes) const {
        if (fabsf(ground.surface(w.x, w.z) - w.y) < .5f) return true;
        for (size_t n = 0; n < boxes.size(); ++n) {
            auto &d = net.decks[n];
            auto &box = boxes[n];
            if (&d == but || d.kind != Network::RoadDeck || w.x < box.x || w.z < box.y || w.x > box.z || w.z > box.w) continue;
            for (size_t k = 0; k + 1 < d.line.size(); ++k) {
                V a = d.line[k], b = d.line[k + 1];
                float reach = std::max(d.left[k], d.right[k]) + 6;
                if (fabsf(a.x - w.x) > reach || fabsf(a.z - w.z) > reach) continue;
                P e{b.x - a.x, b.z - a.z}, q{w.x - a.x, w.z - a.z};
                float u = simd_dot(q, e) / std::max(1e-4f, simd_length_squared(e)), s = simd_dot(q - e * u, leftOf(e)) > 0 ? 1.f : -1.f;
                if (u < 0 || u > 1 || simd_length(q - e * u) > (s > 0 ? d.left[k] : d.right[k])) continue;
                if (fabsf(a.y + (b.y - a.y) * u - w.y) < .6f) return true;
            }
        }
        return false;
    }
    // True where a lane runs through a parapet from a to b. The street wins.
    bool driven(V a, V b) const {
        for (float u : {.15f, .5f, .85f}) {
            V p = a + (b - a) * u;
            if (ways.beside(P{p.x, p.z}, p.y - .8f, p.y + .8f, 1.05f) < 1.05f) return true;
        }
        return false;
    }
    // Decks go down first, so that the floor knows about them. Low stretches stand on walls, high ones on columns.
    void decks(Mesh &out) const {
        const V stone{.74f, .73f, .70f};
        std::vector<simd_float4> boxes;
        for (auto &d : net.decks) {
            simd_float4 box{1e9f, 1e9f, -1e9f, -1e9f};
            for (size_t k = 0; k < d.line.size(); ++k) {
                float r = std::max(d.left[k], d.right[k]);
                box = {std::min(box.x, d.line[k].x - r), std::min(box.y, d.line[k].z - r), std::max(box.z, d.line[k].x + r), std::max(box.w, d.line[k].z + r)};
            }
            boxes.push_back(box);
        }
        for (auto &d : net.decks) {
            if (d.line.size() < 2) continue;
            Builder m(out);
            m.frame({0, 0, 0});
            if (d.kind == Network::Barrier) {
                V a = d.line[0], b = d.line[1];
                float L = simd_distance(P{a.x, a.z}, P{b.x, b.z}), low = std::min(a.y, b.y) - 1, high = std::max(a.y, b.y) + .87f;
                P way = P{b.x - a.x, b.z - a.z} / std::max(L, .01f), off = leftOf(way) * .8f;
                V mid = (a + b) / 2, aside{off.x, 0, off.y};
                if (landing(mid + aside, nullptr, boxes) && landing(mid - aside, nullptr, boxes)) continue; // no gap behind it
                if (ways.beside(P{mid.x, mid.z}, mid.y - 1.2f, mid.y + 1.2f, 2.3f) < 2.3f) continue;
                m.paint({.80f, .79f, .76f}, Matte, Precast).along({mid.x, 0, mid.z}, way);
                m.box(0, low, 0, L + .3f, high - low, .28f, "b");
                things.walls.push_back({{a.x, a.z}, {b.x, b.z}, low, high});
                continue;
            }
            const bool road = d.kind == Network::RoadDeck, foot = d.kind >= Network::FootDeck, stairs = d.kind == Network::Stairs;
            const float thick = road ? .95f : foot ? .45f : 1.1f, lift = foot ? .10f : .02f, rail = foot ? 1.15f : .85f, solidBelow = foot ? 2.4f : 3.4f;
            size_t n = d.line.size();
            std::vector<P> right(n);
            for (size_t i = 0; i < n; ++i) {
                V a = d.line[i ? i - 1 : 0], b = d.line[std::min(n - 1, i + 1)];
                right[i] = -leftOf(simd_normalize(P{b.x - a.x, b.z - a.z} + P{1e-5f, 0}));
            }
            // Both edges. On the inside of a tight bend an edge waits for the deck to come round, so that the surface
            // does not fold over itself.
            std::vector<V> rim[2];
            for (int side : {0, 1})
                for (size_t k = 0; k < n; ++k) {
                    V p = d.line[k];
                    float s = side ? d.right[k] : -d.left[k];
                    V e{p.x + right[k].x * s, p.y + (side ? d.rightUp[k] : d.leftUp[k]), p.z + right[k].y * s};
                    if (k && !stairs) {
                        V b = rim[side].back(), q = d.line[k - 1];
                        if (simd_dot(P{e.x - b.x, e.z - b.z}, P{p.x - q.x, p.z - q.z}) <= 0) e = b;
                    }
                    rim[side].push_back(e);
                }
            auto at = [&](size_t k, float s, float up) {
                V p = d.line[k], e = rim[s > 0][k];
                return p + (e - p) * (fabsf(s) / (s > 0 ? d.right[k] : d.left[k])) + V{0, up, 0};
            };
            auto foundation = [&](V p) { return V{p.x, std::min(p.y - .1f, ground.base(p.x, p.z) - .3f), p.z}; };
            auto over = [&](size_t k) { V p = d.line[k]; return p.y + lift - ground.paving(p.x, p.z); };
            // Where road meets road, a short ramp of asphalt evens out what is left between their levels. It needs
            // another surface close below its foot.
            auto seam = [&](V p, V q, P away) {
                if (simd_distance(p, q) < .05f) return;
                P square = leftOf(simd_normalize(P{q.x - p.x, q.z - p.z}));
                if (simd_dot(square, away) < 0) square = -square;
                V o{square.x * 1.5f, -.30f, square.y * 1.5f};
                for (V w : {p + o, (p + q) / 2 + o, q + o})
                    if (!landing(w, &d, boxes)) return;
                V up = simd_normalize(simd_cross(q - p, o));
                if (up.y < 0) { up = -up; std::swap(p, q); }
                for (V v : {p, q, q + o, p, q + o, p + o})
                    out.push_back({v.x, v.y, v.z, float(Earth), up.x, up.y, up.z, 1, v.x, v.z});
            };
            // Where its two sides are open, and where a parapet would stand in a lane. A stub of parapet that is left
            // between two such places goes as well.
            enum { Closed, Open, Driven };
            std::vector<uint8_t> edge[2];
            for (int side : {0, 1}) {
                auto &e = edge[side];
                e.assign(n, Closed);
                float whole = 0;
                for (size_t i = 0; i + 1 < n; ++i) {
                    const V a = rim[side][i] + V{0, lift, 0}, b = rim[side][i + 1] + V{0, lift, 0};
                    const V away{right[i].x * (side ? .4f : -.4f), 0, right[i].y * (side ? .4f : -.4f)};
                    whole += simd_distance(a, b);
                    if (d.open[i] & (side ? 2 : 1)) e[i] = Open;
                    else if (foot) continue;
                    else if (road && landing(a + (b - a) * .2f + away, &d, boxes) && landing(a + (b - a) * .8f + away, &d, boxes)) e[i] = Open; // the road carries on
                    else if (driven(a, b)) e[i] = Driven;
                }
                for (size_t i = 0; i + 1 < n && !foot && whole > 12; ++i) {
                    if (e[i] != Closed) continue;
                    size_t k = i;
                    float run = 0;
                    for (; k + 1 < n && e[k] == Closed; ++k) run += simd_distance(rim[side][k], rim[side][k + 1]);
                    if (run < 5) for (size_t j = i; j < k; ++j) e[j] = Driven;
                    i = k;
                }
            }
            std::vector<uint8_t> solid(n, 0);
            for (size_t i = 0; i + 1 < n; ++i) solid[i] = std::max(over(i), over(i + 1)) < solidBelow;
            float since = 0;
            for (size_t i = 0; i + 1 < n; ++i) {
                const float clearance = std::max(over(i), over(i + 1)), r0 = d.right[i], l0 = d.left[i], r1 = d.right[i + 1], l1 = d.left[i + 1];
                V a = at(i, r0, lift), b = at(i, -l0, lift), c = at(i + 1, -l1, lift), e = at(i + 1, r1, lift);
                // The surface is earth, so that tyres and markings treat it like any other street.
                auto surface = [&] { m.kind = Earth; m.param = road ? 1 : foot ? 7 : 8; m.colour = {1, 1, 1}; m.aux = 0; };
                if (stairs) {
                    int steps = std::max(1, int(roundf(fabsf(e.y - a.y) / .17f)));
                    for (int k = 0; k < steps; ++k) {
                        float u0 = float(k) / steps, u1 = float(k + 1) / steps, y0 = a.y + (e.y - a.y) * u0, y1 = a.y + (e.y - a.y) * u1, y = std::max(y0, y1);
                        auto on = [&](V p, V q, float u, float h) { V r = p + (q - p) * u; r.y = h; return r; };
                        surface();
                        m.quad(on(a, e, u0, y), on(a, e, u1, y), on(b, c, u1, y), on(b, c, u0, y));
                        m.paint(stone * .92f, Matte, Precast);
                        float u = y1 > y0 ? u0 : u1, low = std::min(y0, y1);
                        if (y1 > y0) m.quad(on(b, c, u, low), on(a, e, u, low), on(a, e, u, y), on(b, c, u, y));
                        else m.quad(on(a, e, u, low), on(b, c, u, low), on(b, c, u, y), on(a, e, u, y));
                    }
                } else {
                    surface();
                    if (fabsf(d.leftUp[i]) + fabsf(d.rightUp[i]) + fabsf(d.leftUp[i + 1]) + fabsf(d.rightUp[i + 1]) > .01f) {
                        V p = at(i, 0, lift), q = at(i + 1, 0, lift);
                        m.quad(a, e, q, p);
                        m.quad(p, q, c, b);
                    } else m.quad(a, e, c, b);
                }
                m.paint(stone, Matte, Precast);
                if (solid[i]) {
                    m.quad(foundation(a), foundation(e), e, a);
                    m.quad(foundation(c), foundation(b), b, c);
                } else {
                    m.quad(at(i, r0, -thick), at(i, -l0, -thick), at(i + 1, -l1, -thick), at(i + 1, r1, -thick));
                    m.quad(at(i, r0, -thick), at(i + 1, r1, -thick), e, a);
                    m.quad(at(i + 1, -l1, -thick), at(i, -l0, -thick), b, c);
                }
                // Faces across the deck: its two ends, and where walls give way to columns.
                auto face = [&](size_t k, bool forward, bool wall) {
                    V p = at(k, d.right[k], lift), q = at(k, -d.left[k], lift);
                    V u = wall ? foundation(p) : at(k, d.right[k], -thick), v = wall ? foundation(q) : at(k, -d.left[k], -thick);
                    if (forward) m.quad(u, v, q, p); else m.quad(v, u, p, q);
                    if (road) seam(p, q, forward ? leftOf(right[k]) : -leftOf(right[k]));
                    if (wall && over(k) > .7f) things.walls.push_back({{p.x, p.z}, {q.x, q.z}, u.y - .5f, p.y - .4f});
                };
                if (i == 0) face(0, false, solid[0]);
                else if (solid[i] && !solid[i - 1]) face(i, false, true);
                if (i + 2 == n) face(i + 1, true, solid[i]);
                else if (solid[i] && !solid[i + 1]) face(i + 1, true, true);
                for (float s : {1.f, -1.f}) {
                    if (simd_distance(rim[s > 0][i], rim[s > 0][i + 1]) < .05f) continue; // the inside of a bend
                    float w0 = s > 0 ? r0 : l0, w1 = s > 0 ? r1 : l1;
                    V o0 = at(i, s * w0, lift), o1 = at(i + 1, s * w1, lift), i0 = at(i, s * (w0 - .28f), lift), i1 = at(i + 1, s * (w1 - .28f), lift), up{0, rail, 0};
                    const auto kind = edge[s > 0][i];
                    const bool open = kind != Closed || (foot && clearance < .55f);
                    float low = solid[i] ? foundation(o0).y - .5f : o0.y - .3f;
                    if (!open || (solid[i] && clearance > .5f)) things.walls.push_back({{o0.x, o0.z}, {o1.x, o1.z}, low, open ? std::min(o0.y, o1.y) - .4f : std::max(o0.y, o1.y) + rail});
                    if (kind == Open && road) seam(o0, o1, right[i] * s);
                    if (open) continue;
                    if (!foot) {
                        m.paint({.80f, .79f, .76f}, Matte, Precast);
                        if (s > 0) { m.quad(o0, o1, o1 + up, o0 + up); m.quad(i1, i0, i0 + up, i1 + up); m.quad(o0 + up, o1 + up, i1 + up, i0 + up); }
                        else { m.quad(o1, o0, o0 + up, o1 + up); m.quad(i0, i1, i1 + up, i0 + up); m.quad(o1 + up, o0 + up, i0 + up, i1 + up); }
                    } else {
                        m.paint({.55f, .57f, .58f}, Metal);
                        m.tube(o0 + up, o1 + up, .03f, .03f, 5);
                        m.tube(o0 + up * .5f, o1 + up * .5f, .015f, .015f, 4);
                        m.tube(o0, o0 + up, .02f, .02f, 4);
                    }
                }
                since += simd_distance(P{a.x, a.z}, P{e.x, e.z});
                P mid{(d.line[i].x + d.line[i + 1].x) / 2, (d.line[i].z + d.line[i + 1].z) / 2};
                if (clearance > 3.6f && since > 22 && !ground.onRoad(mid.x, mid.y)) {
                    since = 0;
                    float g = ground.paving(mid.x, mid.y) - .3f, y = d.line[i].y - thick, w = std::min(r0, l0);
                    m.paint({.70f, .69f, .66f}, Matte, Precast);
                    int columns = foot ? 1 : w > 6 ? 3 : 2;
                    for (int k = 0; k < columns; ++k) {
                        float s = columns == 1 ? 0 : (float(k) / (columns - 1) * 2 - 1) * w * .62f;
                        V p = at(i, s, 0);
                        if (ground.onRoad(p.x, p.z)) continue;
                        float r = foot ? .25f : .48f;
                        m.tube({p.x, g, p.z}, {p.x, y, p.z}, r, r, 12);
                        things.posts.push_back({{p.x, p.z}, r, g, y, 0});
                    }
                    if (columns > 1) {
                        m.along({mid.x, 0, mid.y}, P{right[i].y, -right[i].x});
                        m.box(0, y - .7f, 0, 1.1f, .72f, w * 1.6f);
                        m.frame({0, 0, 0});
                    }
                }
            }
        }
    }

    struct Stand { P at; float yaw; };
    struct Bay { P at, way; float length, width; };
    // Bays at the kerb, where the City of Perth has measured them: a bar across both ends, and the corners.
    template <class Skip> void kerbside(Mesh &out, const std::vector<Bay> &bays, Skip skip) const {
        for (auto &b : bays) {
            if (skip(b.at.x, b.at.y)) continue;
            const P l = leftOf(b.way);
            auto bar = [&](P at, P a, P c) {
                const float y = ground.surface(at.x, at.y);
                patch(out, at - a + c, at + a + c, at + a - c, at - a - c, y, y, {.93f, .93f, .90f}, .36f);
            };
            for (float end : {-1.f, 1.f}) {
                const P edge = b.at + b.way * (end * b.length / 2);
                bar(edge, l * (b.width / 2), b.way * .045f);
                for (float side : {-1.f, 1.f}) bar(edge + l * (side * b.width / 2) - b.way * (end * .28f), b.way * .28f, l * .045f);
            }
        }
    }
    // The lines between the bays of a car park, worked out from the cars that stand in it.
    template <class Skip> void lots(Mesh &out, const std::vector<Stand> &cars, Skip skip) const {
        struct Line { P at, way; };
        std::vector<Line> drawn;
        auto line = [&](P at, P way) {
            for (auto &q : drawn) if (simd_distance_squared(q.at, at) < 1.3f * 1.3f && fabsf(simd_dot(q.way, way)) > .9f) return;
            drawn.push_back({at, way});
            const P n = leftOf(way) * .045f;
            for (float s = -2.7f; s < 2.6f; s += 1.35f) {
                const P a = at + way * s, b = a + way * 1.35f;
                auto tar = [&](P p) { const int c = ground.coverAt(p.x, p.y); return (c & 31) == Ground::Lot || (c & Ground::OnRoad); };
                if (skip(a.x, a.y) || skip(b.x, b.y) || !tar(a) || !tar(b)) continue;
                patch(out, a + n, b + n, b - n, a - n, ground.surface(a.x, a.y), ground.surface(b.x, b.y), {.93f, .93f, .90f}, .36f);
            }
        };
        // Only cars that stand side by side tell where the bays are.
        std::vector<bool> row(cars.size());
        for (size_t i = 0; i < cars.size(); ++i)
            for (auto &o : cars) {
                const P d = o.at - cars[i].at, f = heading(cars[i].yaw);
                const float across = fabsf(simd_dot(d, leftOf(f)));
                if (across > 1.7f && across < 6.2f && fabsf(simd_dot(d, f)) < 1.6f && fabsf(simd_dot(heading(o.yaw), f)) > .97f) { row[i] = true; break; }
            }
        for (auto &c : cars) {
            const P f = heading(c.yaw), l = leftOf(f);
            for (float side : {1.f, -1.f}) {
                const Stand *next = nullptr;
                float gap = 12;
                for (auto &o : cars) {
                    if (!row[size_t(&c - cars.data())] && !row[size_t(&o - cars.data())]) continue;
                    const P d = o.at - c.at;
                    const float across = simd_dot(d, l) * side;
                    if (across < 1.7f || across > gap || fabsf(simd_dot(d, f)) > 1.6f || fabsf(simd_dot(heading(o.yaw), f)) < .97f) continue;
                    next = &o;
                    gap = across;
                }
                if (!next) { if (row[size_t(&c - cars.data())]) line(c.at + l * (side * 1.32f), f); continue; }
                // The room between two cars holds as many empty bays as fit.
                P way = heading(next->yaw);
                if (simd_dot(way, f) < 0) way = -way;
                const int lines = std::max(1, int(gap / 2.45f));
                for (int k = 0; k < lines; ++k) {
                    const float u = (float(k) + .5f) / float(lines);
                    line(c.at + (next->at - c.at) * u, simd_normalize(f + (way - f) * u));
                }
            }
        }
    }
    template <class Skip> void markings(Mesh &out, Skip skip) const {
        V white{.93f, .93f, .90f};
        // Lines run on past a side street, but stop at signals and where the street itself gives way.
        auto runs = [&](const Network::Link &l, int joint) {
            const auto &j = net.joints[size_t(joint)];
            if (j.signal) return false;
            int top = 0, alike = 0;
            for (auto *list : {&j.in, &j.exits}) for (int k : *list) top = std::max(top, net.links[size_t(k)].rank);
            if (l.rank < top) return false;
            std::vector<int> seen;
            for (auto *list : {&j.in, &j.exits}) for (int k : *list)
                if (net.links[size_t(k)].rank == top && std::find(seen.begin(), seen.end(), net.links[size_t(k)].edge) == seen.end()) { seen.push_back(net.links[size_t(k)].edge); ++alike; }
            return alike < 3;
        };
        // Nor does any line run through the place where people cross at signals.
        std::vector<std::vector<float>> cuts(net.links.size());
        for (auto &c : net.crossings) {
            if (c.signal < 0) continue;
            const auto &l = net.links[size_t(c.link)];
            cuts[size_t(c.link)].push_back(c.s);
            if (l.twin >= 0 && net.links[size_t(l.twin)].edge == l.edge) cuts[size_t(l.twin)].push_back(l.length - c.s);
        }
        for (auto &c : cuts) std::sort(c.begin(), c.end());
        for (size_t id = 0; id < net.links.size(); ++id) {
            const auto &l = net.links[id];
            if ((l.flags & (Network::Tunnel | Network::Service)) || l.length < 6) continue;
            const float step = l.flags & Network::Motorway ? 6.f : 2.f, begin = runs(l, l.a) ? 0 : l.from, finish = l.signal < 0 && !l.yields && runs(l, l.b) ? l.length : l.end;
            auto place = [](const auto &side, float s) {
                if constexpr (std::is_arithmetic_v<std::decay_t<decltype(side)>>) return float(side);
                else return float(side(s));
            };
            auto line = [&](auto side, float from, float to, float wide, float on, float gap, float worn) {
                from = std::max(from, begin);
                to = std::min(to, finish);
                auto stretch = [&](float from, float to) {
                    for (float s = from; s < to; s += on + gap) {
                        float end = std::min(to, s + on);
                        if (gap <= 0) end = std::min(to, s + 6.f);
                        for (float a = s; a < end - .02f; a += step) segment(out, l, place(side, a), place(side, std::min(end, a + step)), a, std::min(end, a + step), wide, white, worn, skip);
                        if (gap <= 0) s = end - on;
                    }
                };
                for (float c : cuts[id]) {
                    if (c + 1.9f < from || c - 1.9f > to) continue;
                    if (c - 1.9f - from > 4) stretch(from, c - 1.9f);
                    from = c + 1.9f;
                }
                stretch(from, to);
            };
            float stop = l.signal < 0 && !l.yields ? finish : l.stop, left = net.laneOffset(l, 0) + l.lane / 2, right = net.laneOffset(l, l.lanes - 1) - l.lane / 2;
            bool major = l.rank >= 2, freeway = l.flags & Network::Motorway;
            for (int k = 0; k + 1 < l.lanes; ++k) {
                float solid = l.signal >= 0 ? std::min(26.f, l.length * .4f) : 0;
                auto side = [&](float s) { return (net.laneAt(l, s, k) + net.laneAt(l, s, k + 1)) / 2; };
                line(side, begin + .5f, stop - solid - 1, freeway ? .13f : .10f, 3, 9, .34f);
                if (solid > 0) line(side, stop - solid, stop - .3f, .10f, 1, 0, .30f);
            }
            bool twoWay = l.twin >= 0 && !(l.flags & Network::OneWay);
            if (twoWay && int(id) < l.twin && (major || l.width > 7.2f)) {
                float solid = l.signal >= 0 ? std::min(28.f, l.length * .45f) : 0;
                if (l.rank >= 4) { line(.10f, begin, stop, .09f, 1, 0, .28f); line(-.10f, begin, stop, .09f, 1, 0, .28f); }
                else { line(0, begin + .5f, stop - solid - 1, .10f, 3, 6, .34f); if (solid > 0) line(0, stop - solid, stop, .10f, 1, 0, .30f); }
            }
            // The other direction may run right beside it, with nothing but asphalt between them.
            if ((l.flags & Network::OneWay) && !freeway && l.rank >= 1) {
                auto beside = [&](float s) { // where this side's line of the pair runs, if there is one
                    const auto q = net.lane(l, s, l.lanes - 1);
                    const P n = leftOf(q.dir), at{q.at.x, q.at.z};
                    const float guess = l.lane / 2 + 2.3f;
                    const auto o = ways.nearest(at - n * guess, q.at.y - .7f, q.at.y + .7f, 1.4f);
                    if (o.far >= 1.4f || simd_dot(o.dir, q.dir) > -.95f) return -99.f;
                    const float middle = (guess - o.side) / 2;
                    bool open = true;
                    if (!(l.flags & Network::Bridge)) for (float d : {-.5f, 0.f, .5f}) { P p = at - n * (middle + d); open &= ground.onRoad(p.x, p.y); }
                    return open ? net.laneAt(l, s, l.lanes - 1) - middle + .10f : -99.f;
                };
                float was = beside(begin);
                for (float s = begin; s + 2 <= stop; s += 2) {
                    const float now = beside(s + 2);
                    if (was > -90 && now > -90) line([&](float at) { return was + (now - was) * (at - s) / 2; }, s, s + 2, .09f, 1, 0, .28f);
                    was = now;
                }
            }
            if (freeway) { line(left + .05f, 0, l.length, .13f, 1, 0, .24f); line(right - .05f, 0, l.length, .13f, 1, 0, .24f); }
            // Stop and holding lines.
            if (l.signal >= 0) across(out, l, stop - .2f, left - .1f, right + .1f, .32f, 99, 0, white, .22f, skip);
            else if (l.yields && l.rank >= 1 && l.length > 14) across(out, l, l.stop, left - .1f, right + .1f, .30f, .6f, .6f, white, .30f, skip);
            if (l.signal >= 0 && l.length > 24 && l.rank >= 2)
                for (int k = 0; k < l.lanes; ++k) {
                    bool move[3] = {};
                    for (int t : l.out) if (net.turns[size_t(t)].la == k && net.turns[size_t(t)].kind < 3) move[net.turns[size_t(t)].kind] = true;
                    bool mixed = false;
                    for (int j = 0; j < l.lanes; ++j) mixed |= j != k;
                    if (mixed && (move[1] || move[2] || l.lanes > 2))
                        for (float back : {9.f, 32.f}) if (stop - back > l.from + 4) arrow(out, l, net.laneAt(l, stop - back, k), stop - back, move, white, skip);
                }
        }
        // Two lines mark where people cross at signals.
        for (auto &c : net.crossings) {
            if (c.signal < 0) continue;
            const auto &l = net.links[size_t(c.link)];
            float half = l.width / 2 - .25f;
            for (float d : {-1.55f, 1.55f}) across(out, l, c.s + d, half, -half, .14f, 99, 0, white, .26f, skip);
        }
    }

    // Lamps along streets that have none on the map, in the median or behind the kerb.
    template <class Skip> void streetLights(Mesh &out, const std::vector<P> &known, Skip skip) {
        auto close = [&](P p, float r) {
            for (P q : known) if (simd_distance_squared(p, q) < r * r) return true;
            for (auto &q : lights) if (simd_distance_squared(p, P{q.x, q.z}) < r * r) return true;
            return false;
        };
        for (size_t id = 0; id < net.links.size(); ++id) {
            const auto &l = net.links[id];
            if ((l.flags & (Network::Tunnel | Network::Bore | Network::Service)) || l.length < 22 || l.rank < 1) continue;
            if (l.twin >= 0 && int(id) > l.twin) continue;
            bool freeway = l.flags & Network::Motorway, grand = l.rank >= 3;
            // The 40 km/h streets of the centre are lit for people on foot.
            float gap = freeway ? 52 : l.limit <= 40 ? 26 : grand ? 36 : 44, side = l.width / 2 + (freeway ? 1.8f : .75f);
            float s = std::min(12.f, l.length * .3f);
            for (int k = 0; s < l.length - 6; s += gap, ++k) {
                float where = (k % 2 && l.width > 9 && !freeway) || (l.flags & Network::OneWay && l.lanes < 3 && k % 2) ? -side : side;
                auto q = net.on(l, s, where);
                P p{q.at.x, q.at.z}, toRoad = leftOf(q.dir) * (where > 0 ? -1.f : 1.f);
                if (skip(p.x, p.y) || close(p, gap * .55f) || (l.flags & Network::Bridge) || !clearSpot(p, .35f)) continue;
                const float foot = ground.paving(p.x, p.y);
                if (ways.beside(p, foot + 2, foot + 15, 6) < 6) continue; // under a bridge
                lamp(out, p, toRoad, freeway ? 12.f : grand ? 9.6f : 7.6f, freeway ? 2.6f : 1.9f);
            }
        }
    }
    void lamp(Mesh &out, P p, P toRoad, float high, float arm) {
        float g = floor.height(p.x, p.y, ground.paving(p.x, p.y) + .3f);
        const size_t from = out.size();
        Builder m(out);
        m.along({p.x, g, p.y}, toRoad).paint({.70f, .72f, .73f}, Metal);
        m.tube({0, -.1f, 0}, {0, high * .55f, 0}, .095f, .07f, 9);
        m.tube({0, high * .55f, 0}, {0, high - .3f, 0}, .07f, .055f, 9);
        m.tube({0, high - .3f, 0}, {arm * .45f, high + .1f, 0}, .045f, .04f, 7);
        m.tube({arm * .45f, high + .1f, 0}, {arm, high + .12f, 0}, .04f, .035f, 7);
        m.paint({.42f, .44f, .45f}, Satin).box(arm + .18f, high + .06f, 0, .62f, .09f, .26f);
        m.paint({1, .90f, .74f}, Lamp).quad({arm - .06f, high + .055f, .09f}, {arm - .06f, high + .055f, -.09f}, {arm + .42f, high + .055f, -.09f}, {arm + .42f, high + .055f, .09f});
        V b = m.world({arm + .18f, high, 0});
        lights.push_back(simd_float4{b.x, b.y, b.z, 1.f});
        things.posts.push_back({p, .10f, g - 1, g + high, 1});
        belongs(p, 1, from, out);
    }

    // Posts, lanterns, target boards, push buttons and walk signals.
    template <class Skip> void signalPosts(Mesh &out, Skip skip) {
        std::vector<P> made;
        for (auto &s : signals.list)
            for (size_t k = 0; k < s.in.size(); ++k) {
                const auto &l = net.links[size_t(s.in[k].link)];
                int state = s.base + int(k) * Signals::Heads;
                float left = net.laneOffset(l, 0) + l.lane / 2, right = net.laneOffset(l, l.lanes - 1) - l.lane / 2, stop = s.midblock ? l.stop : l.stop;
                P dir = net.on(l, stop, 0).dir;
                bool big = l.lanes >= 3 || l.rank >= 5, arrow = s.in[k].arrow;
                auto near = net.on(l, stop + .5f, left + .75f), off = net.on(l, stop + .5f, right - .8f);
                P kerb = beside(P{near.at.x, near.at.z}, dir, 1, 7), island = beside(P{off.at.x, off.at.z}, dir, -1, 2.4f);
                auto free = [&](P p) { return !ground.onRoad(p.x, p.y) && !inTheWay(p); };
                if (!free(kerb) && !free(island)) island = beside(P{off.at.x, off.at.z}, dir, -1, 9);
                post(out, kerb, dir, state, false, big ? 4.6f + simd_distance(kerb, P{near.at.x, near.at.z}) : 0, made, skip);
                bool median = free(island);
                if (median) post(out, island, dir, state, arrow, 0, made, skip);
                // Beyond the junction, where drivers look while they wait.
                for (int t : l.out) {
                    const auto &q = net.turns[size_t(t)];
                    if (q.kind != Network::Through) continue;
                    const auto &to = net.links[size_t(q.to)];
                    auto far = net.on(to, to.from + .8f, net.laneOffset(to, 0) + to.lane / 2 + .75f);
                    P there = beside(P{far.at.x, far.at.z}, far.dir, 1, 6);
                    if (simd_distance(there, kerb) > 6) post(out, there, dir, state, arrow && !median, 0, made, skip);
                    break;
                }
            }
        for (auto &c : net.crossings) {
            if (c.signal < 0) continue;
            const auto &l = net.links[size_t(c.link)];
            int state = signals.list[size_t(c.signal)].base + c.approach * Signals::Heads + Signals::Walk;
            for (float e : {1.f, -1.f}) {
                auto q = net.on(l, c.s + 1.9f, e * (l.width / 2 + .55f));
                P p{q.at.x, q.at.z}, look = leftOf(q.dir) * -e;
                if (skip(p.x, p.y)) continue;
                walkLight(out, p, look, state, made);
            }
        }
    }
    // Street names on short posts at the corners of the larger junctions.
    template <class Skip> void namePlates(Mesh &out, Skip skip) {
        std::vector<P> done;
        for (auto &l : net.links) {
            if (l.rank < 1 || l.length < 30 || (l.flags & (Network::Motorway | Network::Service | Network::Bridge)) || net.names[size_t(l.name)].empty()) continue;
            auto q = net.on(l, l.from + 3, net.laneOffset(l, 0) + l.lane / 2 + 1.1f);
            P p{q.at.x, q.at.z};
            if (skip(p.x, p.y) || !clearSpot(p, .3f)) continue;
            bool near = false;
            for (P d : done) near |= simd_distance_squared(p, d) < 14 * 14;
            if (near) continue;
            done.push_back(p);
            float g = floor.height(p.x, p.y, ground.paving(p.x, p.y) + .3f);
            const size_t from = out.size();
            Builder m(out);
            m.along({p.x, g, p.y}, q.dir).paint({.68f, .70f, .71f}, Metal).tube({0, -.1f, 0}, {0, 2.95f, 0}, .032f, .032f, 7);
            const std::string &name = net.names[size_t(l.name)];
            float w = std::clamp(font.measure(name) * .105f + .14f, .5f, 1.5f);
            m.paint({.05f, .24f, .17f}, Satin).box(w / 2 + .03f, 2.72f, 0, w, .2f, .02f);
            V f{q.dir.x, 0, q.dir.y}, n{-q.dir.y, 0, q.dir.x};
            V c = m.world({w / 2 + .03f, 2.77f, 0});
            font.write(out, name, c + n * .0125f, f, {0, 1, 0}, .10f, {.95f, .95f, .93f}, 0, .5f, w - .08f);
            font.write(out, name, c - n * .0125f, -f, {0, 1, 0}, .10f, {.95f, .95f, .93f}, 0, .5f, w - .08f);
            things.posts.push_back({p, .05f, g - 1, g + 2.9f, 1});
            belongs(p, 2, from, out);
        }
    }

  private:
    // Remember which vertices fall when the post nearest p is knocked down.
    void belongs(P p, int sheet, size_t from, const Mesh &out) {
        for (size_t i = things.posts.size(); i-- > 0;)
            if (things.posts[i].kind == 1 && simd_distance_squared(things.posts[i].at, p) < 1.2f * 1.2f) {
                if (out.size() > from) things.pieces.push_back({int(i), sheet, from, out.size() - from});
                return;
            }
    }
    bool inTheWay(P p) const {
        const float y = ground.paving(p.x, p.y);
        return ways.beside(p, y - 1.5f, y + 1.5f, 1.7f) < 1.7f;
    }
    bool clearSpot(P p, float r) const {
        if (inTheWay(p)) return false;
        if (ground.onRoad(p.x, p.y) || ground.onRoad(p.x + r, p.y) || ground.onRoad(p.x - r, p.y) || ground.onRoad(p.x, p.y + r) || ground.onRoad(p.x, p.y - r)) return false;
        return (ground.coverAt(p.x, p.y) & 31) != Ground::Void;
    }
    template <class Skip>
    void segment(Mesh &out, const Network::Link &l, float side, float then, float a, float b, float wide, V colour, float worn, Skip skip) const {
        auto p = net.on(l, a, side), q = net.on(l, b, then);
        if (skip(p.at.x, p.at.z, p.at.y)) return;
        P n = leftOf(p.dir) * (wide / 2), m = leftOf(q.dir) * (wide / 2);
        patch(out, {p.at.x + n.x, p.at.z + n.y}, {q.at.x + m.x, q.at.z + m.y}, {q.at.x - m.x, q.at.z - m.y}, {p.at.x - n.x, p.at.z - n.y}, p.at.y, q.at.y, colour, worn);
    }
    template <class Skip>
    void across(Mesh &out, const Network::Link &l, float s, float from, float to, float thick, float on, float gap, V colour, float worn, Skip skip) const {
        for (float w = from; w > to; w -= on + gap) {
            float end = std::max(to, w - on);
            for (float a = w; a > end + .02f; a -= 1.5f) {
                float b = std::max(end, a - 1.5f);
                auto p = net.on(l, s - thick / 2, 0), q = net.on(l, s + thick / 2, 0);
                P n = leftOf(p.dir), p0{p.at.x, p.at.z}, q0{q.at.x, q.at.z};
                if (skip(p0.x + n.x * a, p0.y + n.y * a, p.at.y)) continue;
                patch(out, p0 + n * a, q0 + n * a, q0 + n * b, p0 + n * b, p.at.y, q.at.y, colour, worn);
            }
        }
    }
    void patch(Mesh &out, P a, P b, P c, P d, float ya, float yb, V colour, float worn) const {
        auto put = [&](P p, float y) {
            auto h = floor.under(p.x, p.y, y, .35f);
            float top = h.found && h.y > y - .5f ? h.y : y;
            V n = h.found ? h.normal : V{0, 1, 0};
            out.push_back({p.x, top + .012f, p.y, Paint, n.x, n.y, n.z, worn, p.x, p.y, 0, 0, colour.x, colour.y, colour.z, 0});
        };
        put(a, ya); put(b, yb); put(c, yb);
        put(a, ya); put(c, yb); put(d, ya);
    }
    template <class Skip> void arrow(Mesh &out, const Network::Link &l, float side, float s, const bool *move, V colour, Skip skip) const {
        // Local metres: x to the left, y forward. Stem, then a head for each movement.
        auto put = [&](P a, P b, P c, P d) {
            auto w = [&](P q) { auto p = net.on(l, s + q.y, side + q.x); return P{p.at.x, p.at.z}; };
            auto o = net.on(l, s, side);
            if (skip(o.at.x, o.at.z, o.at.y)) return;
            patch(out, w(a), w(b), w(c), w(d), o.at.y, o.at.y, colour, .26f);
        };
        bool ahead = move[0];
        put(P{.075f, -2.2f}, P{.075f, ahead ? 1.1f : .5f}, P{-.075f, ahead ? 1.1f : .5f}, P{-.075f, -2.2f});
        if (ahead) put(P{.34f, 1.1f}, P{0, 2.5f}, P{0, 2.5f}, P{-.34f, 1.1f});
        for (int k = 1; k < 3; ++k)
            if (move[k]) {
                float e = k == 1 ? 1.f : -1.f;
                P a{0, .5f}, b{0, .35f}, c{e * .55f, .75f}, d{e * .55f, .9f}, tip{e * 1.05f, 1.0f}, p{e * .52f, 1.25f}, q{e * .62f, .42f};
                if (e > 0) { put(d, a, b, c); put(p, tip, tip, q); } else { put(a, d, c, b); put(q, tip, tip, p); }
            }
    }
    // The first place off the road from here on, to the left of a street or, with side -1, to the right.
    P beside(P p, P dir, float side, float reach) const {
        for (float d = 0; d < reach; d += .3f) {
            const P q = p + leftOf(dir) * (side * d);
            if (!ground.onRoad(q.x, q.y) && !inTheWay(q)) return q;
        }
        return p;
    }
    static bool used(std::vector<P> &made, P p) {
        for (P q : made) if (simd_distance_squared(p, q) < 1.1f * 1.1f) return true;
        made.push_back(p);
        return false;
    }
    template <class Skip> void post(Mesh &out, P p, P travel, int state, bool arrow, float arm, std::vector<P> &made, Skip skip) {
        if (skip(p.x, p.y) || ground.onRoad(p.x, p.y) || inTheWay(p)) return;
        const auto foot = floor.under(p.x, p.y, ground.paving(p.x, p.y) + .3f, 0);
        const float g = foot.found ? foot.y : ground.paving(p.x, p.y); // the hand-made foreshore is not part of the floor yet
        const size_t from = out.size();
        Builder m(out);
        m.along({p.x, g, p.y}, leftOf(travel)); // local +z: where the traffic goes. The driver's right is local -x.
        bool shared = used(made, p);
        if (!shared) {
            m.paint({.66f, .68f, .69f}, Metal).tube({0, -.6f, 0}, {0, arm > 0 ? 6.1f : 4.35f, 0}, .062f, .05f, 9);
            m.paint({.60f, .62f, .63f}, Satin).box(0, -.02f, 0, .34f, .05f, .34f);
            things.posts.push_back({p, .075f, g - 1, g + 4.3f, 1});
        }
        float turn = shared ? .32f : 0;
        lantern(m, -turn, 2.75f, state + Signals::Main, 0, 3);
        if (arrow) lantern(m, -turn - .42f, 2.75f, state + Signals::Arrow, 3, 3);
        if (arm > 0 && !shared) {
            m.paint({.66f, .68f, .69f}, Metal);
            m.tube({0, 5.6f, 0}, {-arm, 6.05f, 0}, .055f, .04f, 8);
            m.tube({0, 6.1f, 0}, {-arm * .5f, 5.86f, 0}, .02f, .02f, 5);
            lantern(m, .25f - arm, 5.05f, state + Signals::Main, 0, 3);
        }
        belongs(p, 1, from, out);
    }
    // A column of lenses in a black housing with hoods and a target board. Local +z points where the traffic goes, and the
    // lenses look back at it.
    void lantern(Builder &m, float x, float y, int state, int aspect, int count) const {
        constexpr float pitch = .30f, r = .10f;
        float h = pitch * count, front = -.16f;
        m.paint({.045f, .047f, .05f}, Satin);
        m.box(x, y - .12f, front + .11f, .46f, h + .24f, .012f);
        m.box(x, y - .02f, front + .19f, .28f, h + .04f, .15f);
        m.paint({.90f, .90f, .88f}, Matte);
        for (float e : {-1.f, 1.f}) m.quad({x + e * .215f + .009f, y - .11f, front + .103f}, {x + e * .215f - .009f, y - .11f, front + .103f}, {x + e * .215f - .009f, y + h + .11f, front + .103f}, {x + e * .215f + .009f, y + h + .11f, front + .103f});
        for (int k = 0; k < count; ++k) {
            float cy = y + pitch * (count - k - .5f); // red on top
            m.kind = Lens; m.param = float(state * 16 + aspect + k); m.colour = {1, 1, 1}; m.aux = 0;
            auto put = [&](float dx, float dy) { m.vertex({x + dx * r, cy + dy * r, front + .098f}, {0, 0, -1}, dx, dy); };
            put(1, -1); put(-1, -1); put(-1, 1); put(1, -1); put(-1, 1); put(1, 1);
            // The hood: a half cylinder over the lens.
            m.paint({.04f, .042f, .045f}, Satin);
            for (int i = 0; i < 7; ++i) {
                float a = pi * (i / 7.f * 1.3f - .15f), b = pi * ((i + 1) / 7.f * 1.3f - .15f), q = r + .012f;
                V p0{x + cosf(a) * q, cy + sinf(a) * q, front + .10f}, p1{x + cosf(b) * q, cy + sinf(b) * q, front + .10f}, z{0, 0, -.17f};
                m.quad(p0, p1, p1 + z, p0 + z);
                m.quad(p1, p0, p0 + z, p1 + z);
            }
        }
    }
    void walkLight(Mesh &out, P p, P look, int state, std::vector<P> &made) {
        float g = floor.height(p.x, p.y, ground.paving(p.x, p.y) + .3f);
        if (ground.onRoad(p.x, p.y) || inTheWay(p)) return;
        const size_t from = out.size();
        Builder m(out);
        m.along({p.x, g, p.y}, -leftOf(look)); // the lantern looks across the road at people on the far side
        if (!used(made, p)) {
            m.paint({.66f, .68f, .69f}, Metal).tube({0, -.1f, 0}, {0, 3.1f, 0}, .055f, .055f, 8);
            things.posts.push_back({p, .07f, g - 1, g + 3, 1});
        }
        constexpr float y = 2.2f, front = -.14f;
        m.paint({.045f, .047f, .05f}, Satin).box(0, y, front + .1f, .30f, .60f, .16f);
        for (int k = 0; k < 2; ++k) {
            float cy = y + .15f + .3f * (1 - k);
            m.kind = Lens; m.param = float(state * 16 + 6 + k); m.colour = {1, 1, 1};
            auto put = [&](float dx, float dy) { m.vertex({dx * .115f, cy + dy * .115f, front + .018f}, {0, 0, -1}, dx, dy); };
            put(1, -1); put(-1, -1); put(-1, 1); put(1, -1); put(-1, 1); put(1, 1);
        }
        // Push-button box with its raised arrow, towards those who wait here.
        m.paint({.93f, .72f, .10f}, Satin).box(0, .92f, .075f, .10f, .20f, .05f);
        m.paint({.75f, .76f, .77f}, Metal).box(0, .96f, .105f, .045f, .045f, .02f);
        belongs(p, 1, from, out);
    }
};
} // namespace street
