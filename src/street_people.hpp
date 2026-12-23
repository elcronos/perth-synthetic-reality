#pragma once
#include "street_transit.hpp"
#include <unordered_map>
#include <memory>

namespace street {
// Figures and movement clips from the Microsoft Rocketbox library (MIT licence), packed by
// streets/people.py. Clips hold world rotations for each joint, so any figure can play any of them.
struct Figures {
    static constexpr int joints = 26, clips = 12;
    static constexpr int player = 12; // the look of the person that the player walks around as
    enum Clip { Walk, Walk2, Brisk, Run, Breathe, Waiting, LookAround, Text_, Talk, Talk2, Sit, Phone };
    struct Loop { int first, count; float speed, rate; };
    struct Figure { int range[3][2]; bool woman, uniform; std::string name; V place[joints]; Quat bind[joints]; };
    std::vector<Loop> loops;         // men's clips, then women's
    std::vector<Figure> figures;
    std::vector<Quat> turns;
    std::vector<V> hips;
    std::vector<int> parent;
    Mesh mesh;                       // all figures at all levels of detail

    explicit Figures(const Pack &p) {
        auto c = p.get<int32_t>("clip"), h = p.get<int32_t>("parent"), r = p.get<int32_t>("range"), w = p.get<int32_t>("woman");
        auto s = p.get<float>("rate"), hip = p.get<float>("hip"), b = p.get<float>("bind"), l = p.get<float>("place");
        auto q = p.get<int16_t>("quat");
        auto v = p.get<uint8_t>("vert");
        for (size_t i = 0; i < c.rows; ++i) loops.push_back({c[i][0], c[i][1], s[i][0], s[i][1]});
        parent.assign(h.data, h.data + h.size());
        turns.resize(q.rows);
        for (size_t i = 0; i < q.rows; ++i) { const int16_t *t = q[i]; turns[i] = unit({t[0] / 32767.f, t[1] / 32767.f, t[2] / 32767.f, t[3] / 32767.f}); }
        for (size_t i = 0; i < hip.rows; ++i) hips.push_back(V{hip[i][0], hip[i][1], hip[i][2]});
        for (size_t i = 0; i < w.size(); ++i) {
            Figure f;
            f.woman = w.data[i] != 0;
            f.name = p.text("name", "nameat", i);
            f.uniform = f.name.rfind("Construction", 0) == 0 || f.name.rfind("Medical", 0) == 0; // everybody wears the same colours
            for (int k = 0; k < 3; ++k) { f.range[k][0] = r[i * 3 + size_t(k)][0]; f.range[k][1] = r[i * 3 + size_t(k)][1]; }
            for (int j = 0; j < joints; ++j) {
                const float *a = l[i * joints + size_t(j)], *t = b[i * joints + size_t(j)];
                f.place[j] = V{a[0], a[1], a[2]};
                f.bind[j] = {t[0], t[1], t[2], t[3]};
            }
            figures.push_back(std::move(f));
        }
        // Unpack 24-byte vertices into the renderer's layout: four joints in one number, weights in colour, and the
        // part of the figure in one number with the share of the sky that the rest of the body leaves free. The fourth
        // number of a place is the turn of the pictures there, from 1 to 2, and below zero where they are mirrored.
        mesh.resize(v.rows);
        for (size_t i = 0; i < v.rows; ++i) {
            const uint8_t *t = v[i];
            int16_t at[4];
            uint16_t uv[2];
            memcpy(at, t, 8);
            memcpy(uv, t + 12, 4);
            auto n = reinterpret_cast<const int8_t *>(t + 8);
            const uint8_t *j = t + 16, *w4 = t + 20;
            const int code = uint16_t(at[3]);
            mesh[i] = {at[0] * 1e-4f, at[1] * 1e-4f, at[2] * 1e-4f, (1 + (code >> 8) / 256.f) * (code & 8 ? -1 : 1), n[0] / 127.f, n[1] / 127.f, n[2] / 127.f, (code & 7) + .98f * n[3] / 127.f,
                       uv[0] / 65535.f, uv[1] / 65535.f, float(j[0] + 32 * j[1]), float(j[2] + 32 * j[3]), w4[0] / 255.f, w4[1] / 255.f, w4[2] / 255.f, w4[3] / 255.f};
        }
    }
    const Loop &loop(bool woman, int clip) const { return loops[size_t(clip + (woman ? clips : 0))]; }
    // Joint matrices for a mix of two clips. Writes 3 rows per joint.
    void pose(const Figure &f, int a, float fa, int b, float fb, float mix, simd_float4 *out) const {
        const Loop &la = loop(f.woman, a), &lb = loop(f.woman, b);
        auto pair = [](const Loop &l, float t, int &i, int &k) { t = fmodf(t, float(l.count)); if (t < 0) t += l.count; i = std::min(l.count - 1, int(t)); k = (i + 1) % l.count; float u = t - i; i += l.first; k += l.first; return u; };
        int i0, i1, j0, j1;
        float u = pair(la, fa, i0, i1), w = pair(lb, fb, j0, j1);
        Quat turn[joints];
        V at[joints];
        for (int j = 0; j < joints; ++j) {
            size_t k = size_t(j);
            Quat q = blend(turns[size_t(i0) * joints + k], turns[size_t(i1) * joints + k], u);
            if (mix > .001f) q = blend(q, blend(turns[size_t(j0) * joints + k], turns[size_t(j1) * joints + k], w), mix);
            turn[j] = q;
        }
        V hip = hips[size_t(i0)] * (1 - u) + hips[size_t(i1)] * u, other = hips[size_t(j0)] * (1 - w) + hips[size_t(j1)] * w;
        at[0] = (hip * (1 - mix) + other * mix) * (f.place[0].y / (f.woman ? .92f : .895f));
        for (int j = 1; j < joints; ++j) { int p = parent[size_t(j)]; at[j] = at[p] + turn[p].turn(f.bind[p].back(f.place[j] - f.place[p])); }
        for (int j = 0; j < joints; ++j) {
            Quat q = turn[j] * Quat{-f.bind[j].x, -f.bind[j].y, -f.bind[j].z, f.bind[j].w};
            V x = q.turn(V{1, 0, 0}), y = q.turn(V{0, 1, 0}), z = q.turn(V{0, 0, 1}), t = at[j] - q.turn(f.place[j]);
            out[j * 3] = simd_float4{x.x, y.x, z.x, t.x};
            out[j * 3 + 1] = simd_float4{x.y, y.y, z.y, t.y};
            out[j * 3 + 2] = simd_float4{x.z, y.z, z.z, t.z};
        }
    }

  private:
    static Quat unit(Quat q) { float k = 1 / sqrtf(std::max(1e-9f, q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w)); return {q.x * k, q.y * k, q.z * k, q.w * k}; }
    static Quat blend(Quat a, Quat b, float t) {
        float s = a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w < 0 ? -t : t, k = 1 - t;
        return unit({a.x * k + b.x * s, a.y * k + b.y * s, a.z * k + b.z * s, a.w * k + b.w * s});
    }
};

struct Body2 { simd_float4 place, look, was; }; // feet and heading; figure, first joint row, lean, random number; last frame's feet

struct Person {
    int id = 0, figure = 0;
    enum State { Going, AtKerb, Standing, Boarding, Fallen } state = Going;
    int edge = -1, way = 1;            // direction along the edge
    float s = 0, lateral = 0, pace = 1.35f;
    V p{0, 0, 0};
    P v{0, 0};
    float yaw = 0, face = 0;           // heading, and where a standing person looks
    float stride = 0, idleAt = 0, moving = 0, running = 0; // clip clocks and blends
    int idle = Figures::Breathe, walk = Figures::Walk;
    float height = 1, wait = 0, lean = 0, leanTo = 0, seed = 0, stay = 0;
    simd_float4 drawn{0, 0, 0, 1e3f};  // where the last frame showed them
    int gate = -1;                     // crossing being used, as an index of gates
    int stop = -1, bus = 0;            // waiting at a bus stop, or walking to a bus
    P target{0, 0};
};

// People on the mapped footpaths: numbers follow place and hour, and everybody waits for the walk signal.
class Crowd {
  public:
    struct Edge { int a, b, first, count, kind; bool raised; int gate, gates; float length, left, right, day, night; };
    struct Gate { float from, to; std::vector<int> crossings; bool signal; };
    std::vector<P> nodes, points;
    std::vector<Edge> edges;
    std::vector<Gate> gates;
    std::vector<std::vector<int>> at; // edges at each node
    std::vector<std::unique_ptr<Person>> people;
    P viewer{0, 0}, look{0, -1};
    float reach = 120;
    int limit = 220;
    float hour = 12, cold = 0;         // cold: from 0 in January to 1 in July
    bool weekend = false;
    struct Other { P p, v; float radius; }; // the player on foot
    std::vector<Other> others;

    Crowd(const Pack &p, const Figures &f, Traffic &t, Transit &r, const Floor &fl, const Ground &g, const Obstacles &o)
        : figures(f), traffic(t), transit(r), floor(fl), ground(g), things(o), dice(77) {
        auto n = p.get<float>("node"), q = p.get<float>("point"), m = p.get<float>("room"), b = p.get<float>("busy"), k = p.get<float>("gate");
        auto e = p.get<int32_t>("edge");
        for (size_t i = 0; i < n.rows; ++i) nodes.push_back(P{n[i][0], n[i][1]});
        for (size_t i = 0; i < q.rows; ++i) points.push_back(P{q[i][0], q[i][1]});
        at.resize(nodes.size());
        const auto &net = t.net;
        for (size_t i = 0; i < k.rows; ++i) {
            Gate w{k[i][0], k[i][1], {}, false};
            int row = int(k[i][2]);
            if (row >= 0) {
                P where{0, 0};
                bool found = false;
                for (size_t c = 0; c < net.crossings.size(); ++c) if (net.crossings[c].id == row) { where = net.crossings[c].at; found = true; }
                for (size_t c = 0; c < net.crossings.size() && found; ++c)
                    if (simd_distance_squared(net.crossings[c].at, where) < 1) { w.crossings.push_back(int(c)); w.signal |= net.crossings[c].signal >= 0; }
            }
            gates.push_back(std::move(w));
        }
        for (size_t i = 0; i < e.rows; ++i) {
            const int32_t *v = e[i];
            Edge x{v[0], v[1], v[2], v[3], v[4] % 16, v[4] >= 16, v[5], v[6], 0, m[i][0], m[i][1], b[i][0], b[i][1]};
            for (int j = 1; j < x.count; ++j) x.length += simd_distance(points[size_t(x.first + j)], points[size_t(x.first + j - 1)]);
            if (x.length < .3f) continue;
            at[size_t(x.a)].push_back(int(edges.size()));
            at[size_t(x.b)].push_back(int(edges.size()));
            edges.push_back(x);
        }
    }
    void clear() { people.clear(); ringAt = P{1e9f, 0}; }
    void populate() {
        survey();
        fill(limit * 4, false);
        stops(true);
    }
    // Share of the busiest hour, for places busy by day and by night.
    static float dayShare(float h, bool weekend) {
        static const float work[] = {.01f, .005f, .003f, .003f, .006f, .02f, .08f, .32f, .66f, .48f, .52f, .72f, 1.f, .92f, .62f, .60f, .78f, .84f, .42f, .22f, .15f, .10f, .06f, .03f};
        static const float rest[] = {.02f, .01f, .005f, .005f, .006f, .015f, .05f, .11f, .24f, .45f, .62f, .74f, .80f, .80f, .74f, .66f, .52f, .36f, .24f, .18f, .13f, .09f, .06f, .04f};
        return at24(weekend ? rest : work, h);
    }
    static float nightShare(float h, bool weekend) {
        static const float t[] = {.62f, .40f, .18f, .06f, .02f, .02f, .03f, .06f, .10f, .12f, .15f, .22f, .32f, .30f, .24f, .24f, .32f, .52f, .78f, .95f, 1.f, .98f, .92f, .78f};
        return at24(t, h) * (weekend ? 1 : .62f);
    }
    void update(float dt) {
        clock += dt;
        for (int &w : traffic.walkers) w = 0;
        // After a jump across town the streets there are already busy.
        if (simd_distance(before, viewer) > 60) { std::erase_if(people, [&](const std::unique_ptr<Person> &q) { return simd_distance(P{q->p.x, q->p.z}, viewer) > reach; }); populate(); }
        before = viewer;
        survey();
        if ((thin += dt) > .5f) { thin = 0; recycle(); fill(8, true); stops(false); }
        // Neighbours by 4 m cells.
        cells.clear();
        for (auto &q : people) cells[key(q->p.x, q->p.z)].push_back(q.get());
        for (auto &q : people) think(*q, dt);
    }
    // Place on an edge. side is metres to the left of its drawn direction.
    P on(const Edge &e, float s, float side, P *dir = nullptr) const {
        s = std::clamp(s, 0.f, e.length);
        for (int j = 1; j < e.count; ++j) {
            P a = points[size_t(e.first + j - 1)], b = points[size_t(e.first + j)];
            float l = simd_distance(a, b);
            if (s <= l || j + 1 == e.count) {
                P d = (b - a) / std::max(l, 1e-4f);
                if (dir) *dir = d;
                return a + d * std::min(s, l) + leftOf(d) * side;
            }
            s -= l;
        }
        return points[size_t(e.first)];
    }
    float busyNow(const Edge &e) const { return e.day * dayShare(hour, weekend) + e.night * nightShare(hour, weekend); }

  private:
    const Figures &figures;
    Traffic &traffic;
    Transit &transit;
    const Floor &floor;
    const Ground &ground;
    const Obstacles &things;
    Dice dice;
    float thin = 0;
    double clock = 0;
    int serial = 0;
    P ringAt{1e9f, 0}, before{1e9f, 0};
    float ringHour = -1, expected = 0;
    std::vector<std::pair<int, float>> ring;
    std::unordered_map<int, std::vector<Person *>> cells;

    static float at24(const float *t, float h) { int i = int(h) % 24; float u = h - floorf(h); return t[i] * (1 - u) + t[(i + 1) % 24] * u; }
    static int key(float x, float z) { return int(floorf(x / 4)) * 4099 + int(floorf(z / 4)); }
    void survey() {
        if (simd_distance(ringAt, viewer) < 20 && fabsf(ringHour - hour) < .2f) return;
        ringAt = viewer;
        ringHour = hour;
        ring.clear();
        expected = 0;
        for (size_t i = 0; i < edges.size(); ++i) {
            const Edge &e = edges[i];
            P mid = points[size_t(e.first + e.count / 2)];
            if (simd_distance(mid, viewer) > reach + e.length / 2) continue;
            float n = busyNow(e) / 60 / 1.35f * e.length;
            expected += n;
            ring.push_back({int(i), n});
        }
    }
    int figureFor(const Edge *e, P where) {
        // Nobody should meet their double, least of all the player.
        uint64_t near = uint64_t(1) << Figures::player;
        for (auto &q : people) if (q->figure >= 0 && simd_distance_squared(P{q->p.x, q->p.z}, where) < 18 * 18) near |= uint64_t(1) << q->figure;
        for (int tries = 0;; ++tries) {
            int i = dice.below(int(figures.figures.size()));
            if (tries < 60 && near >> i & 1) continue;
            if (dice() < often(figures.figures[size_t(i)].name, e)) return i;
        }
    }
    // Suits in the office streets and building workers on workdays, sports wear on the river paths, jackets and
    // jumpers in the cooler months.
    float often(const std::string &n, const Edge *e) const {
        auto is = [&](const char *s) { return n.rfind(s, 0) == 0; };
        if (is("Business")) return !weekend && hour > 6.5f && hour < 19 && e && e->day > 6 ? 1 : .08f;
        if (is("Sports")) return e && (e->kind == 3 || e->kind == 4 || e->day < 5) ? 1 : .12f;
        if (is("Construction")) return !weekend && hour > 5.5f && hour < 17 ? .35f : .02f;
        if (is("Medical")) return .20f;
        if (n == "Female_Adult_06") return .35f;
        static const char *const warm[] = {"Female_Adult_02", "Female_Adult_12", "Female_Adult_14", "Male_Adult_03", "Male_Adult_04", "Male_Adult_05",
                                           "Male_Adult_12", "Male_Adult_13", "Male_Adult_17", "Male_Adult_20"};
        for (auto *w : warm) if (n == w) return .22f + .70f * cold;
        return .9f - .45f * cold;
    }
    Person *make(P where, float yaw, bool raised) {
        auto q = std::make_unique<Person>();
        q->id = ++serial;
        q->figure = -1; // the caller chooses one
        q->p = V{where.x, level(where, raised), where.y};
        q->yaw = q->face = yaw;
        q->seed = dice();
        q->height = dice.range(.95f, 1.045f);
        q->pace = dice.range(1.12f, 1.58f);
        q->walk = dice() < .6f ? Figures::Walk : dice() < .6f ? Figures::Walk2 : Figures::Brisk;
        q->stride = dice() * 60;
        q->idleAt = dice() * 400;
        people.push_back(std::move(q));
        return people.back().get();
    }
    float level(P w, bool raised) const {
        float from = raised ? 90 : (ground.inside(w.x, w.y) ? ground.surface(w.x, w.y) : 3) + 1.1f;
        auto h = floor.under(w.x, w.y, from, .2f);
        return h.found ? h.y : from - 1.1f;
    }
    void fill(int most, bool hidden) {
        float want = limit * (1 - expf(-expected / limit)); // thins out smoothly, levels off in a crush
        int now = 0;
        for (auto &q : people) now += q->stop < 0;
        if (ring.empty() || expected <= 0) return;
        for (int k = 0; k < most && now < int(want); ++k) {
            float t = dice() * expected;
            const Edge *e = nullptr;
            int id = 0;
            for (auto &r : ring) if ((t -= r.second) <= 0) { id = r.first; e = &edges[size_t(id)]; break; }
            if (!e) continue;
            float s = dice() * e->length, side = -e->right + dice() * (e->left + e->right);
            bool inRoad = false;
            for (int g = e->gate; g < e->gate + e->gates; ++g) inRoad |= s > gates[size_t(g)].from - 1 && s < gates[size_t(g)].to + 1;
            if (inRoad) continue;
            P d, w = on(*e, s, side, &d);
            float far = simd_distance(w, viewer);
            if (far > reach || (hidden && far < reach * .62f && traffic.sees(w)) || far < 2.5f) continue;
            if (!hidden && far > 55 && dice() < .55f) continue; // most of them where they can be made out
            Person *q = make(w, yawOf(d), e->raised);
            q->edge = id;
            q->way = dice() < .5f ? 1 : -1;
            q->s = s;
            q->lateral = side;
            q->yaw = yawOf(d * float(q->way));
            q->figure = figureFor(e, w);
            q->moving = 1;
            const std::string &n = figures.figures[size_t(q->figure)].name;
            if (n.rfind("Sports", 0) == 0 && dice() < .7f) { q->pace = dice.range(2.6f, 3.3f); q->running = 1; }
            ++now;
            // In squares and malls some people stand and talk, or look at a phone.
            if (e->kind == 1 && dice() < .30f && q->running == 0) {
                q->state = Person::Standing;
                q->stay = dice.range(25, 140);
                q->idle = dice() < .45f ? Figures::Text_ : dice() < .5f ? Figures::Phone : Figures::Waiting;
                q->moving = 0;
                if (dice() < .6f) {
                    float a = dice() * 2 * pi, gap = dice.range(.75f, 1.1f);
                    P f = heading(a);
                    Person *r = make(w + f * gap, a + pi, e->raised);
                    r->edge = q->edge; r->way = q->way; r->s = s; r->lateral = side; r->figure = figureFor(e, w); r->state = Person::Standing; r->stay = q->stay; r->moving = 0;
                    q->face = a; r->face = a + pi;
                    q->idle = dice() < .5f ? Figures::Talk : Figures::Talk2;
                    r->idle = dice() < .5f ? Figures::Waiting : Figures::Talk2;
                    ++now;
                }
            }
        }
    }
    void recycle() {
        std::erase_if(people, [&](const std::unique_ptr<Person> &q) {
            P w{q->p.x, q->p.z};
            float d = simd_distance(w, viewer);
            return q->bus < 0 || d > reach + 30 || (q->stay < 0 && (d > 40 || !traffic.sees(w)));
        });
    }
    // Bus stops ------------------------------------------------------------------------------------------
    void stops(bool first) {
        for (size_t i = 0; i < transit.stops.size(); ++i) {
            const auto &o = transit.stops[i];
            if (o.link < 0) continue;
            P k{o.kerb.x, o.kerb.z};
            float d = simd_distance(k, viewer);
            if (d > reach) continue;
            int now = 0;
            for (auto &q : people) now += q->stop == int(i) && q->state == Person::Standing;
            // More people the busier the hour, and only while buses are due.
            uint32_t h = mix32(uint32_t(i) * 77 + uint32_t(hour * 4));
            float busy = dayShare(hour, weekend);
            int want = int((float(h % 100) / 100) * 7.5f * busy + .35f);
            if (now >= want || int(people.size()) > limit + 40) continue;
            if (!first && traffic.sees(k) && d < 70) continue;
            if (now == 0 && transit.departures(int(i), 1, 2400).empty()) continue;
            P side = leftOf(o.dir), spot = k + side * dice.range(.9f, 2.6f) + o.dir * dice.range(-4.5f, 5.5f);
            bool close = false;
            for (auto &q : people) close |= simd_distance(P{q->p.x, q->p.z}, spot) < .7f;
            things.near(spot, .6f, [&](const Obstacles::Wall &w, int) { P e = w.b - w.a; float u = std::clamp(simd_dot(spot - w.a, e) / std::max(1e-5f, simd_length_squared(e)), 0.f, 1.f); close |= simd_distance(spot, w.a + e * u) < .4f; }, [&](const Obstacles::Post &w, int) { close |= simd_distance(w.at, spot) < w.radius + .3f; });
            if (close) continue;
            Person *q = make(spot, yawOf(-side), false);
            q->figure = figureFor(nullptr, spot);
            q->stop = int(i);
            q->state = Person::Standing;
            q->stay = 1e6f;
            q->moving = 0;
            q->face = yawOf(simd_normalize(-side * dice.range(.5f, 1.f) - o.dir * dice.range(-.4f, 1.1f)));
            q->yaw = q->face;
            float r = dice();
            q->idle = r < .38f ? Figures::Text_ : r < .62f ? Figures::Waiting : r < .8f ? Figures::LookAround : Figures::Breathe;
        }
        for (auto &r : transit.runs) {
            auto &run = r.second;
            if (!run.open || run.door < .8f || run.served) continue;
            run.served = true;
            Agent *a = nullptr;
            for (auto &b : traffic.agents) if (b->id == r.first) a = b.get();
            int stop = transit.nextStop(run);
            if (!a || stop < 0) continue;
            const auto &o = transit.stops[size_t(stop)];
            // Those waiting go to the front door, one after another. At the end of the route everybody gets off.
            const bool last = transit.last(run);
            float after = .4f;
            for (auto &q : people)
                if (!last && q->stop == stop && q->state == Person::Standing && dice() < .8f) { q->state = Person::Boarding; q->bus = r.first; q->wait = after; after += dice.range(1.1f, 1.9f); ++run.boarded; }
            // A few get off at the middle door and walk on.
            int off = last ? 3 + dice.below(5) : dice.below(4);
            V door = a->body.world(V{-1.75f, 0, -.07f});
            if (simd_distance(P{door.x, door.z}, viewer) < reach)
                for (int k = 0; k < off; ++k) {
                    int edge = closest(P{o.kerb.x, o.kerb.z}, 12);
                    if (edge < 0) break;
                    Person *q = make(P{door.x, door.z} + o.dir * (dice() - .5f), yawOf(leftOf(o.dir)), false);
                    q->figure = figureFor(&edges[size_t(edge)], P{door.x, door.z});
                    q->edge = edge;
                    q->s = project(edges[size_t(edge)], P{q->p.x, q->p.z});
                    q->way = dice() < .5f ? 1 : -1;
                    q->wait = -k * 1.5f;
                }
        }
    }
    int closest(P w, float reach_) const {
        int best = -1;
        for (auto &r : ring) {
            const Edge &e = edges[size_t(r.first)];
            float d = simd_distance(on(e, project(e, w), 0), w);
            if (d < reach_ && e.gates == 0) { reach_ = d; best = r.first; }
        }
        return best;
    }
    float project(const Edge &e, P w) const {
        float best = 1e9f, s = 0, out = 0;
        for (int j = 1; j < e.count; ++j) {
            P a = points[size_t(e.first + j - 1)], b = points[size_t(e.first + j)], d = b - a;
            float l = simd_length(d), u = std::clamp(simd_dot(w - a, d) / std::max(1e-5f, l * l), 0.f, 1.f), far = simd_distance_squared(w, a + d * u);
            if (far < best) { best = far; out = s + u * l; }
            s += l;
        }
        return out;
    }
    // Movement -------------------------------------------------------------------------------------------
    bool mayCross(const Gate &g, P from, P to, const Person &q) const {
        const auto &net = traffic.net;
        if (g.signal) {
            for (int c : g.crossings) {
                const auto &x = net.crossings[size_t(c)];
                if (x.signal >= 0 && traffic.signals.at(x.signal, x.approach, Signals::Walk) > .5f) return false;
            }
            return true;
        }
        // Look both ways: nothing may reach the crossing before we are over. Patience shortens the gap.
        P mid = (from + to) / 2, across = simd_normalize(to - from + P{1e-5f, 0});
        float need = simd_distance(from, to) / q.pace + std::max(.2f, 1.6f - q.wait * .07f);
        auto coming = [&](P at_, P v, float half) {
            float speed = simd_length(v);
            if (speed < .7f) return simd_distance(at_, mid) < half + 1.2f;
            P d = mid - at_;
            float ahead = simd_dot(d, v) / speed;
            if (ahead < -half) return false;
            return fabsf(simd_dot(d, leftOf(v / speed))) < simd_distance(from, to) / 2 + 2.2f && (ahead - half) / speed < need && fabsf(simd_dot(across, v / speed)) < .85f;
        };
        for (auto &a : traffic.agents) {
            P at_{a->body.p.x, a->body.p.z};
            if (fabsf(a->body.p.y - q.p.y) > 4) continue;
            if (simd_distance_squared(at_, mid) < 75 * 75 && coming(at_, P{a->body.v.x, a->body.v.z}, a->machine().length / 2)) return false;
        }
        for (auto &h : traffic.hazards) if (h.owner == 0 && h.level(q.p.y) && coming(h.at, h.v, h.length / 2)) return false;
        return true;
    }
    void think(Person &q, float dt) {
        P w{q.p.x, q.p.z}, goal = w;
        float pace = q.pace;
        q.wait += dt;
        if (q.state == Person::Fallen) {
            q.v *= 1 - std::min(1.f, dt * 3);
            if (q.wait > 4.5f) { q.leanTo = 0; if (q.lean < .06f) { q.state = q.edge >= 0 ? Person::Going : Person::Standing; q.stay = 20; } }
            advance(q, dt, w, 0);
            return;
        }
        if (q.state == Person::Standing) {
            q.stay -= dt;
            if (q.stay < 0 && q.edge >= 0) { q.state = Person::Going; q.stay = 0; }
        } else if (q.state == Person::Boarding) {
            Agent *a = nullptr;
            for (auto &b : traffic.agents) if (b->id == q.bus) a = b.get();
            auto *r = a ? transit.runOf(q.bus) : nullptr;
            if (!r || !r->open) { q.state = Person::Standing; q.bus = 0; }
            else if (q.wait > 0) {
                float z = -a->machine().length / 2 + 1.0f;
                V out = a->body.world(V{-1.75f, 0, z}), in = a->body.world(V{-.95f, 0, z});
                goal = P{out.x, out.z};
                if (simd_distance(w, goal) < .5f || a->body.local(q.p).x > -1.7f) goal = P{in.x, in.z};
                if (a->body.local(q.p).x > -1.25f) { q.bus = -1; return; } // aboard
            }
        } else if (q.edge >= 0) {
            const Edge *e = &edges[size_t(q.edge)];
            if (q.way > 0 ? q.s >= e->length - .35f : q.s <= .35f) { if (!next(q)) return; e = &edges[size_t(q.edge)]; }
            // Wait at the kerb until it is our turn.
            bool hold = false;
            q.gate = -1;
            for (int g = e->gate; g < e->gate + e->gates; ++g) {
                const Gate &x = gates[size_t(g)];
                float enter = q.way > 0 ? x.from - q.s : q.s - x.to; // distance to the kerb ahead
                bool on_ = q.s > x.from - .1f && q.s < x.to + .1f;
                if (on_) {
                    q.gate = g;
                    for (int c : x.crossings) ++traffic.walkers[size_t(c)];
                    // Hurry when the figure starts flashing.
                    pace = std::max(pace, 1.45f);
                    if (x.signal && !mayCross(x, w, w, q)) pace = std::max(pace, 2.0f);
                } else if (enter >= 0 && enter < 1.1f + .5f * pace) {
                    P a = on(*e, q.way > 0 ? x.from : x.to, 0), b = on(*e, q.way > 0 ? x.to : x.from, 0);
                    if (enter < 1.5f && !mayCross(x, a, b, q)) hold = true;
                }
            }
            if (hold) {
                if (q.state != Person::AtKerb) { q.state = Person::AtKerb; q.wait = 0; q.idle = dice() < .3f ? Figures::LookAround : dice() < .4f ? Figures::Text_ : Figures::Waiting; }
                P d;
                on(*e, q.s, 0, &d);
                q.face = yawOf(d * float(q.way));
            } else {
                if (q.state == Person::AtKerb) q.state = Person::Going;
                float ahead = q.s + q.way * (.7f + .35f * pace);
                goal = on(*e, ahead, q.lateral);
                if (ahead > e->length || ahead < 0) { // look round the corner
                    P d;
                    on(*e, q.way > 0 ? e->length : 0, 0, &d);
                    goal += d * (ahead > e->length ? ahead - e->length : ahead);
                }
            }
        }
        P want{0, 0};
        float far = simd_distance(goal, w);
        if (far > .06f) want = (goal - w) / far * std::min(pace, far * 2.2f);
        // Keep a comfortable distance, passing on the left as Australians do.
        P push{0, 0};
        float slow = 1;
        auto avoid = [&](P o, P ov, float r) {
            P d = w - o;
            float l = simd_length(d);
            if (l > 2.4f || l < 1e-3f) return;
            if (l < r + .28f) push += d / l * (r + .28f - l) * 3.2f;
            float vw = simd_length(want);
            if (vw < .2f) return;
            P f = want / vw;
            float ahead = simd_dot(-d, f), across = simd_dot(-d, leftOf(f));
            if (ahead > 0 && fabsf(across) < r + .34f) {
                bool facing = simd_dot(ov, f) < -.2f;
                float side = facing ? 1.f : across > 0 ? -1.f : 1.f;
                push += leftOf(f) * side * (1 - ahead / 2.4f) * (facing ? .95f : .7f);
                if (!facing && ahead < .85f) slow = std::min(slow, std::max(.25f, simd_dot(ov, f) / vw));
            }
        };
        for (int i = -1; i <= 1; ++i)
            for (int j = -1; j <= 1; ++j) {
                auto it = cells.find(key(w.x + i * 4, w.y + j * 4));
                if (it != cells.end()) for (auto *o : it->second) if (o != &q && fabsf(o->p.y - q.p.y) < 1.5f) avoid(P{o->p.x, o->p.z}, o->v, .24f);
            }
        for (auto &o : others) avoid(o.p, o.v, o.radius);
        if (q.state == Person::Going || q.state == Person::Boarding) {
            want = want * slow + push;
            things.near(w, .7f, [&](const Obstacles::Wall &l, int) {
                if (q.p.y + .5f > l.high || q.p.y + 1.7f < l.low) return;
                P e = l.b - l.a, r = w - l.a;
                float u = std::clamp(simd_dot(r, e) / std::max(1e-5f, simd_length_squared(e)), 0.f, 1.f);
                P d = w - (l.a + e * u);
                float far_ = simd_length(d);
                if (far_ < .42f && far_ > 1e-3f) want += d / far_ * (.42f - far_) * 5;
            }, [&](const Obstacles::Post &l, int) { if (l.kind >= 0) avoid(l.at, P{0, 0}, l.radius + .08f); });
        } else want = push * .5f;
        dodge(q, w, want, dt);
        q.v += (want - q.v) * (1 - expf(-dt * 5));
        advance(q, dt, w, pace);
    }
    void dodge(Person &q, P w, P &want, float) {
        // Get out of the way of a car that is about to arrive, and fall over if it does.
        for (auto &h : traffic.hazards) {
            if (h.owner == -1 || !h.level(q.p.y)) continue;
            float speed = simd_length(h.v);
            P d = w - h.at;
            float l = simd_length(d);
            if (l > 28 || speed < 1.5f) continue;
            P f = h.v / speed;
            float ahead = simd_dot(d, f), across = simd_dot(d, leftOf(f));
            if (ahead > -h.length / 2 && ahead < h.length / 2 + speed * 1.3f && fabsf(across) < h.half + .75f) {
                want = leftOf(f) * (across > 0 ? 1.f : -1.f) * 4.4f;
                if (ahead < h.length / 2 + .1f && fabsf(across) < h.half + .1f && speed > 2.2f) {
                    q.state = Person::Fallen;
                    q.wait = 0;
                    q.leanTo = 1;
                    q.v = f * std::min(speed * .6f, 7.f);
                }
            }
        }
    }
    void advance(Person &q, float dt, P w, float) {
        w += q.v * dt;
        float speed = simd_length(q.v);
        auto h = floor.under(w.x, w.y, q.p.y, .45f);
        if (h.found && q.p.y - h.y < 1.6f) { q.p.x = w.x; q.p.z = w.y; q.p.y += (h.y - q.p.y) * std::min(1.f, dt * 14); }
        else q.v = P{0, 0};
        if (q.edge >= 0 && q.state != Person::Fallen) q.s = project(edges[size_t(q.edge)], P{q.p.x, q.p.z});
        // Turn the body, and blend standing, walking and running.
        float to = speed > .25f ? yawOf(q.v / speed) : q.state == Person::Going ? q.yaw : q.face;
        if (q.state != Person::Fallen) q.yaw += remainderf(to - q.yaw, 2 * pi) * (1 - expf(-dt * (speed > .25f ? 7.f : 3.5f)));
        q.moving += (std::clamp((speed - .12f) / .35f, 0.f, 1.f) - q.moving) * (1 - expf(-dt * 8));
        q.running += ((speed > 2.15f ? 1.f : 0.f) - q.running) * (1 - expf(-dt * 5));
        const auto &f = figures.figures[size_t(q.figure)];
        const auto &l = figures.loop(f.woman, q.running > .5f ? int(Figures::Run) : q.walk);
        q.stride += speed / std::max(.5f, l.speed * q.height) * l.rate * dt;
        q.idleAt += dt * 12;
        q.lean += (q.leanTo - q.lean) * (1 - expf(-dt * (q.leanTo > q.lean ? 7.f : 2.2f)));
    }
    bool next(Person &q) {
        const Edge &e = edges[size_t(q.edge)];
        int node = q.way > 0 ? e.b : e.a;
        const auto &list = at[size_t(node)];
        P d;
        on(e, q.way > 0 ? e.length : 0, 0, &d);
        d *= float(q.way);
        float total = 0;
        static thread_local std::vector<float> weight;
        weight.assign(list.size(), 0);
        for (size_t i = 0; i < list.size(); ++i) {
            if (list[i] == q.edge) continue;
            const Edge &o = edges[size_t(list[i])];
            P f;
            bool fwd = o.a == node;
            on(o, fwd ? 0 : o.length, 0, &f);
            f *= fwd ? 1.f : -1.f;
            float turn = simd_dot(d, f);
            float c = (busyNow(o) + .3f) * (turn > .6f ? 3.2f : turn > -.3f ? 1.f : .15f);
            if (o.gates) c *= .55f;
            if (o.a == o.b) c *= .2f;
            total += weight[i] = c;
        }
        if (total <= 0) {
            // A doorway or a dead end.
            if (list.size() <= 1) { q.stay = -1; q.way = -q.way; if (e.length < 4 || dice() < .8f) { q.bus = -1; return false; } }
            return true;
        }
        float t = dice() * total;
        for (size_t i = 0; i < list.size(); ++i)
            if (weight[i] > 0 && (t -= weight[i]) <= 0) {
                const Edge &o = edges[size_t(list[i])];
                bool fwd = o.a == node;
                q.edge = list[i];
                q.way = fwd ? 1 : -1;
                q.s = fwd ? 0 : o.length;
                // Keep left: the walker's left is the drawn left only when going the drawn way.
                float l = fwd ? o.left : o.right, r = fwd ? o.right : o.left, side = r > .5f || l > .5f ? l * dice.range(-.1f, .8f) - r * dice.range(0.f, .35f) : 0;
                q.lateral = std::clamp(fwd ? side : -side, -o.right, o.left);
                break;
            }
        return true;
    }
};
} // namespace street
