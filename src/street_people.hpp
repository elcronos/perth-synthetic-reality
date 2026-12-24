#pragma once
#include "street_avoid.hpp"
#include "street_transit.hpp"
#include "street_vehicles.hpp"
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
        Quat turn[joints];
        const V hip = mixture(f, a, fa, b, fb, mix, turn);
        V at[joints];
        write(f, turn, hip, at, out);
    }
    // Somebody on the way from the seat of a car to their feet. stand: from 0, seated, to 1, upright. drive: 1 with the
    // legs stretched out to the pedals and the hands at the wheel. lean: how far they bend forward, in radians. hip: the
    // height of their hips over the road, or below zero to stand on it. Returns where their feet are, seen from the hips.
    struct Limbs { float stand = 1, drive = 0, lean = 0, hip = -1; };
    V climb(const Figure &f, const Limbs &l, float idle, simd_float4 *out) const {
        Quat turn[joints];
        V at[joints];
        mixture(f, Sit, idle, Breathe, idle, l.stand, turn);
        const float seated = (1 - l.stand) * (1 - l.drive), d = l.drive;
        auto tip = [&](float a, std::initializer_list<int> which) {
            const Quat r{sinf(a / 2), 0, 0, cosf(a / 2)};
            for (int j : which) turn[j] = r * turn[j];
        };
        tip(.36f * d - l.lean, {1, 2, 3, 6, 7, 8, 9, 10, 11, 16, 17, 18, 19, 20, 21});
        tip(.16f * d - .55f * l.lean, {4});
        tip(.03f * d - .30f * l.lean, {5});
        tip(.50f * d, {7, 17});                          // upper arms
        tip(.82f * d, {8, 9, 10, 11, 18, 19, 20, 21});   // forearms and hands
        tip(.38f * d + .34f * seated, {12, 22});         // thighs
        tip(1.22f * d, {13, 23});                        // shins
        tip(.80f * d, {14, 15, 24, 25});                 // feet
        place(f, turn, V{0, 0, 0}, at);
        const V feet = (at[14] + at[24]) / 2;
        const float high = l.hip >= 0 ? l.hip : .105f - std::min(at[14].y, at[24].y);
        write(f, turn, V{0, high, 0}, at, out);
        return V{feet.x, high, feet.z};
    }

  private:
    // Turns of every joint in the figure's frame, and where its hips are.
    V mixture(const Figure &f, int a, float fa, int b, float fb, float mix, Quat *turn) const {
        const Loop &la = loop(f.woman, a), &lb = loop(f.woman, b);
        auto pair = [](const Loop &l, float t, int &i, int &k) { t = fmodf(t, float(l.count)); if (t < 0) t += l.count; i = std::min(l.count - 1, int(t)); k = (i + 1) % l.count; float u = t - i; i += l.first; k += l.first; return u; };
        int i0, i1, j0, j1;
        float u = pair(la, fa, i0, i1), w = pair(lb, fb, j0, j1);
        for (int j = 0; j < joints; ++j) {
            size_t k = size_t(j);
            Quat q = blend(turns[size_t(i0) * joints + k], turns[size_t(i1) * joints + k], u);
            if (mix > .001f) q = blend(q, blend(turns[size_t(j0) * joints + k], turns[size_t(j1) * joints + k], w), mix);
            turn[j] = q;
        }
        V hip = hips[size_t(i0)] * (1 - u) + hips[size_t(i1)] * u, other = hips[size_t(j0)] * (1 - w) + hips[size_t(j1)] * w;
        return (hip * (1 - mix) + other * mix) * (f.place[0].y / (f.woman ? .92f : .895f));
    }
    void place(const Figure &f, const Quat *turn, V hip, V *at) const {
        at[0] = hip;
        for (int j = 1; j < joints; ++j) { int p = parent[size_t(j)]; at[j] = at[p] + turn[p].turn(f.bind[p].back(f.place[j] - f.place[p])); }
    }
    void write(const Figure &f, const Quat *turn, V hip, V *at, simd_float4 *out) const {
        place(f, turn, hip, at);
        for (int j = 0; j < joints; ++j) {
            Quat q = turn[j] * Quat{-f.bind[j].x, -f.bind[j].y, -f.bind[j].z, f.bind[j].w};
            V x = q.turn(V{1, 0, 0}), y = q.turn(V{0, 1, 0}), z = q.turn(V{0, 0, 1}), t = at[j] - q.turn(f.place[j]);
            out[j * 3] = simd_float4{x.x, y.x, z.x, t.x};
            out[j * 3 + 1] = simd_float4{x.y, y.y, z.y, t.y};
            out[j * 3 + 2] = simd_float4{x.z, y.z, z.z, t.z};
        }
    }

    static Quat unit(Quat q) { float k = 1 / sqrtf(std::max(1e-9f, q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w)); return {q.x * k, q.y * k, q.z * k, q.w * k}; }
    static Quat blend(Quat a, Quat b, float t) {
        float s = a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w < 0 ? -t : t, k = 1 - t;
        return unit({a.x * k + b.x * s, a.y * k + b.y * s, a.z * k + b.z * s, a.w * k + b.w * s});
    }
};

struct Body2 { simd_float4 place, look, was; }; // feet and heading; figure, first joint row, lean, random number; last frame's feet

struct Person {
    int id = 0, figure = 0;
    // Joining: on the way to a place at a bus stop. Boarding and Leaving: getting on and off. Aboard: standing in the bus
    // that the player rides.
    enum State { Going, AtKerb, Standing, Boarding, Fallen, Joining, Leaving, Aboard } state = Going;
    int edge = -1, way = 1;            // direction along the edge
    float s = 0, lateral = 0, pace = 1.35f;
    V p{0, 0, 0};
    P v{0, 0};
    float yaw = 0, face = 0;           // heading, and where a standing person looks
    float toward = 0;                  // the heading of the way ahead
    float stride = 0, idleAt = 0, moving = 0, running = 0; // clip clocks and blends
    int idle = Figures::Breathe, walk = Figures::Walk;
    float height = 1, wait = 0, lean = 0, leanTo = 0, seed = 0, stay = 0;
    simd_float4 drawn{0, 0, 0, 1e3f};  // where the last frame showed them
    int gate = -1;                     // crossing being used, as an index of gates
    int stop = -1, bus = 0;            // waiting at a bus stop, or walking to a bus. Below zero: gone
    int place = 0;                     // how many get on before them
    bool inside = false;               // on the step of a bus or behind it
    float berth = 0;                   // metres along the bus to where they go in it, or come from
    bool leaves = false;               // goes for good as soon as nobody is looking
    bool exposed = false;              // on the road while traffic may come
    P home{0, 0}, wish{0, 0};          // where they stood before they stepped aside, and the velocity that would suit them
    float bend = 0, bendTo = 0;        // how far to the left of their way they walk to get round something, in radians
    float stuck = 0, startled = 0;     // seconds that they could not get on, and that a bump occupies them
    int tries = 0;                     // ways round that they have tried since
    P sway{0, 0}, swaying{0, 0};       // how far a push tilts them, in radians, and how fast that changes
    bool climbs = false;               // between the seat of a car and the street, with these limbs
    Figures::Limbs limbs;

    // Find their balance again.
    void balance(float dt) {
        for (float left = std::min(dt, .1f); left > 1e-5f; left -= 1 / 60.f) {
            const float t = std::min(left, 1 / 60.f);
            swaying -= (sway * 70.f + swaying * 7.5f) * t;
            sway = Course::limit(sway + swaying * t, .19f);
        }
    }
};

// People on the mapped footpaths: numbers follow place and hour, and everybody waits for the walk signal.
class Crowd {
  public:
    struct Edge { int a, b, first, count, kind; bool raised; int gate, gates; float length, left, right, day, night; int free = -1; int on = 0; }; // free: 1 when no wall stands in the way, on: people there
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
    struct Other { P p, v, wish; float y; }; // the player on foot
    std::vector<Other> others;
    // The picture that is being shown. Nobody appears or vanishes in it.
    struct { V at{0, 0, 0}, ahead{0, 0, -1}; float edge = 1, far = 0; } eye;
    void lookFrom(V at, V ahead, float fov, float shape) { // the width of the view in degrees, and its height as a share of that
        const float wide = tanf(fov * pi / 360), half = atanf(wide * sqrtf(1 + shape * shape)) + .16f;
        eye = {at, ahead, cosf(std::min(half, 3.f)), 85 / std::max(.05f, wide * shape)}; // farther off they are ten points tall
    }
    bool seen(V p) const {
        if (simd_distance_squared(P{p.x, p.z}, viewer) < 14 * 14 && fabsf(p.y - eye.at.y) < 30) return true;
        if (eye.far <= 0) return traffic.sees(P{p.x, p.z}); // nothing has been drawn yet
        const V d = p + V{0, 1, 0} - eye.at;
        const float l = simd_length(d);
        if (l < 6) return true;
        if (l > eye.far || simd_dot(d, eye.ahead) < eye.edge * l) return false;
        const V side = simd_normalize(V{d.z, 0, -d.x} + V{1e-6f, 0, 0}) * .4f; // nor may a shoulder show past a corner
        for (float x : {0.f, 1.f, -1.f})
            for (float h : {1.65f, 1.05f, .35f}) if (things.open(eye.at, p + side * x + V{0, h, 0})) return true;
        return false;
    }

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
        for (size_t i = 0; i < net.links.size(); ++i)
            for (int k = net.links[i].first; k + 1 < net.links[i].first + net.links[i].count; ++k) {
                const V a = net.points[size_t(k)], b = net.points[size_t(k + 1)];
                for (int x = int(floorf((std::min(a.x, b.x) - 9) / 40)); x <= int(floorf((std::max(a.x, b.x) + 9) / 40)); ++x)
                    for (int z = int(floorf((std::min(a.z, b.z) - 9) / 40)); z <= int(floorf((std::max(a.z, b.z) + 9) / 40)); ++z) {
                        auto &c = streets[x * 4099 + z];
                        if (c.empty() || c.back() != int(i)) c.push_back(int(i));
                    }
            }
    }
    void clear() { people.clear(); turns.clear(); ringAt = P{1e9f, 0}; }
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
        for (auto &q : people) if (!q->inside) cells[key(q->p.x, q->p.z)].push_back(q.get());
        solids();
        queues(dt);
        ++beat;
        for (auto &q : people) think(*q, dt);
        touch(dt);
    }
    // Everybody whom somebody at a place could reach.
    void near(V at, float far, std::vector<Bystander> &out) const {
        out.clear();
        for (auto &q : people)
            if (q->state != Person::Fallen && !q->inside && fabsf(q->p.y - at.y) < 1.6f && simd_distance_squared(P{q->p.x, q->p.z}, P{at.x, at.z}) < far * far)
                out.push_back({P{q->p.x, q->p.z}, q->v, q->p.y, q->id});
    }
    // The player has run into somebody. n points from the player to them; into is how fast, in metres a second.
    void bump(int id, P n, float into) {
        for (auto &q : people) {
            if (q->id != id) continue;
            if (into > 3.6f) { // off their feet
                q->state = Person::Fallen;
                q->wait = 0;
                q->leanTo = 1;
                q->v = n * std::min(into * .6f, 4.f);
                return;
            }
            q->v += n * std::min(into * .55f, 1.7f);
            q->swaying += n * std::min(into, 2.4f) * 1.25f;
            if (into > .55f) { q->startled = 1.1f + .5f * q->seed; q->face = yawOf(-n); }
        }
    }
    // The way round people for the player: a nudge to one side in good time, never more than that.
    P guide(P w, float y, P v, P go) {
        const float pace = simd_length(go);
        if (pace < .3f) return go;
        const P f = go / pace, side = leftOf(f);
        watch(w, y, f, nullptr, false);
        if (++beat % 4 == 0) playerBend = scout(w, y, f, pace, playerBend, 3, false);
        const P q = clear(w, y, v, turned(f, playerBend) * pace, pace, 2.4f, .05f, nullptr, false);
        return f * std::clamp(simd_dot(q, f), .55f * pace, pace) + side * std::clamp(simd_dot(q, side), -.45f * pace, .45f * pace);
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
    // In the frame of a bus its doors are on the left, at x -1.25, and the aisle runs along x 0.
    struct Doors { float front, middle; }; // the middle of each
    static Doors doorsOf(const Agent &a) {
        static const build::BusPlan plans[] = {build::busPlan(0), build::busPlan(1)};
        const auto &d = plans[a.type != BusClass].doors;
        return {(d[0][0] + d[0][1]) / 2, (d[1][0] + d[1][1]) / 2};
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
    float thin = 0, playerBend = 0;
    unsigned beat = 0;
    double clock = 0;
    int serial = 0;
    P ringAt{1e9f, 0}, before{1e9f, 0};
    float ringHour = -1, expected = 0;
    std::vector<std::pair<int, float>> ring;
    std::unordered_map<int, std::vector<Person *>> cells;

    static float at24(const float *t, float h) { int i = int(h) % 24; float u = h - floorf(h); return t[i] * (1 - u) + t[(i + 1) % 24] * u; }
    static float sq(float x) { return x * x; }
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
            if (simd_distance(mid, viewer) > reach + e.length / 2 || !walkable(int(i))) continue;
            float n = busyNow(e) / 60 / 1.35f * e.length;
            expected += n;
            ring.push_back({int(i), n});
        }
    }
    // Whether vehicles drive over a place.
    std::unordered_map<int, std::vector<int>> streets; // links by cells of 40 m
    bool inLane(P w, float y) const {
        const auto &net = traffic.net;
        auto it = streets.find(int(floorf(w.x / 40)) * 4099 + int(floorf(w.y / 40)));
        if (it == streets.end()) return false;
        for (int i : it->second) {
            const auto &l = net.links[size_t(i)];
            for (int k = l.first; k + 1 < l.first + l.count; ++k) {
                const V p = net.points[size_t(k)], q = net.points[size_t(k + 1)];
                const P a{p.x, p.z}, d = P{q.x, q.z} - a;
                const float size = std::max(1e-3f, simd_length(d)), along = simd_dot(w - a, d) / size;
                if (along < 0 || along > size || fabsf(p.y + (q.y - p.y) * along / size - y) > 2) continue;
                const float side = simd_dot(w - a, leftOf(d / size));
                for (int n = 0; n < std::max(1, l.lanes); ++n) if (fabsf(side - net.laneOffset(l, n)) < 1.15f) return true;
            }
        }
        return false;
    }
    // Whether a path of the map can be walked in the model: no wall stands across it, and it does not run along a lane or
    // end in one.
    bool walkable(int k) {
        Edge &e = edges[size_t(k)];
        if (e.free < 0) {
            e.free = 1;
            float run = 0;
            for (float s = 0; s < e.length && e.free; s += 1) {
                const P a = on(e, s, 0), b = on(e, std::min(e.length, s + 1), 0);
                const float l = simd_distance(a, b), y = level(a, e.raised);
                if (l > .05f && things.ray(a, (b - a) / l, l, y + 1) < l - 1e-3f) e.free = 0;
                bool crosses = false;
                for (int g = e.gate; g < e.gate + e.gates; ++g) crosses |= s > gates[size_t(g)].from - 1 && s < gates[size_t(g)].to + 1;
                run = !crosses && !e.raised && inLane(a, y) ? run + 1 : 0;
                if (run > 2.5f) e.free = 0;
            }
            for (int end : {0, 1})
                if (at[size_t(end ? e.b : e.a)].size() < 2 && !e.raised) { const P w = on(e, end ? e.length : 0, 0); if (inLane(w, level(w, false))) e.free = 0; }
        }
        return e.free;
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
        for (auto &r : ring) edges[size_t(r.first)].on = 0;
        for (auto &q : people) if (q->stop < 0 && !q->inside) { ++now; if (q->edge >= 0) ++edges[size_t(q->edge)].on; }
        if (ring.empty() || expected <= 0) return;
        for (int k = 0; k < most && now < int(want); ++k) {
            float t = dice() * expected;
            Edge *e = nullptr;
            int id = 0, most_ = 0;
            for (auto &r : ring) if ((t -= r.second) <= 0) { id = r.first; e = &edges[size_t(id)]; most_ = 2 + int(1.6f * r.second); break; }
            if (!e || (hidden && e->on >= most_)) continue; // no crowds round the corner
            float s = dice() * e->length, side = -e->right + dice() * (e->left + e->right);
            bool inRoad = false;
            for (int g = e->gate; g < e->gate + e->gates; ++g) inRoad |= s > gates[size_t(g)].from - 1 && s < gates[size_t(g)].to + 1;
            if (inRoad) continue;
            P d, w = on(*e, s, side, &d);
            float far = simd_distance(w, viewer);
            if (far > reach || far < 2.5f || taken(w, .8f) || (hidden && seen(V{w.x, level(w, e->raised), w.y}))) continue;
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
            ++e->on;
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
            const float d = simd_distance(P{q->p.x, q->p.z}, viewer);
            return q->bus < 0 || d > reach * 2 || ((d > reach + 30 || q->leaves) && !q->inside && !seen(q->p));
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
            for (auto &q : people) now += q->stop == int(i) && (q->state == Person::Standing || q->state == Person::Joining);
            // More people the busier the hour, and only while buses are due.
            uint32_t h = mix32(uint32_t(i) * 77 + uint32_t(hour * 4));
            float busy = dayShare(hour, weekend);
            int want = int((float(h % 100) / 100) * 7.5f * busy + .35f);
            if (now >= want || int(people.size()) > limit + 40) continue;
            if (now == 0 && transit.departures(int(i), 1, 2400).empty()) continue;
            P side = leftOf(o.dir), spot = k + side * dice.range(1.f, 2.7f) + o.dir * dice.range(-4.5f, 5.5f);
            bool close = taken(spot, .7f);
            things.near(spot, .6f, [&](const Obstacles::Wall &w, int) { P e = w.b - w.a; float u = std::clamp(simd_dot(spot - w.a, e) / std::max(1e-5f, simd_length_squared(e)), 0.f, 1.f); close |= simd_distance(spot, w.a + e * u) < .4f; }, [&](const Obstacles::Post &q, int) { close |= simd_distance(q.at, spot) < q.radius + .3f; });
            if (close) continue;
            const float r = dice();
            const int idle = r < .38f ? Figures::Text_ : r < .62f ? Figures::Waiting : r < .8f ? Figures::LookAround : Figures::Breathe;
            const float face = yawOf(simd_normalize(-side * dice.range(.5f, 1.f) - o.dir * dice.range(-.4f, 1.1f)));
            if (!first && seen(V{spot.x, level(spot, false), spot.y})) { // somebody who comes along the street stops here
                for (auto &q : people) {
                    if (q->state != Person::Going || q->edge < 0 || q->gate >= 0 || q->running > .1f || q->pace > 2 || q->leaves || q->startled > 0) continue;
                    const float far = simd_distance(P{q->p.x, q->p.z}, spot);
                    if (far > 15 || far < 1 || dice() < .5f || !things.open(q->p + V{0, .9f, 0}, V{spot.x, q->p.y + .9f, spot.y})) continue;
                    bool road = false; // from the other side of the street they would have to cross it
                    for (float t = 0; t < 1; t += .8f / far) road |= inLane(P{q->p.x, q->p.z} + (spot - P{q->p.x, q->p.z}) * t, q->p.y);
                    if (road) continue;
                    q->state = Person::Joining; q->stop = int(i); q->home = spot; q->face = face; q->idle = idle; q->bend = q->bendTo = 0;
                    break;
                }
                continue;
            }
            Person *q = make(spot, yawOf(-side), false);
            q->figure = figureFor(nullptr, spot);
            q->stop = int(i);
            q->state = Person::Standing;
            q->stay = 1e6f;
            q->moving = 0;
            q->face = q->yaw = face;
            q->idle = idle;
        }
        for (auto &r : transit.runs) {
            auto &run = r.second;
            if (!run.open || run.door < .8f || run.served) continue;
            run.served = true;
            Agent *a = traffic.find(r.first);
            int stop = transit.nextStop(run);
            if (!a || stop < 0) continue;
            const auto &o = transit.stops[size_t(stop)];
            const P kerb{o.kerb.x, o.kerb.z};
            const Doors d = doorsOf(*a);
            // Those waiting go to the front door, one after another. At the end of the route everybody gets off.
            const bool last = transit.last(run), mine = r.first == transit.ridden;
            for (auto &q : people)
                if (!last && q->stop == stop && (q->state == Person::Standing || q->state == Person::Joining) && simd_distance(P{q->p.x, q->p.z}, kerb) < 14 && dice() < .8f) {
                    if (q->home.x == 0) q->home = P{q->p.x, q->p.z};
                    q->state = Person::Boarding; q->bus = r.first; q->wait = 0; q->place = 99;
                    q->berth = d.front + (mine ? 2.2f + .7f * float(dice.below(6)) : 4.5f);
                }
            // A few get off at the middle door and walk on.
            if (mine) {
                for (auto &q : people) if (q->state == Person::Aboard && q->bus == r.first && (last || dice() < .35f)) { q->state = Person::Leaving; q->wait = -dice.range(.2f, 2.5f); q->edge = closest(kerb, 12); }
                continue;
            }
            const int edge = closest(kerb, 12);
            if (edge < 0 || simd_distance(kerb, viewer) > reach) continue;
            for (int k = 0, off = last ? 3 + dice.below(5) : dice.below(4); k < off; ++k) {
                // They come along the aisle from where the doors do not show them.
                float from = 0;
                for (float way : {k % 2 ? -1.f : 1.f, k % 2 ? 1.f : -1.f}) {
                    const float z = d.middle + way * (1.9f + .62f * float(k / 2 + k % 2));
                    if (from == 0 && !inSight(*a, &run, a->body.world(V{0, build::busFloor, z}))) from = z;
                }
                if (from == 0) break;
                const V at_ = a->body.world(V{0, build::busFloor, from});
                Person *q = make(P{at_.x, at_.z}, a->body.q.yaw(), false);
                q->p = at_;
                q->figure = figureFor(&edges[size_t(edge)], P{at_.x, at_.z});
                q->edge = edge;
                q->state = Person::Leaving; q->bus = r.first; q->inside = true; q->berth = from; q->moving = 0;
                q->wait = -.2f - 1.5f * float(k);
            }
        }
    }
    // Getting on and off ---------------------------------------------------------------------------------
    // Whether somebody inside a bus can be seen through a door that is open. The windows of a bus show a picture of their own.
    bool inSight(const Agent &a, const Transit::Run *r, V p) const {
        if (a.id == transit.ridden) return true;
        if (!r || r->door < .03f) return false;
        const V from = eye.far > 0 ? eye.at : V{viewer.x, p.y + 1, viewer.y};
        const V e = a.body.local(from), q = a.body.local(p);
        if (e.x > -1.25f) return false;
        const Doors d = doorsOf(a);
        for (float h : {.2f, 1.f, 1.7f}) {
            const float t = (-1.25f - e.x) / std::max(1e-3f, q.x - e.x), y = e.y + (q.y + h - e.y) * t, z = e.z + (q.z - e.z) * t;
            if (y > .3f && y < 2.5f && (fabsf(z - d.front) < .95f || fabsf(z - d.middle) < .95f)) return true;
        }
        return false;
    }
    // Whose turn it is to get on. The nearest goes first, the others close up behind in a loose half circle.
    struct Turn { int who = 0; float since = 0; };
    std::map<int, Turn> turns;
    void queues(float dt) {
        static thread_local std::map<int, std::vector<std::pair<float, Person *>>> lines;
        lines.clear();
        for (auto &q : people) if (q->state == Person::Boarding) lines[q->bus];
        std::erase_if(turns, [&](const auto &t) { return !lines.count(t.first); });
        for (auto &l : lines) {
            Agent *a = traffic.find(l.first);
            if (!a) continue;
            const float z = doorsOf(*a).front;
            const V at_ = a->body.world(V{-2.f, 0, z});
            auto &t = turns[l.first];
            bool free = true; // the step
            for (auto &q : people) {
                if (q->state != Person::Boarding || q->bus != l.first) continue;
                if (!q->inside) l.second.push_back({simd_distance(P{q->p.x, q->p.z}, P{at_.x, at_.z}), q.get()});
                else free &= a->body.local(q->p).x > -.85f;
            }
            std::sort(l.second.begin(), l.second.end());
            t.since += dt;
            const bool there = std::any_of(l.second.begin(), l.second.end(), [&](auto &q) { return q.second->id == t.who; });
            if (free && !l.second.empty() && (!there || t.since > 5)) { t.who = l.second[t.since > 5 && there && l.second.size() > 1 && l.second[0].second->id == t.who].second->id; t.since = 0; }
            int k = 0;
            for (auto &q : l.second) q.second->place = q.second->id == t.who ? 0 : ++k;
        }
    }
    // On the step and in the aisle there is nobody to go round.
    void tread(Person &q, const Agent &a, V to, float pace, float dt) {
        const V t = a.body.world(to);
        P w{q.p.x, q.p.z}, want = P{t.x, t.z} - w;
        const float far = simd_length(want);
        want = far > .02f ? want / far * std::min(pace, far * 3) : P{0, 0};
        q.v += Course::limit(want - q.v, 7 * dt);
        w += q.v * dt;
        const float x = a.body.local(V{w.x, q.p.y, w.y}).x, road = a.body.origin().y, high = road + build::busFloor;
        const auto h = floor.under(w.x, w.y, road + 1, .3f);
        const float low = h.found ? h.y : road;
        q.p = V{w.x, low + (high - low) * smooth01((x + 1.68f) / .46f), w.y};
        gait(q, dt);
    }
    // Both return true when they have moved the person themselves.
    bool board(Person &q, P w, P &goal, float &pace, float dt) {
        Agent *a = traffic.find(q.bus);
        auto *r = a ? transit.runOf(q.bus) : nullptr;
        if (!r || (!q.inside && !r->open)) { // too late: back to where they waited
            if (q.inside) q.bus = -1;
            else { q.bus = 0; q.state = Person::Joining; if (q.home.x == 0) q.home = w; }
            return true;
        }
        r->busy = std::max(r->busy, .25f);
        const float z = doorsOf(*a).front;
        const V l = a->body.local(q.p);
        if (!q.inside && q.place == 0 && r->door > .95f && l.x > -2.5f && fabsf(l.z - z) < .24f) q.inside = true;
        if (q.inside) {
            tread(q, *a, l.x < -.40f ? V{-.05f, 0, z} : V{0, 0, q.berth}, 1.15f, dt);
            if (q.bus == transit.ridden) { if (l.x > -.4f && fabsf(l.z - q.berth) < .15f) q.state = Person::Aboard; }
            else if (l.x > -.9f && (l.z > q.berth - .2f || !inSight(*a, r, q.p))) q.bus = -1;
            return true;
        }
        const V door = a->body.world(V{-2.05f, 0, z});
        const P to{door.x, door.z}, out = w - to;
        const float far = simd_length(out), room = q.place == 0 ? 0 : .45f + .52f * float(q.place);
        q.face = yawOf(-out / std::max(far, .05f));
        if (q.place == 0) { goal = to; return false; }
        // Not across the front of the door, but from either side of it.
        const P off = heading(a->body.q.yaw()), left = leftOf(off);
        float turn = atan2f(simd_dot(out, off), simd_dot(out, left));
        turn = std::clamp(turn, -1.25f, 1.25f);
        goal = far > room ? to + (left * cosf(turn) + off * sinf(turn)) * room : w;
        pace = std::min(pace, 1.3f);
        return false;
    }
    bool alight(Person &q, float dt) {
        Agent *a = traffic.find(q.bus);
        auto *r = a ? transit.runOf(q.bus) : nullptr;
        if (!r || q.edge < 0) { q.bus = -1; return true; }
        const float z = doorsOf(*a).middle;
        const V l = a->body.local(q.p);
        if (l.x > -1.3f && !r->open) { // carried on to the next stop
            if (q.bus == transit.ridden) q.state = Person::Aboard;
            else q.bus = -1;
            return true;
        }
        if (r->open) r->busy = std::max(r->busy, .25f);
        q.inside = true;
        const V kerb = a->body.world(V{-2.1f, 0, z});
        const bool waits = q.wait < 0 || r->door < .95f || (l.x > -.5f && fabsf(l.z - z) < .4f && taken(P{kerb.x, kerb.z}, .62f));
        tread(q, *a, waits ? V{0, 0, l.z} : l.x > -.35f && fabsf(l.z - z) > .20f ? V{-.02f, 0, z} : V{-2.5f, 0, z}, 1.15f, dt);
        if (l.x < -2.1f) { // on the footpath
            q.inside = false; q.bus = 0; q.stop = -1; q.state = Person::Going; q.wait = 0;
            const Edge &e = edges[size_t(q.edge)];
            q.s = project(e, P{q.p.x, q.p.z});
            P d;
            const P on_ = on(e, q.s, 0, &d);
            q.lateral = std::clamp(simd_dot(P{q.p.x, q.p.z} - on_, leftOf(d)), -e.right, e.left);
            q.way = dice() < .5f ? 1 : -1;
        }
        return true;
    }
    bool taken(P w, float apart) const {
        for (auto &q : people) if (simd_distance_squared(P{q->p.x, q->p.z}, w) < apart * apart) return true;
        return false;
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
    // Whether a vehicle that is not going to stop reaches a crossing within some seconds, along its lane and round the bends.
    bool reached(const Agent &a, P from, P to, float within) const {
        const float half = a.machine().length / 2, far = a.v * within + half + 1, near = simd_distance(P{a.body.p.x, a.body.p.z}, (from + to) / 2) - simd_distance(from, to) / 2;
        if (far < near) return false;
        const P e = to - from;
        for (float d = std::max(0.f, near - 6); d < far; d += 1.5f) {
            const auto there = traffic.ahead(a, d);
            const P w = P{there.at.x, there.at.z} - from;
            if (simd_distance(w, e * std::clamp(simd_dot(w, e) / std::max(.01f, simd_length_squared(e)), 0.f, 1.f)) < 1.7f) return true;
        }
        return false;
    }
    bool mayCross(const Gate &g, P from, P to, const Person &q) const {
        const auto &net = traffic.net;
        if (g.signal) {
            for (int c : g.crossings) {
                const auto &x = net.crossings[size_t(c)];
                if (x.signal >= 0 && traffic.signals.at(x.signal, x.approach, Signals::Walk) > .5f) return false;
            }
            // Let whoever comes through at the last moment go by.
            if (from.x != to.x || from.y != to.y)
                for (auto &a : traffic.agents)
                    if (a->v > 3 && a->a > -1.5f && fabsf(a->body.p.y - q.p.y) < 4 && simd_distance_squared(P{a->body.p.x, a->body.p.z}, from) < 50 * 50 && reached(*a, from, to, 2.8f)) return false;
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
            const float gap = simd_distance(at_, mid), half = a->machine().length / 2;
            if (gap > 75) continue;
            if (a->wrecked || a->v < .7f) { if (gap < half + 1.2f) return false; }
            else if (reached(*a, from, to, need)) return false;
            // Whoever has let people cross for a while may go first.
            if (a->blocked > 6 && q.wait < 14 && gap < half + 9 && simd_dot(mid - at_, heading(a->yaw)) > 0) return false;
        }
        for (auto &h : traffic.hazards) if (h.owner == 0 && h.level(q.p.y) && coming(h.at, h.v, h.length / 2)) return false;
        return true;
    }
    void think(Person &q, float dt) {
        P w{q.p.x, q.p.z}, goal = w;
        float pace = q.pace;
        q.wait += dt;
        if (q.state == Person::Aboard) { // they ride along
            const Agent *a = traffic.find(q.bus);
            if (!a) { q.bus = -1; return; }
            q.p = a->body.world(V{0, build::busFloor, q.berth});
            q.v = P{a->body.v.x, a->body.v.z};
            q.yaw = q.face = a->body.q.yaw();
            q.moving *= expf(-dt * 8);
            q.lean = -1; // tells the shader that this one is in a bus
            q.idleAt += dt * 12;
            return;
        }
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
            if (board(q, w, goal, pace, dt)) return;
        } else if (q.state == Person::Leaving) {
            alight(q, dt);
            return;
        } else if (q.state == Person::Joining) {
            goal = q.home;
            if (simd_distance(w, goal) < .3f || q.stuck > 5) { q.state = Person::Standing; q.stay = 1e6f; q.stuck = 0; }
        } else if (q.edge >= 0) {
            const Edge *e = &edges[size_t(q.edge)];
            if (q.way > 0 ? q.s >= e->length - .35f : q.s <= .35f) { if (!next(q)) return; e = &edges[size_t(q.edge)]; }
            // Wait at the kerb until it is our turn.
            bool hold = false;
            q.gate = -1;
            q.exposed = false;
            for (int g = e->gate; g < e->gate + e->gates; ++g) {
                const Gate &x = gates[size_t(g)];
                float enter = q.way > 0 ? x.from - q.s : q.s - x.to; // distance to the kerb ahead
                bool on_ = q.s > x.from - .1f && q.s < x.to + .1f;
                if (on_) {
                    q.gate = g;
                    for (int c : x.crossings) ++traffic.walkers[size_t(c)];
                    // Hurry when the figure starts flashing.
                    pace = std::max(pace, 1.45f);
                    const bool late = x.signal && !mayCross(x, w, w, q);
                    if (late) pace = std::max(pace, 2.0f);
                    q.exposed = late || !x.signal;
                } else if (enter >= 0 && enter < 1.1f + .5f * pace) {
                    P a = on(*e, q.way > 0 ? x.from : x.to, 0), b = on(*e, q.way > 0 ? x.to : x.from, 0);
                    if (enter < 1.5f && !mayCross(x, a, b, q)) hold = true;
                }
            }
            if (q.gate >= 0) hold = false; // off this road first, and wait for the next one on the island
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
        const bool walks = q.state == Person::Going || q.state == Person::Boarding || q.state == Person::Joining;
        if (walks) {
            // Whoever cannot get on for a while comes closer to others, then tries the other side, and at last turns back.
            const bool held = simd_length(want) > .5f && simd_length(q.v) < .25f && q.startled <= 0;
            q.stuck = held ? q.stuck + dt : std::max(0.f, q.stuck - 2 * dt);
            const float ease = std::clamp((q.stuck - 1.2f) / 2, 0.f, 1.f);
            if (q.stuck == 0) q.tries = 0;
            if (q.stuck > 7 && q.edge >= 0 && q.state == Person::Going) {
                const Edge &e = edges[size_t(q.edge)];
                if (++q.tries > 1) q.way = -q.way, q.tries = 0;
                else q.lateral = -e.right + dice() * (e.left + e.right);
                q.stuck = 3;
            }
            const bool boards = q.state == Person::Boarding;
            q.wish = want;
            if (far > .2f) q.toward = yawOf((goal - w) / far);
            const float size = simd_length(want);
            watch(w, q.p.y, size > .3f ? want / size : heading(q.yaw), &q, false);
            if (size > .3f && !boards) {
                if ((beat + unsigned(q.id)) % 7 == 0) q.bendTo = scout(w, q.p.y, want / size, size, q.bendTo, 4.4f, q.stuck > 1.2f);
                q.bend += (q.bendTo - q.bend) * (1 - expf(-dt * (q.stuck > 1.2f ? 6.f : 2.2f)));
                want = turned(want, q.bend);
            } else q.bend = q.bendTo = 0;
            want = clear(w, q.p.y, q.v, want, std::max(pace * 1.15f, 1.f), (boards ? 1.4f : 4.4f) - 2.8f * ease * !boards, boards ? 0 : .30f * (1 - ease), &q, false);
        } else {
            // Out of the way of somebody who comes too close, and back again.
            if (q.moving < .3f && q.home.x == 0) q.home = w;
            const P back = q.home.x != 0 ? q.home - w : P{0, 0};
            const float off = simd_length(back);
            q.wish = P{0, 0};
            watch(w, q.p.y, heading(q.yaw), &q, true);
            want = clear(w, q.p.y, q.v, off > .15f ? back / off * std::min(.8f, off * 1.4f) : P{0, 0}, 1.3f, 1.1f, .02f, &q, true);
            if (simd_length(want) < .12f) want = P{0, 0};
        }
        if (q.state == Person::Going) q.home = P{0, 0};
        if (q.startled > 0) { q.startled -= dt; want *= .15f; }
        dodge(q, w, want, dt);
        q.v += Course::limit((want - q.v) * (1 - expf(-dt * 7)), (simd_length(want) > 3 || q.state == Person::Boarding ? 7.f : 3.2f) * dt);
        advance(q, dt, w, pace);
    }
    // Who is about, as somebody sees them who looks along `face`: nobody makes room for those behind.
    struct Near { P gap, v; float far; bool shares; };
    std::vector<Near> about;
    int crush = 0; // how many are close by
    void watch(P w, float y, P face, const Person *me, bool stands) {
        about.clear();
        crush = 0;
        auto see = [&](P at, float high, P their, P facing, bool minds) {
            const P d = at - w;
            const float l = simd_length(d);
            if (l > 11 || l < 1e-3f || fabsf(high - y) > 1.5f) return;
            crush += l < 3.2f;
            if (simd_dot(d, face) < -.25f * l && l > .75f) return;
            if (stands && simd_length_squared(their) < .09f) return;
            about.push_back({d, their, l, minds && simd_dot(d, facing) < .25f * l});
        };
        // Those who stand make room for somebody who wants to come past, even if that one has had to stop.
        for (int i = -3; i <= 3; ++i)
            for (int j = -3; j <= 3; ++j)
                if (auto it = cells.find(key(w.x + float(i) * 4, w.y + float(j) * 4)); it != cells.end())
                    for (auto *o : it->second)
                        if (o != me && o->bus >= 0) see(P{o->p.x, o->p.z}, o->p.y, stands ? o->wish : o->v, heading(o->yaw), o->state == Person::Going && o->startled <= 0);
        if (me) for (auto &o : others) see(o.p, o.y, stands ? o.wish : o.v, P{0, 0}, false);
        const size_t n = std::min<size_t>(about.size(), 10);
        std::partial_sort(about.begin(), about.begin() + long(n), about.end(), [](const Near &a, const Near &b) { return a.far < b.far; });
        about.resize(n);
    }
    static P turned(P v, float a) { const float c = cosf(a), s = sinf(a); return P{v.x * c + v.y * s, v.y * c - v.x * s}; } // to the left
    // How far to the left or right of `f` they should head to get round what stands or comes in the way: the smallest
    // turn that leaves them the longest time before they would touch anything.
    // Nobody turns aside sharply while a small turn or a slower step will do, unless they are pressed.
    float scout(P w, float y, P f, float pace, float now, float horizon, bool pressed) {
        static thread_local std::vector<Obstacles::Wall> walls;
        static thread_local std::vector<P> posts; static thread_local std::vector<float> sizes;
        walls.clear(); posts.clear(); sizes.clear();
        const float reach_ = pace * horizon;
        things.near(w + f * (reach_ * .45f), reach_ * .62f, [&](const Obstacles::Wall &l, int) { if (y + .5f < l.high && y + 1.7f > l.low) walls.push_back(l); },
                    [&](const Obstacles::Post &l, int) { if (l.kind >= 0 && y + .5f < l.high && y + 1.7f > l.low) { posts.push_back(l.at - w); sizes.push_back(l.radius); } });
        for (auto &b : boxes) {
            if (simd_length_squared(b.v) > .5f || fabsf(b.y - y) > 2.5f || simd_distance_squared(b.at, w) > sq(reach_ + b.length / 2)) continue;
            const P f_ = b.f * (b.length / 2), l = leftOf(b.f) * b.half, c[] = {b.at + f_ + l, b.at + f_ - l, b.at - f_ - l, b.at - f_ + l};
            for (int k = 0; k < 4; ++k) walls.push_back({c[k], c[(k + 1) % 4], b.y - 1, b.y + 2});
        }
        // Seconds until somebody of this size at `gap` would be touched, both keeping their velocity.
        auto meets = [&](P gap, P u, float apart) {
            const float a = simd_length_squared(u), b = simd_dot(gap, u), c = simd_length_squared(gap) - apart * apart;
            if (c <= 0) return b > 0 ? 0.f : horizon; // too close already: anywhere but towards them
            const float q = b * b - a * c;
            return b <= 0 || q <= 0 ? horizon : std::min(horizon, (b - sqrtf(q)) / a);
        };
        static constexpr float ways[] = {0, .17f, -.17f, .35f, -.35f, .56f, -.56f, .80f, -.80f, 1.08f, -1.08f, 1.4f, -1.4f};
        float best = 1e9f, out = 0;
        for (float a : ways) {
            const P d = turned(f, a), v = d * pace;
            float cost = fabsf(a) * .62f + fabsf(a - now) * .30f - (a > 0 ? .02f : 0) + (pressed ? 0 : 1.8f * std::max(0.f, fabsf(a) - .36f));
            if (cost >= best) continue;
            float time = horizon;
            for (auto &o : about) time = std::min(time, meets(o.gap, v - o.v, 2 * bodyRadius + .10f));
            for (size_t k = 0; k < posts.size(); ++k) time = std::min(time, meets(posts[k], v, sizes[k] + bodyRadius + .06f));
            for (auto &l : walls) {
                // The first place on the way that is nearer to the wall than half a body.
                const P e = l.b - l.a;
                const float size = std::max(1e-5f, simd_length_squared(e));
                float was = 1e9f;
                for (float s = 0; s < time * pace; s += .22f) {
                    const P at_ = w + d * s;
                    const float far = simd_distance(at_, l.a + e * std::clamp(simd_dot(at_ - l.a, e) / size, 0.f, 1.f));
                    if (far < .27f && far < was - .01f) { time = s / pace; break; }
                    was = far;
                    s += std::max(0.f, far - .5f);
                }
            }
            cost += 1.5f * (1 - time / horizon) + (time < .5f ? .5f : 0);
            if (cost < best) { best = cost; out = a; }
        }
        return out;
    }
    // The velocity nearest to `want` that keeps clear of people, walls and posts for the seconds to come. comfort: metres
    // that they would like between two bodies. watch() has found who is about.
    P clear(P w, float y, P v, P want, float most, float horizon, float comfort, const Person *me, bool stands) {
        // Pass on the left of those who come the other way, as Australians do.
        const float size = simd_length(want);
        if (!stands && size > .3f) {
            const P f = want / size;
            float bias = 0;
            for (auto &o : about) {
                const float ahead = simd_dot(o.gap, f), across = simd_dot(o.gap, leftOf(f));
                if (simd_dot(o.v, f) < -.35f && ahead > 0 && fabsf(across) < .8f) bias = std::max(bias, 1 - ahead / 8.5f);
            }
            want += leftOf(f) * (.34f * bias);
        }
        Course way;
        if (me) things.near(w, 1.1f, [&](const Obstacles::Wall &l, int) {
            if (y + .5f > l.high || y + 1.7f < l.low) return;
            const P e = l.b - l.a, d = w - (l.a + e * std::clamp(simd_dot(w - l.a, e) / std::max(1e-5f, simd_length_squared(e)), 0.f, 1.f));
            const float far = simd_length(d);
            if (far < 1.1f && far > 1e-3f) way.wall(d / far, far - .30f);
        }, [&](const Obstacles::Post &l, int) {
            if (l.kind >= 0 && y + .5f < l.high && y + 1.7f > l.low) way.person(l.at - w, v, P{0, 0}, l.radius + bodyRadius + .08f, 1.6f, 1);
        });
        if (me) for (auto &b : boxes) {
            const P d = w - b.at;
            const float along = simd_dot(d, b.f), across = simd_dot(d, leftOf(b.f));
            if (fabsf(along) > b.length / 2 + 2 || fabsf(across) > b.half + 1.6f || fabsf(b.y - y) > 2.5f) continue;
            const P off = b.f * (along - std::clamp(along, -b.length / 2, b.length / 2)) + leftOf(b.f) * (across - std::clamp(across, -b.half, b.half));
            const float far = simd_length(off);
            if (far > 1e-3f) way.wall(off / far, far - .30f, std::clamp(simd_dot(b.v, off / far), 0.f, 1.2f) * (far < 1.2f));
        }
        const float apart = 2 * bodyRadius + .06f + comfort * std::clamp(1 - float(crush - 2) / 7, 0.f, 1.f);
        for (auto &o : about) way.person(o.gap, v, o.v, apart, horizon, o.shares ? .5f : 1);
        // Leave a good step to whoever walks in front.
        if (me && !stands && size > .3f) {
            const P f = want / size;
            for (auto &o : about) {
                const float ahead = simd_dot(o.gap, f), pace = simd_dot(o.v, f);
                if (pace > .3f && ahead > .3f && ahead < 2.4f && fabsf(simd_dot(o.gap, leftOf(f))) < .42f) way.behind(f, std::max(.25f, pace + (ahead - 1.15f) * .9f));
            }
        }
        return way.best(want, most);
    }
    // Bodies are solid. Whoever still runs into somebody goes no further, and both feel it.
    void touch(float dt) {
        for (int pass = 0; pass < 2; ++pass)
            for (auto &q : people) {
                if (q->state == Person::Fallen || q->bus < 0 || q->inside) continue;
                for (int i = -1; i <= 1; ++i)
                    for (int j = -1; j <= 1; ++j) {
                        auto it = cells.find(key(q->p.x + float(i) * 4, q->p.z + float(j) * 4));
                        if (it == cells.end()) continue;
                        for (auto *o : it->second) {
                            if (o->id <= q->id || o->state == Person::Fallen || o->bus < 0 || o->inside || fabsf(o->p.y - q->p.y) > 1.3f) continue;
                            P d{o->p.x - q->p.x, o->p.z - q->p.z};
                            const float l = simd_length(d);
                            if (l >= 2 * bodyRadius) continue;
                            d = l > 1e-3f ? d / l : heading(q->seed * 6);
                            const auto still = [](const Person &x) { return x.state == Person::Standing || x.state == Person::AtKerb; };
                            const float mine = still(*q) == still(*o) ? .5f : still(*q) ? .25f : .75f, deep = 2 * bodyRadius - l;
                            q->p.x -= d.x * deep * mine; q->p.z -= d.y * deep * mine;
                            o->p.x += d.x * deep * (1 - mine); o->p.z += d.y * deep * (1 - mine);
                            const float into = simd_dot(q->v - o->v, d);
                            if (into <= 0) continue;
                            q->v -= d * into * mine * 1.1f; o->v += d * into * (1 - mine) * 1.1f;
                            if (into > .5f) { q->swaying -= d * into * .6f; o->swaying += d * into * .6f; }
                            bay(*q); bay(*o);
                        }
                    }
            }
        // Vehicles push whoever stands against them aside.
        for (auto &q : people) if (!q->inside && q->bus >= 0) {
            P w{q->p.x, q->p.z};
            for (auto &b : boxes) {
                if (fabsf(b.y - q->p.y) > 2.5f) continue;
                const P d = w - b.at;
                const float along = simd_dot(d, b.f), across = simd_dot(d, leftOf(b.f)), in = b.half + .23f - fabsf(across), end = b.length / 2 + .23f - fabsf(along);
                if (in <= 0 || end <= 0) continue;
                const float most = 2.4f * dt;
                if (in < end) w += leftOf(b.f) * (across > 0 ? 1.f : -1.f) * std::min(in, most);
                else w += b.f * (along > 0 ? 1.f : -1.f) * std::min(end, most);
            }
            q->p.x = w.x; q->p.z = w.y;
        }
    }
    // The outlines of the vehicles around, for people on foot.
    struct Box { P at, f, v; float half, length, y; };
    std::vector<Box> boxes;
    void solids() {
        boxes.clear();
        auto put = [&](const Vehicle &v) {
            const V f = v.forward();
            if (simd_distance_squared(P{v.p.x, v.p.z}, viewer) < sq(reach + 20)) boxes.push_back({P{v.p.x, v.p.z}, simd_normalize(P{f.x, f.z} + P{1e-6f, 0}), P{v.v.x, v.v.z}, v.machine->width / 2, v.machine->length, v.p.y});
        };
        for (auto &a : traffic.agents) { put(a->body); if (a->joined) put(a->rear); }
        for (auto &h : traffic.hazards) if (h.owner == 0 || h.owner >= 100000) boxes.push_back({h.at, heading(h.yaw), h.v, h.half, h.length, h.y});
    }
    // Out of any wall into which somebody has been pushed.
    void bay(Person &q) {
        P w{q.p.x, q.p.z};
        things.near(w, .3f, [&](const Obstacles::Wall &l, int) {
            if (q.p.y + .5f > l.high || q.p.y + 1.7f < l.low) return;
            const P e = l.b - l.a, d = w - (l.a + e * std::clamp(simd_dot(w - l.a, e) / std::max(1e-5f, simd_length_squared(e)), 0.f, 1.f));
            const float far = simd_length(d);
            if (far < .24f && far > 1e-3f) w += d / far * (.24f - far);
        }, [](const Obstacles::Post &, int) {});
        q.p.x = w.x; q.p.z = w.y;
    }
    void dodge(Person &q, P w, P &want, float) {
        // Get out of the way of a car that is about to arrive, and fall over if it does.
        for (auto &h : traffic.hazards) {
            if (h.owner < 0 || !h.level(q.p.y)) continue;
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
        auto h = floor.under(w.x, w.y, q.p.y, .45f);
        if (h.found && q.p.y - h.y < 1.6f) { q.p.x = w.x; q.p.z = w.y; q.p.y += (h.y - q.p.y) * std::min(1.f, dt * 14); }
        else q.v = P{0, 0};
        if (q.edge >= 0 && q.state != Person::Fallen) q.s = project(edges[size_t(q.edge)], P{q.p.x, q.p.z});
        gait(q, dt);
    }
    // Turn the body, and blend standing, walking and running.
    void gait(Person &q, float dt) {
        const float speed = simd_length(q.v);
        const bool walks = q.state == Person::Going || q.state == Person::Boarding || q.state == Person::Joining || q.state == Person::Leaving;
        float to = q.startled > 0 ? q.face : speed > .25f && (walks || speed > .7f) ? yawOf(q.v / speed) : q.state == Person::Going ? q.yaw : q.face;
        // Whoever makes way for somebody takes a step aside but goes on looking where they are going.
        if (q.state == Person::Going && q.startled <= 0 && q.stuck < 1.2f && simd_length_squared(q.wish) > .1f)
            to = q.toward + std::clamp(remainderf(yawOf(speed > .05f ? q.v / speed : heading(q.toward)) - q.toward, 2 * pi) * std::clamp((speed - .3f) / .8f, 0.f, 1.f), -.6f, .6f);
        if (q.state != Person::Fallen) q.yaw += remainderf(to - q.yaw, 2 * pi) * (1 - expf(-dt * (q.state == Person::Going ? 4.5f : speed > .25f ? 7.f : 3.5f)));
        q.moving += (std::clamp((speed - .12f) / .35f, 0.f, 1.f) - q.moving) * (1 - expf(-dt * 8));
        q.running += ((speed > 2.15f ? 1.f : 0.f) - q.running) * (1 - expf(-dt * 5));
        const auto &f = figures.figures[size_t(q.figure)];
        const auto &l = figures.loop(f.woman, q.running > .5f ? int(Figures::Run) : q.walk);
        q.stride += speed / std::max(.5f, l.speed * q.height) * l.rate * dt;
        q.idleAt += dt * 12;
        q.lean += (q.leanTo - q.lean) * (1 - expf(-dt * (q.leanTo > q.lean ? 7.f : 2.2f)));
        q.balance(dt);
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
            if (list[i] == q.edge || !walkable(list[i])) continue;
            const Edge &o = edges[size_t(list[i])];
            P f;
            bool fwd = o.a == node;
            on(o, fwd ? 0 : o.length, 0, &f);
            f *= fwd ? 1.f : -1.f;
            float turn = simd_dot(d, f);
            float c = (busyNow(o) + .3f) * (turn > .6f ? 3.2f : turn > -.3f ? 1.f : .15f);
            if (o.gates) c *= .55f;
            if (o.a == o.b) c *= .2f;
            if (at[size_t(fwd ? o.b : o.a)].size() < 2) c *= .08f; // it leads to a door or nowhere
            total += weight[i] = c;
        }
        if (total <= 0) {
            // A doorway or a dead end. They look at it for a while and walk back, and go in when nobody is looking.
            q.leaves = true;
            q.way = -q.way;
            q.state = Person::Standing;
            q.stay = dice.range(5, 25);
            q.idle = dice() < .5f ? Figures::LookAround : dice() < .5f ? Figures::Text_ : Figures::Waiting;
            q.face = yawOf(d);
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
