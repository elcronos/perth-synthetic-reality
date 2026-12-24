// Physics, signals, traffic, buses, people and the way in and out of the car, without a window.
#include "../src/street_play.hpp"
#include "../src/street_sound.hpp"
#include "../src/street_trees.hpp"
#include <cassert>
#include <cstdio>
#include <cstring>
#include <map>
#include <set>

using namespace street;

static constexpr double day = 1797868800.; // 22 December 2026, midnight in Perth
static constexpr float step = 1 / 240.f;

// A level or sloping test track with nothing on it.
struct Track {
    Mesh mesh;
    Floor floor;
    Obstacles things;
    Physics physics;
    explicit Track(float slope = 0) {
        auto put = [&](float x, float z) { mesh.push_back({x, slope * -z, z, Earth, 0, 1, 0, 1}); };
        for (float x = -800; x < 800; x += 100)
            for (float z = -800; z < 800; z += 100) { put(x, z); put(x + 100, z + 100); put(x + 100, z); put(x, z); put(x, z + 100); put(x + 100, z + 100); }
        floor.build(mesh.data(), mesh.size(), -800, -800, 800, 800, [](const Vert *) { return true; });
        physics.floor = &floor;
        physics.things = &things;
    }
    void run(std::vector<Vehicle *> all, float seconds) { for (float t = 0; t < seconds; t += step) physics.step(all); }
};

static void checkPhysics() {
    const Machine sedan = car(4.62f, 1.84f, 1.46f, 1520, 135000, 235, 2.72f, .335f, 1.58f);
    auto moving = [](Vehicle &c, float v) { c.wake(); c.v = c.forward() * v; for (auto &w : c.wheels) w.spin = v / .335f; };
    {
        Track t;
        t.things.finish(-800, -800, 800, 800);
        Vehicle c;
        c.place(sedan, {0, 0, 700}, 0);
        c.wake();
        t.run({&c}, 1);
        assert(simd_length(c.v) < .02f && fabsf(c.q.roll()) < .01f);
        c.pedal = 1;
        float to100 = 0;
        for (; c.speed() < 27.78f && to100 < 20; to100 += step) t.run({&c}, step / 2);
        assert(to100 > 7 && to100 < 11);
        V from = c.p;
        c.pedal = -1;
        for (float s = 0; c.speed() > .3f && s < 10; s += step) t.run({&c}, step / 2);
        float stopping = simd_distance(from, c.p);
        assert(stopping > 34 && stopping < 50 && fabsf(c.p.x) < 1);
        printf("0-100 km/h in %.1f s, 100-0 in %.1f m\n", to100, stopping);
    }
    {
        Track hill(.12f);
        hill.things.finish(-800, -800, 800, 800);
        Vehicle c;
        c.place(sedan, {0, 0, 0}, 0, atanf(.12f));
        c.wake();
        hill.run({&c}, 10);
        assert(simd_length(P{c.p.x, c.p.z}) < .3f); // parked cars stay put on a one-in-eight street
    }
    {
        Track t;
        t.things.walls.push_back({{-10, -50}, {10, -50}, -1, 10});
        t.things.posts.push_back({{30, -50}, .1f, -1, 5, 1});
        t.things.finish(-800, -800, 800, 800);
        Vehicle wall, post;
        wall.place(sedan, {0, 0, -20}, 0);
        moving(wall, 13.9f);
        t.run({&wall}, 3);
        assert(wall.p.z > -50 && simd_length(wall.v) < 1 && !wall.dents.empty() && wall.health < .95f);
        assert(wall.q.turn(V{0, 1, 0}).y > .9f && !t.physics.crashes.empty());
        post.place(sedan, {30, 0, -20}, 0);
        moving(post, 13.9f);
        t.run({&post}, 3);
        assert(t.things.posts[0].kind < 0 && post.speed() > 4 && post.speed() < 13.f); // it gave way
        assert(!post.dents.empty());
        // A car that meets a bus broadside barely moves it.
        const Machine coach_ = coach(12.5f, 12500, 3.6f, 2.7f);
        Vehicle a, bus;
        a.place(sedan, {200, 0, 0}, 0);
        moving(a, 15);
        bus.place(coach_, {200, 0, -20}, pi / 2);
        bus.wake();
        t.run({&a, &bus}, 3);
        assert(simd_length(a.v) < 6 && simd_length(bus.v) < 2 && bus.q.turn(V{0, 1, 0}).y > .97f);
    }
}

// The steering wheel moves at the pace of a pair of hands, eases in and out, and asks for no more than the tyres give.
static void checkSteering() {
    const Machine sedan = car(4.62f, 1.84f, 1.46f, 1520, 135000, 235, 2.72f, .335f, 1.58f);
    for (float v : {4.f, 13.9f, 27.8f}) {
        Track t;
        t.things.finish(-800, -800, 800, 800);
        Vehicle c;
        c.place(sedan, {0, 0, 700}, 0);
        c.wake();
        c.v = c.forward() * v;
        for (auto &w : c.wheels) w.spin = v / .335f;
        t.run({&c}, .5f);
        float quick = 0, jerk = 0, side = 0, far = 0, near = -1, was = c.wheelAngle, before = 0, over = 0, home = -1;
        c.steer = 1;
        for (float s = 0; s < 6; s += step) {
            if (s > 3) c.steer = 0;
            c.pedal = std::clamp((v - c.speed()) * .3f, -.2f, .5f);
            t.physics.step(*std::make_unique<std::vector<Vehicle *>>(1, &c));
            float turn = (c.wheelAngle - was) * sedan.steering / step;
            quick = std::max(quick, fabsf(turn));
            jerk = std::max(jerk, fabsf(turn - before) / step);
            side = std::max(side, fabsf(c.w.y * c.speed()));
            if (s <= 3) far = std::max(far, c.wheelAngle);
            else { over = std::max(over, -c.wheelAngle); if (home < 0 && c.wheelAngle < far * .1f) home = s - 3; }
            was = c.wheelAngle; before = turn;
        }
        Vehicle d = c; // and how long until it is nine tenths of the way over
        d.wheelAngle = d.wheelRate = 0; d.steer = 1; d.v = d.forward() * v; d.w = V{0, 0, 0};
        for (float s = 0; s < 3 && near < 0; s += step) { t.run({&d}, step / 2); if (d.wheelAngle > far * .9f) near = s; }
        printf("steering at %.0f km/h: up to %.0f degrees a second, %.1f s over and %.1f s back, %.1f m/s2 to the side\n", v * 3.6f, quick * 57.3f, near, home, side);
        assert(quick < 9.7f && jerk < 130 && side < 9 && near > .4f && near < 2.2f && home > .2f && home < 2.6f && over < far * .1f);
    }
}

static void checkMesh(const char *name, const Mesh &m) {
    assert(!m.empty() && m.size() % 3 == 0);
    size_t bad = 0;
    for (auto &v : m) {
        float n = v.nx * v.nx + v.ny * v.ny + v.nz * v.nz;
        bad += !(fabsf(v.x) < 4500 && fabsf(v.z) < 4500 && v.y > -30 && v.y < 420 && fabsf(n - 1) < .02f && std::isfinite(v.u) && std::isfinite(v.v));
    }
    printf("%-8s %zu triangles, %zu bad vertices\n", name, m.size() / 3, bad);
    assert(!bad);
}

// Drive every lane and every movement over the drawn surfaces. Bridges must join the ground without a step.
static void checkRoads(const Scene &s, const Mesh &solid) {
    double down = 0;
    for (size_t i = 0; i + 2 < solid.size(); i += 3)
        if (Floor::walkable(int(solid[i].kind + .5f)) && solid[i].ny < -.5f) down += 1;
    assert(down < 200 && "ground and decks face up");
    const Network &net = s.network;
    struct Step { P at; float high; int street; };
    std::vector<Step> steps;
    double metres = 0, missing = 0;
    int street = 0;
    auto drive = [&](auto pose, float length, float &y, P &last) {
        for (float at = 0; at <= length; at += .5f) {
            auto q = pose(at);
            P p{q.at.x, q.at.z};
            auto h = s.floor.under(p.x, p.y, std::max(y, q.at.y) + 1.2f, 0);
            if (!s.ground.inside(p.x, p.y, 8) || s.corridor(p.x, p.y) || !h.found || h.y < q.at.y - 9) { y = -1e9f; missing += .5; continue; }
            metres += .5;
            if (y > -1e6f && simd_distance(p, last) < .9f && fabsf(h.y - y) > .35f) steps.push_back({p, h.y - y, street});
            y = h.y;
            last = p;
        }
    };
    for (auto &l : net.links) {
        if (l.flags & (Network::Tunnel | Network::Service)) continue;
        street = l.name;
        for (int lane = 0; lane < l.lanes; ++lane) {
            float y = -1e9f;
            P last{0, 0};
            drive([&](float at) { return net.on(l, at, net.laneOffset(l, lane)); }, l.length, y, last);
            for (int t : l.out) {
                const auto &m = net.turns[size_t(t)];
                const auto &n = net.links[size_t(m.to)];
                if (m.la != lane || n.flags & (Network::Tunnel | Network::Service)) continue;
                float yy = y;
                P at = last;
                drive([&](float x) { return net.through(m, x); }, m.length, yy, at);
                drive([&](float x) { return net.on(n, x, net.laneOffset(n, m.lb)); }, std::min(4.f, n.length), yy, at);
            }
        }
    }
    std::vector<Step> places;
    for (auto &p : steps)
        if (std::none_of(places.begin(), places.end(), [&](Step &q) { return simd_distance(p.at, q.at) < 14; })) places.push_back(p);
    printf("%.0f km of lanes, %zu places with a step of more than 35 cm\n", metres / 1000, places.size());
    for (auto &p : places) printf("  %+.2f m in %s near %.0f, %.0f\n", p.high, net.names[size_t(p.street)].empty() ? "a ramp" : net.names[size_t(p.street)].c_str(), p.at.x, p.at.y);
    assert(metres > 700e3 && places.size() < 4);
    // In the middle of a lane, and on the way through a junction, all wheels of a car stay clear of the kerbs.
    double rolled = 0, over = 0;
    auto wheels = [&](auto pose, float from, float to) {
        for (float at = from; at <= to; ++at) {
            auto q = pose(at);
            P p{q.at.x, q.at.z}, n = leftOf(q.dir) * .85f;
            if (!s.ground.inside(p.x, p.y, 8) || s.corridor(p.x, p.y)) continue;
            auto h = s.floor.about(p.x, p.y, q.at.y, .62f);
            if (!h.found) continue;
            for (float side : {-1.f, 1.f}) {
                const P to = p + n * side;
                if (s.corridor(to.x, to.y)) continue;
                auto w = s.floor.about(to.x, to.y, h.y, .62f);
                ++rolled;
                over += !w.found || fabsf(w.y - h.y) > .09f;
            }
        }
    };
    for (auto &l : net.links)
        if (!(l.flags & Network::Tunnel))
            for (int lane = 0; lane < l.lanes; ++lane) wheels([&](float at) { return net.lane(l, at, lane); }, l.from, l.end);
    for (auto &t : net.turns)
        if (!(net.links[size_t(t.from)].flags & Network::Tunnel) && t.kind != Network::Around) wheels([&](float at) { return net.through(t, at); }, 0, t.length);
    printf("a wheel on a kerb for %.0f of %.0f m\n", over, rolled);
    assert(rolled > 1.5e6 && over < rolled * .001);
    // Footbridges stand a storey or two above the ground, never like a tower.
    float highest = 0;
    for (auto &d : net.decks)
        if (d.kind >= Network::FootDeck)
            for (V v : d.line) highest = std::max(highest, v.y - s.ground.base(v.x, v.z));
    assert(highest > 5 && highest < 12);
}

// The Northbridge Tunnel: as long and as deep as it should be, with nothing in the way from end to end.
static void checkTunnel(Scene &s, const Mesh *drawn, size_t meshes) {
    const Network &net = s.network;
    const Tunnel &t = s.tunnel;
    assert(t.bores.size() == 2 && t.mouths.size() == 2 && t.openings.size() == 4);
    for (auto &b : t.bores) assert(b.length > 1550 && b.length < 1700); // 1.6 km
    std::unordered_map<int, std::vector<V>> lanes; // points of every lane in it, by cell of two metres
    auto cell = [&](float x, float z) { return int(floorf((z - t.z0) / 2)) * 4096 + int(floorf((x - t.x0) / 2)); };
    float least = 9, shallow = 99, off = 0;
    int points = 0;
    for (auto &l : net.links) {
        if (!(l.flags & Network::Bore)) continue;
        for (int k = 0; k < l.lanes; ++k)
            for (float at = l.from; at <= l.end; at += .5f) {
                const V q = net.lane(l, at, k).at;
                const auto place = t.at(q + V{0, 1, 0});
                const auto h = s.floor.about(q.x, q.z, q.y, .3f);
                assert(h.found && h.road);
                off = std::max(off, fabsf(h.y - q.y));
                if (!place.inside || std::min(place.from, place.to) < 4) continue;
                ++points;
                lanes[cell(q.x, q.z)].push_back(q);
                shallow = std::min(shallow, s.ground.surface(q.x, q.z) - q.y);
                s.obstacles.near(P{q.x, q.z}, 3, [&](const Obstacles::Wall &w, int) {
                    if (w.low > q.y + 1 || w.high < q.y + 1) return;
                    const P e = w.b - w.a, p = P{q.x, q.z} - w.a;
                    least = std::min(least, simd_length(p - e * std::clamp(simd_dot(p, e) / std::max(1e-5f, simd_length_squared(e)), 0.f, 1.f)));
                }, [&](const Obstacles::Post &p, int) { assert(p.low > q.y + 4 || p.high < q.y || simd_distance(p.at, P{q.x, q.z}) > 1.3f); });
            }
    }
    printf("tunnel: %d lane points, walls %.2f m or more from the middle of a lane, road within %.0f mm of its line, streets %.1f m or more above\n", points, least, off * 1000, shallow);
    assert(points > 18000 && least > 1.5f && off < .2f && shallow > 5.9f);
    // Neither the city above nor its own fittings hang into the space that vehicles use.
    int hits = 0;
    for (size_t m = 0; m < meshes; ++m)
        for (size_t i = 0; i + 2 < drawn[m].size(); i += 3) {
            const Vert *v = &drawn[m][i];
            const V a{v[0].x, v[0].y, v[0].z}, b{v[1].x, v[1].y, v[1].z}, c{v[2].x, v[2].y, v[2].z};
            if (std::max({a.x, b.x, c.x}) < t.x0 || std::min({a.x, b.x, c.x}) > t.x0 + float(t.columns) || std::max({a.z, b.z, c.z}) < t.z0 || std::min({a.z, b.z, c.z}) > t.z0 + float(t.rows)) continue;
            const int n = std::clamp(int(std::max({simd_distance(a, b), simd_distance(b, c), simd_distance(c, a)}) / .8f) + 1, 1, 40);
            bool hit = false;
            for (int j = 0; j <= n && !hit; ++j)
                for (int k = 0; j + k <= n && !hit; ++k) {
                    const V p = a + (b - a) * (float(j) / float(n)) + (c - a) * (float(k) / float(n));
                    if (auto it = lanes.find(cell(p.x, p.z)); it != lanes.end())
                        for (V q : it->second) hit |= hypotf(q.x - p.x, q.z - p.z) < 1.2f && p.y > q.y + .25f && p.y < q.y + 4.3f;
                }
            hits += hit;
        }
    printf("tunnel: %d triangles in the way\n", hits);
    assert(!hits);
    // Eyes get used to the dark behind the portals only.
    for (auto &b : t.bores) {
        const auto &q = b.rows[b.rows.size() / 2];
        const V in = (q.left + q.right) / 2 + V{0, 1.2f, 0};
        assert(t.dark(in) == 1 && t.dark(in + V{0, 12, 0}) == 0);
    }
    for (auto &m : t.mouths) assert(t.dark(V{m.at.x + m.out.x * 6, 8, m.at.y + m.out.y * 6}) == 0);
    // A car stopped in the tunnel does not hold up the street above it, and traffic in the tunnel keeps moving.
    Life l(s);
    l.setClock(day + 8 * 3600);
    const auto &q = t.bores[0].rows[t.bores[0].rows.size() * 2 / 5];
    const V at = (q.left + q.right) / 2;
    l.begin(V{at.x, at.y + .5f, at.z}, yawOf(q.dir));
    assert(fabsf(l.car.p.y - at.y) < 1);
    l.car.p = V{3000, 40, 3000}; // out of the way again
    double sum = 0, count = 0;
    for (int i = 0; i < 30 * 60; ++i) {
        l.step(1 / 30.f, P{at.x, at.z}, q.dir);
        for (auto &a : l.traffic.agents) if (t.at(a->body.p).inside) { sum += a->v; ++count; }
    }
    printf("tunnel: %.0f vehicles at %.0f km/h on average\n", count / 1800, sum / std::max(1., count) * 3.6);
    assert(count / 1800 > 30 && sum / count * 3.6 > 55);
}

static void checkSignals(Scene &s) {
    size_t junctions = 0, midblock = 0;
    for (auto &q : s.signals.list) (q.midblock ? midblock : junctions)++;
    assert(junctions > 160 && midblock > 35);
    for (double t = 0; t < 400; t += .37) {
        s.signals.update(t);
        for (auto &q : s.signals.list)
            for (size_t a = 0; a < q.in.size(); ++a)
                for (size_t b = a + 1; b < q.in.size(); ++b)
                    if (q.in[a].stage != q.in[b].stage)
                        assert(s.signals.state[size_t(q.base) + a * 4] > 1.5f || s.signals.state[size_t(q.base) + b * 4] > 1.5f);
    }
    printf("%zu signalised junctions and %zu crossings, no conflicting greens\n", junctions, midblock);
}

// Drivers at a stop line see the front of a signal head.
static void checkHeads(const Scene &s, const Mesh &marks) {
    struct Head { P at, look; int state; };
    std::vector<Head> heads;
    for (size_t i = 0; i < marks.size(); i += 3)
        if (int(marks[i].kind + .5f) == Lens) heads.push_back({P{marks[i].x, marks[i].z}, P{marks[i].nx, marks[i].nz}, int(marks[i].param) / 16});
    int all = 0, none = 0;
    for (auto &signal : s.signals.list)
        for (size_t k = 0; k < signal.in.size(); ++k) {
            const auto &l = s.network.links[size_t(signal.in[k].link)];
            const auto stop = s.network.on(l, l.stop, 0);
            const P at{stop.at.x, stop.at.z};
            if (!s.ground.inside(at.x, at.y, 12) || s.corridor(at.x, at.y)) continue;
            bool seen = false;
            for (auto &h : heads)
                if (h.state == signal.base + int(k) * Signals::Heads + Signals::Main && simd_distance(h.at, at) < 70) {
                    assert(simd_dot(h.look, stop.dir) < -.5f && "signal heads look back at the traffic");
                    seen = true;
                }
            ++all;
            none += !seen;
        }
    printf("%d approaches to signals, %d of them without a head\n", all, none);
    assert(all > 500 && none * 40 < all);
}

static void checkTraffic(Scene &s) {
    for (P where : {P{100, -700}, P{-300, 1400}, P{-1100, -900}}) {
        Traffic t(s.network, s.signals, s.floor);
        t.viewer = where;
        t.density = Traffic::share(2, false, 8.2f);
        t.populate();
        std::map<int, std::pair<int, float>> before; // the street, and how far the front has got along it
        int entered = 0, onRed = 0, samples = 0;
        double speed = 0;
        for (int i = 0; i < 30 * 150; ++i) {
            s.signals.update(8 * 3600 + i / 30.);
            before.clear();
            auto front = [](const Agent &a) { return a.s + a.machine().length / 2; };
            for (auto &a : t.agents) if (a->turn < 0) before[a->id] = {a->link, front(*a)};
            t.update(1 / 30.f);
            for (auto &a : t.agents) {
                auto it = before.find(a->id);
                if (it == before.end() || a->turn >= 0 || it->second.first != a->link) continue;
                auto &l = s.network.links[size_t(a->link)];
                if (it->second.second >= l.stop || front(*a) < l.stop) continue;
                ++entered;
                onRed += l.signal >= 0 && !s.signals.list[size_t(l.signal)].midblock && s.signals.at(l.signal, l.approach, Signals::Main) > 1.5f && s.signals.at(l.signal, l.approach, Signals::Arrow) > 1.5f;
            }
            if (i % 30 == 0) for (auto &a : t.agents) { speed += a->v; ++samples; }
        }
        int stuck = 0;
        for (auto &a : t.agents) stuck += a->blocked > 60;
        float mean = float(speed / samples * 3.6);
        printf("traffic at %.0f, %.0f: %zu vehicles, %.0f km/h, %d of %d ran a red, %d stuck\n", where.x, where.y, t.agents.size(), mean, onRed, entered, stuck);
        assert(t.agents.size() > 60 && mean > 8 && mean < 45 && entered > 300 && onRed <= entered / 200 && stuck <= int(t.agents.size()) / 12);
    }
}

// Watch every vehicle at sixty frames a second. None may slide sideways, turn on the spot, jump, or drive through others.
static void checkMotion(Scene &s) {
    struct Was { P axle; float yaw, v, high, steer, turn; int frames; };
    double hours = 0;
    int slides = 0, spins = 0, snaps = 0, jumps = 0, hard = 0, touches = 0;
    float widest = 0;
    std::vector<float> aside;
    for (P where : {P{100, -700}, P{-300, 1400}, P{-1100, -900}, P{1700, -700}}) {
        Traffic t(s.network, s.signals, s.floor);
        t.viewer = where;
        t.density = Traffic::share(2, false, 8.2f);
        t.populate();
        for (int i = 0; i < 200; ++i) { s.signals.update(8 * 3600 - 10 + i * .05); t.rehearse(.04f); }
        std::map<int, Was> was;
        std::map<std::pair<int, int>, int> met;
        const float dt = 1 / 60.f;
        for (int i = 0; i < 60 * 40; ++i) {
            s.signals.update(8 * 3600 + i * dt);
            t.update(dt);
            for (auto &a : t.agents) {
                const Machine &m = a->machine();
                V o = a->body.origin(), f = a->body.forward();
                P h = simd_normalize(P{f.x, f.z}), axle = P{o.x, o.z} - h * m.hubs.back().at.z;
                Was n{axle, yawOf(h), a->v, o.y, a->body.wheelAngle, 0, 1};
                auto it = was.find(a->id);
                if (it != was.end()) {
                    const Was &w = it->second;
                    float turned = remainderf(n.yaw - w.yaw, 2 * pi), base = m.hubs.back().at.z - m.hubs.front().at.z;
                    n.turn = turned / dt;
                    n.frames = w.frames + 1;
                    hours += dt / 3600;
                    slides += fabsf(simd_dot((axle - w.axle) / dt, leftOf(heading(w.yaw + turned / 2)))) > .3f;
                    spins += fabsf(n.turn) > fabsf(a->v) * tanf(m.lock) / base + .04f || (w.frames > 2 && fabsf(n.turn - w.turn) / dt > 12);
                    snaps += fabsf(n.steer - w.steer) / dt > 2;
                    jumps += simd_distance(P{o.x, o.z}, where) < 160 && fabsf((n.high - w.high) / dt - a->v * f.y) > 1.2f;
                    hard += (n.v - w.v) / dt < -4.5f;
                    auto q = t.ahead(*a, -m.hubs.front().at.z);
                    float off = fabsf(simd_dot(axle + h * base - P{q.at.x, q.at.z}, leftOf(q.dir)));
                    aside.push_back(off);
                    widest = std::max(widest, off);
                }
                was[a->id] = n;
            }
            if (i % 6) continue;
            for (size_t x = 0; x < t.agents.size(); ++x)
                for (size_t y = x + 1; y < t.agents.size(); ++y) {
                    const Vehicle &a = t.agents[x]->body, &b = t.agents[y]->body;
                    P d{b.p.x - a.p.x, b.p.z - a.p.z};
                    if (simd_length_squared(d) > 170 || fabsf(a.p.y - b.p.y) > 2) continue;
                    P u = heading(a.q.yaw()), v = heading(b.q.yaw());
                    float la = a.machine->length / 2 - .15f, wa = a.machine->width / 2 - .12f, lb = b.machine->length / 2 - .15f, wb = b.machine->width / 2 - .12f;
                    bool apart = false;
                    for (P q : {u, leftOf(u), v, leftOf(v)}) apart |= fabsf(simd_dot(d, q)) > la * fabsf(simd_dot(q, u)) + wa * fabsf(simd_dot(q, leftOf(u))) + lb * fabsf(simd_dot(q, v)) + wb * fabsf(simd_dot(q, leftOf(v)));
                    if (!apart) touches += !met[{t.agents[x]->id, t.agents[y]->id}]++;
                }
        }
    }
    std::sort(aside.begin(), aside.end());
    printf("%.1f hours of traffic: %d slides, %d spins, %d snaps of the wheels, %d jumps; %.1f s of hard braking and %.1f touches an hour; 99%% within %.2f m of the lane\n",
           hours, slides, spins, snaps, jumps, hard / 60. / hours, touches / hours, aside[aside.size() * 99 / 100]);
    assert(hours > 6 && !slides && !spins && !snaps && jumps < 60 && hard / 60. / hours < 14 && touches / hours < 6 && aside[aside.size() * 99 / 100] < .5f);
}

// Leave a car standing in a lane: the others wait, then steer round it without touching.
static void checkBlockage(Scene &s) {
    auto &n = s.network;
    for (bool twoWay : {false, true}) {
        size_t best = n.links.size();
        for (size_t i = 0; i < n.links.size(); ++i)
            if (n.links[i].length > 90 && (twoWay ? n.links[i].twin >= 0 && n.links[i].lanes == 1 && n.links[i].width > 8 && n.links[i].flow > 200 : n.names[size_t(n.links[i].name)] == "St Georges Terrace") && (best == n.links.size() || n.links[i].length > n.links[best].length)) best = i;
        assert(best < n.links.size());
        const auto &l = n.links[best];
        float mid = l.length * .45f, lane = n.laneOffset(l, 0);
        auto q = n.on(l, mid, lane);
        Traffic t(n, s.signals, s.floor);
        t.viewer = P{q.at.x, q.at.z};
        t.density = 1;
        t.populate();
        std::erase_if(t.agents, [&](auto &a) { return a->link == int(best) && fabsf(a->s - mid) < 20; });
        std::map<int, float> place;
        int passed = 0, touched = 0;
        float longest = 0; // seconds that anybody had to wait at it
        for (int i = 0; i < 30 * 180; ++i) {
            s.signals.update(9 * 3600 + i / 30.);
            t.hazards = {{P{q.at.x, q.at.z}, P{0, 0}, .92f, 4.6f, yawOf(q.dir), 0}};
            t.update(1 / 30.f);
            for (auto &a : t.agents) {
                if (a->link != int(best) || a->turn >= 0) continue;
                auto it = place.find(a->id);
                if (it != place.end() && it->second < mid && a->s >= mid) passed += a->lane == 0 || fabsf(a->side) > .5f || a->round != 0;
                place[a->id] = a->s;
                float along = fabsf(a->s - mid), aside = fabsf(n.laneOffset(l, a->lane) + a->side - lane);
                touched += along < 2.3f + a->machine().length / 2 - .2f && aside < .92f + a->machine().width / 2 - .05f;
                if (a->s < mid && along < 16 && a->lane == 0) longest = std::max(longest, a->blocked);
            }
        }
        printf("%s blocked by a standing car: %d went round it in 3 minutes after waiting %.0f s at most, %d touches\n", n.names[size_t(l.name)].c_str(), passed, longest, touched);
        assert(passed >= 2 && !touched && longest < 60);
    }
}

static void checkTimetable(Scene &s) {
    auto running = [&](double hour, P where) {
        Life l(s);
        l.setClock(day + hour * 3600);
        l.traffic.viewer = where;
        l.transit.restart();
        l.transit.update(0);
        return l.transit.runs.size();
    };
    size_t morning = running(8.2, P{0, -700}), night = running(3.4, P{0, -700});
    printf("buses near William Street: %zu at 8:12 am, %zu at 3:24 am\n", morning, night);
    assert(morning > 12 && night < 4);
}

static void checkPeople(Scene &s) {
    Life l(s);
    auto count = [&](double hour, float seconds) {
        P where{233, -833};
        double t = day + hour * 3600;
        l.setClock(t);
        l.traffic.viewer = l.crowd.viewer = where;
        l.traffic.clear();
        l.transit.runs.clear();
        l.transit.restart();
        l.traffic.populate();
        l.crowd.clear();
        l.crowd.populate();
        int fallen = 0, inside = 0;
        for (int i = 0; i < int(seconds * 60); ++i) {
            l.setClock(t + i / 60.);
            l.transit.update(1 / 60.f);
            l.traffic.update(1 / 60.f);
            l.crowd.update(1 / 60.f);
        }
        for (auto &p : l.crowd.people) {
            fallen += p->state == Person::Fallen;
            s.obstacles.near(P{p->p.x, p->p.z}, .3f, [&](const Obstacles::Wall &w, int) {
                P e = w.b - w.a, q{p->p.x, p->p.z};
                float u = std::clamp(simd_dot(q - w.a, e) / std::max(1e-5f, simd_length_squared(e)), 0.f, 1.f);
                inside += p->p.y + .5f < w.high && p->p.y + 1.6f > w.low && simd_distance(q, w.a + e * u) < .10f;
            }, [&](const Obstacles::Post &, int) {});
        }
        assert(!fallen && inside < 6);
        return l.crowd.people.size();
    };
    size_t noon = count(12.5, 20), dawn = count(5.5, 5);
    printf("people around Murray and William streets: %zu at 12:30 pm, %zu at 5:30 am\n", noon, dawn);
    assert(noon > 100 && dawn < noon);
}

// Every wheel is drawn round its own axle. Otherwise it would jump about in its arch as it turns.
static void checkWheels() {
    float worst = 0;
    int count = 0;
    for (int type = 0; type < Classes; ++type) {
        const Model m = buildModel(type);
        for (int level = 0; level < 2; ++level) // the third is for the distance and keeps only a few corners of a wheel
            for (int k = 0; k < 4; ++k) {
                V low{99, 99, 99}, high = -low;
                for (auto &v : m.mesh[level])
                    if (int(v.vx + .5f) == WheelPart + k) low = simd_min(low, V{v.x, v.y, v.z}), high = simd_max(high, V{v.x, v.y, v.z});
                if (low.y > high.y) continue;
                worst = std::max(worst, hypotf((low.y + high.y) / 2 - m.hub[k].y, (low.z + high.z) / 2 - m.hub[k].z));
                ++count;
            }
    }
    printf("%d drawn wheels, at most %.1f mm off their axles\n", count, worst * 1000);
    assert(count > 50 && worst < .004f);
}

// People look ahead and keep clear of each other, in the narrowest place of all and in the busiest.
static void checkCrowd(Scene &s) {
    Life l(s);
    struct Place { const char *name; P at; double hour; };
    for (auto &w : {Place{"London Court", {372, -575}, 12.6}, Place{"Hay Street Mall", {330, -640}, 12.3}}) {
        l.setClock(day + w.hour * 3600);
        l.traffic.viewer = l.crowd.viewer = w.at;
        l.crowd.reach = 90;
        l.traffic.clear();
        l.traffic.populate();
        l.crowd.clear();
        l.crowd.populate();
        std::map<std::pair<int, int>, float> closest;
        double went = 0, meant = 0;
        for (int i = 0; i < 60 * 26; ++i) {
            l.setClock(day + w.hour * 3600 + i / 60.);
            l.transit.update(1 / 60.f);
            l.traffic.update(1 / 60.f);
            l.crowd.update(1 / 60.f);
            if (i < 360) continue;
            std::vector<const Person *> in;
            for (auto &q : l.crowd.people)
                if (simd_distance(P{q->p.x, q->p.z}, w.at) < 45 && q->bus >= 0 && q->state != Person::Fallen) in.push_back(q.get());
            for (size_t a = 0; a < in.size(); ++a) {
                if (in[a]->state == Person::Going) went += simd_length(in[a]->v), meant += in[a]->pace;
                for (size_t b = a + 1; b < in.size(); ++b) {
                    const float d = simd_distance(P{in[a]->p.x, in[a]->p.z}, P{in[b]->p.x, in[b]->p.z});
                    if (d > 1.6f || fabsf(in[a]->p.y - in[b]->p.y) > 1) continue;
                    auto &c = closest.emplace(std::minmax(in[a]->id, in[b]->id), 9.f).first->second;
                    c = std::min(c, d);
                }
            }
        }
        float least = 9;
        for (auto &c : closest) least = std::min(least, c.second);
        printf("%s: %zu pairs of people passed within 1.6 m, the closest at %.2f m, at %.0f%% of the pace they like\n", w.name, closest.size(), least, 100 * went / meant);
        assert(closest.size() > 60 && least > .36f && went > .82 * meant);
    }
}

// Nobody appears or vanishes while somebody looks: in London Court, whose paths run through both of its arches, in the
// mall and on the Terrace. Everybody who takes a bus goes in by the front door while it is open, one after another, and
// nobody is left in the road or run into.
static void checkComings(Scene &s) {
    struct Place { const char *name; P from, to; double hour; int seconds; bool stop; };
    for (auto &w : {Place{"London Court", {359.5f, -542.8f}, {380, -593}, 12.6, 75, false}, Place{"London Court from the Terrace", {347.6f, -513.6f}, {353.2f, -527}, 15.6, 75, false},
                    Place{"Hay Street Mall", {372, -640}, {330, -656}, 12.3, 60, false}, Place{"Beaufort Street, at the museum", {708.4f, -1107.4f}, {707.6f, -1117}, 12.5, 560, true}}) {
        Life l(s);
        const double t = day + w.hour * 3600;
        const P look = simd_normalize(w.to - w.from);
        const V eye{w.from.x, s.floor.height(w.from.x, w.from.y, s.ground.surface(w.from.x, w.from.y) + 1.2f) + 1.65f, w.from.y};
        l.setClock(t);
        const auto away = s.network.lane(s.network.links[size_t(s.network.nearest(P{-1100, -900}, 200, nullptr, nullptr).link)], 5, 0);
        l.begin(away.at, yawOf(away.dir)); // the car stands far away
        l.occupied = false;
        l.crowd.lookFrom(eye, V{look.x, 0, look.y}, 55, 1.25f);
        std::map<int, std::pair<V, bool>> was;
        std::map<int, int> state;
        std::set<int> met;
        int appeared = 0, vanished = 0, on = 0, off = 0, wrong = 0;
        float run = 0; // seconds that anybody spent inside a vehicle
        for (int i = 0; i < 60 * w.seconds; ++i) {
            l.setClock(t + i / 60.);
            l.step(1 / 60.f, w.from, look);
            std::map<int, std::pair<V, bool>> now;
            for (auto &q : l.crowd.people) {
                if (q->bus < 0) continue;
                now[q->id] = {q->p, q->inside};
                on += q->inside && q->state == Person::Boarding && !was[q->id].second;
                off += state.count(q->id) && state[q->id] == Person::Leaving && q->state == Person::Going;
                state[q->id] = q->state;
                if (q->inside) { // through a door that is open
                    const Agent *a = l.traffic.find(q->bus);
                    const V at = a->body.local(q->p);
                    const auto d = Crowd::doorsOf(*a);
                    wrong += at.x < -1.05f && at.x > -1.45f && (l.transit.runOf(a->id)->door < .9f || std::min(fabsf(at.z - d.front), fabsf(at.z - d.middle)) > .45f);
                    continue;
                }
                if (simd_distance(P{q->p.x, q->p.z}, w.from) < 90) met.insert(q->id);
                for (auto *v : l.bodiesNear(q->p, 1)) {
                    const V at = v->local(q->p);
                    if (fabsf(q->p.y - v->p.y) < 2.5f && fabsf(at.x) < v->machine->width / 2 - .08f && fabsf(at.z) < v->machine->length / 2 - .08f) run += 1 / 60.f;
                }
            }
            if (i) for (auto &q : now) if (!was.count(q.first) && !q.second.second && l.crowd.seen(q.second.first)) ++appeared;
            for (auto &q : was) if (!now.count(q.first) && !q.second.second && l.crowd.seen(q.second.first)) ++vanished;
            was = now;
        }
        printf("%s: of %zu people in %d s, %d appeared and %d vanished in view", w.name, met.size(), w.seconds, appeared, vanished);
        if (w.stop) printf("; %d got on a bus and %d got off, %d frames in a wrong place", on, off, wrong);
        printf("; %.1f s in the way of a vehicle\n", run);
        assert(!vanished && appeared <= w.seconds / 200 && !wrong && run < .5f);
        if (w.stop) assert(on > 8 && off > 2);
    }
}

// The player walks through London Court and through nobody in it. Who is run into sways, or falls if it was at a run.
static void checkMeeting(Scene &s) {
    Play p(s);
    const P from{353.5f, -528}, to{391.5f, -621};
    double t = day + 12.6 * 3600;
    p.life.setClock(t);
    auto pose = s.network.lane(s.network.links[size_t(s.network.nearest(from, 200, nullptr, nullptr).link)], 5, 0);
    p.begin(pose.at, yawOf(pose.dir));
    p.life.crowd.viewer = from;
    p.life.crowd.populate();
    p.mode = Play::Walking;
    p.me = Walker{};
    p.me.p = V{from.x, s.floor.height(from.x, from.y, s.ground.surface(from.x, from.y) + 1), from.y};
    p.life.occupied = false;
    Play::Input in;
    std::map<int, float> closest;
    int k = 0;
    for (; k < 60 * 120 && simd_distance(P{p.me.p.x, p.me.p.z}, to) > 3; ++k) {
        p.life.setClock(t += 1 / 60.);
        in.ahead = 1;
        p.yaw = yawOf(to - P{p.me.p.x, p.me.p.z}) * Play::turn;
        p.tick(1 / 60.f, in);
        for (auto &q : p.life.crowd.people) {
            const float d = simd_distance(P{q->p.x, q->p.z}, P{p.me.p.x, p.me.p.z});
            if (d < 1.6f && fabsf(q->p.y - p.me.p.y) < 1.2f && q->state != Person::Fallen) closest[q->id] = std::min(d, closest.count(q->id) ? closest[q->id] : 9.f);
        }
    }
    float least = 9;
    for (auto &c : closest) least = std::min(least, c.second);
    printf("the player passed %zu people in London Court in %.0f s, the closest at %.2f m\n", closest.size(), k / 60., least);
    assert(k < 60 * 80 && closest.size() > 8 && least > .36f);
    // Two people who stand by themselves are pushed: one at a walk, one at a run.
    auto &crowd = p.life.crowd;
    crowd.clear();
    crowd.limit = 0;
    for (float into : {1.6f, 4.8f}) {
        crowd.people.push_back(std::make_unique<Person>());
        Person *q = crowd.people.back().get();
        const int id = q->id = 1000001;
        q->p = V{368, s.floor.height(368, -565, s.ground.surface(368, -565) + 1), -565};
        q->state = Person::Standing;
        q->stay = 1e6f;
        const V stood = q->p;
        float tilt = 0;
        crowd.bump(id, P{1, 0}, into);
        for (int i = 0; i < 90; ++i) { crowd.update(1 / 60.f); tilt = std::max(tilt, q->sway.x); }
        const float moved = q->p.x - stood.x;
        printf("pushed at %.1f m/s: tilted %.2f rad, moved %.2f m, %s\n", into, tilt, moved, q->state == Person::Fallen ? "fell" : "stayed on their feet");
        if (into < 3) assert(q->state != Person::Fallen && tilt > .05f && tilt < .3f && moved > .05f && moved < 1.2f && fabsf(q->sway.x) < .03f);
        else assert(q->state == Person::Fallen && moved > .3f);
        crowd.clear();
    }
}

// The malls and London Court are for people on foot. A car stops before them, whatever the pedal says, and can back away.
static void checkMalls(Scene &s) {
    int posts = 0;
    for (auto &q : s.obstacles.posts) {
        if (fabsf(q.radius - .105f) > .001f) continue;
        ++posts;
        float next = 99;
        for (auto &o : s.obstacles.posts) if (&o != &q) next = std::min(next, simd_distance(o.at, q.at) - o.radius - q.radius);
        assert(next < 1.7f); // no car fits between two bollards
    }
    assert(posts > 40);
    Play p(s);
    struct Try { const char *name; P from, to; };
    for (auto &w : {Try{"London Court", {344, -503}, {353, -528}}, Try{"Hay Street Mall", {512, -591}, {440, -618}}, Try{"Murray Street Mall", {556, -713}, {480, -742}}}) {
        const P way = simd_normalize(w.to - w.from);
        double t = day + 3 * 3600;
        p.life.setClock(t);
        p.begin(V{w.from.x, s.ground.surface(w.from.x, w.from.y) + .3f, w.from.y}, yawOf(way));
        p.life.traffic.agents.clear();
        Play::Input in;
        for (int k = 0; k < 60 * 12; ++k) {
            p.life.setClock(t += 1 / 60.);
            in.pedal = k > 30 ? 1 : 0;
            p.tick(1 / 60.f, in);
            p.life.traffic.agents.clear();
            const V nose = p.life.car.world(V{0, 0, -2.f}); // the bumper may reach over the line
            assert(!Malls::at(P{nose.x, nose.z}));
        }
        const V stopped = p.life.car.p;
        assert(p.life.car.speed() < .1f && p.closed && !strcmp(p.closed, w.name));
        in.pedal = -.6f;
        for (int k = 0; k < 60 * 4; ++k) { p.life.setClock(t += 1 / 60.); p.tick(1 / 60.f, in); p.life.traffic.agents.clear(); }
        assert(simd_distance(p.life.car.p, stopped) > 2);
        printf("a car stops before %s, %.0f m on\n", w.name, simd_distance(P{stopped.x, stopped.z}, w.from));
    }
}

static void checkPlay(Scene &s) {
    Play p(s);
    p.life.setClock(day + 10.5 * 3600);
    auto &n = s.network;
    // A click anywhere on the map finds a free lane close by, on the road and facing along it.
    int asked = 0, far = 0;
    float worst = 0;
    for (size_t i = 0; i < n.links.size(); i += 7) {
        auto &l = n.links[i];
        auto at = n.on(l, l.length / 2, 3);
        if (l.flags & Network::Tunnel || !s.ground.inside(at.at.x, at.at.z, 60)) continue;
        V spot;
        float way = 0;
        ++asked;
        assert(p.life.spot(P{at.at.x, at.at.z}, yawOf(at.dir), spot, way));
        float gap = simd_distance(P{spot.x, spot.z}, P{at.at.x, at.at.z});
        worst = std::max(worst, gap);
        far += gap > 25;
        assert(fabsf(s.floor.height(spot.x, spot.z, spot.y + 1) - spot.y) < .6f);
    }
    printf("%d places asked for a free lane, %d found one more than 25 m away, the farthest at %.0f m\n", asked, far, worst);
    assert(asked > 900 && far < asked / 25);
    size_t best = 0;
    for (size_t i = 0; i < n.links.size(); ++i)
        if (n.names[size_t(n.links[i].name)] == "St Georges Terrace" && n.links[i].length > n.links[best].length * (best ? 1 : 0)) best = i;
    auto q = n.on(n.links[best], 20, n.laneOffset(n.links[best], 0));
    p.begin(q.at, yawOf(q.dir));
    p.life.traffic.agents.clear();
    Play::Input in;
    auto run = [&](float seconds, auto done) { for (float t = 0; t < seconds && !done(); t += 1 / 60.f) p.tick(1 / 60.f, in); };
    auto never = [] { return false; };
    in.pedal = .6f;
    run(3, never);
    assert(p.life.car.speed() > 6);
    in.pedal = 0;
    p.act(); // brakes to a halt, opens the door and steps out
    run(12, [&] { return p.mode == Play::Walking; });
    assert(p.mode == Play::Walking && p.life.car.speed() < .2f);
    run(1, never);
    V out = p.me.p, left_ = p.life.car.p;
    in.ahead = 1;
    run(4, never);
    float walked = simd_distance(P{out.x, out.z}, P{p.me.p.x, p.me.p.z});
    assert(walked > 3 && walked < 9 && fabsf(p.me.p.y - out.y) < 1.5f);
    run(20, [&] {
        P d = P{p.life.car.p.x, p.life.car.p.z} - P{p.me.p.x, p.me.p.z};
        p.yaw = yawOf(d) * Play::turn;
        return p.offer() == Play::GetIn;
    });
    assert(p.offer() == Play::GetIn && simd_distance(p.life.car.p, left_) < .002f); // it has not rolled away
    in.ahead = 0;
    p.act();
    run(6, [&] { return p.mode == Play::Driving; });
    assert(p.mode == Play::Driving);
    p.takeOff();
    run(3, never);
    assert(p.aerial() && p.camera().position.y > p.life.car.p.y + 20);
    p.comeDown();
    p.tick(1 / 60.f, in);
    assert(p.mode == Play::Driving);
    // Wait beside a bus stop, then board, ride and step off.
    p.life.setClock(day + 8.1 * 3600);
    p.begin(q.at, yawOf(q.dir));
    double t = day + 8.1 * 3600;
    bool aboard = false;
    for (int k = 0; k < 60 * 120 && !aboard; ++k) {
        p.life.setClock(t += 1 / 60.);
        p.tick(1 / 60.f, in);
        for (auto &a : p.life.traffic.agents) {
            if (a->trip < 0) continue;
            auto *r = p.life.transit.runOf(a->id);
            if (!r || !r->open || r->door < .95f || r->next + 3 > p.life.transit.patterns[size_t(p.life.transit.trips[size_t(r->trip)].pattern)].count) continue;
            V at = a->body.world(V{-2.3f, 0, -a->machine().length / 2 + 1.3f});
            p.mode = Play::Walking;
            p.me.p = V{at.x, s.floor.height(at.x, at.z, a->body.origin().y + 1), at.z};
            p.me.v = V{0, 0, 0};
            if (p.offer() == Play::Board) { p.act(); aboard = p.mode == Play::Riding; break; }
        }
    }
    assert(aboard);
    V start = p.camera().position;
    bool left = false;
    for (int k = 0; k < 30 * 900 && !left; ++k) { // out of the bus station and through the lights to a later stop
        p.life.setClock(t += 1 / 30.);
        p.tick(1 / 30.f, in);
        if (k > 300 && p.offer() == Play::StepOff && simd_distance(p.camera().position, start) > 80) { p.act(); left = p.mode == Play::Walking; }
    }
    assert(left);
    printf("drove, walked %.1f m in 4 s, got back in, took off, rode a bus %.0f m\n", walked, simd_distance(p.me.p, start));
    // The mixer stays within range whatever is going on.
    Mixer mixer;
    std::vector<float> sound(2 * 4800);
    float peak = 0;
    for (int k = 0; k < 40; ++k) {
        std::fill(sound.begin(), sound.end(), 0.f);
        for (int i = 0; i < 6; ++i) p.tick(1 / 60.f, in);
        mixer.add(p, sound.data(), 4800, false);
        for (float v : sound) { assert(std::isfinite(v)); peak = std::max(peak, fabsf(v)); }
    }
    assert(peak > .002f && peak < 1.5f);
}

// Both stairs of the DNA Tower can be climbed by keeping to the middle of the treads.
// Getting out of the car and in again, as seen from outside: nobody jumps from one place to another, the feet come down on
// the road and stay there while the rest of the body rises, and the door is shut in the end.
static void checkClimbing(Scene &s) {
    Play p(s);
    p.life.setClock(day + 10.5 * 3600);
    auto &n = s.network;
    size_t best = 0;
    for (size_t i = 0; i < n.links.size(); ++i)
        if (n.names[size_t(n.links[i].name)] == "St Georges Terrace" && n.links[i].length > n.links[best].length * (best ? 1 : 0)) best = i;
    auto lane = n.on(n.links[best], 20, n.laneOffset(n.links[best], 0));
    p.begin(lane.at, yawOf(lane.dir));
    p.life.traffic.agents.clear();
    p.life.crowd.clear();
    p.life.crowd.limit = 0;
    p.cockpit = p.eyes = false;
    Play::Input in;
    for (int k = 0; k < 120; ++k) p.tick(1 / 60.f, in);
    struct Pose { V head, hips, foot[2]; };
    auto pose = [&] {
        static simd_float4 rows[Figures::joints * 3];
        const Person &q = p.life.self;
        const auto &figures = p.life.figures;
        const auto &f = figures.figures[size_t(q.figure)];
        if (q.climbs) figures.climb(f, q.limbs, q.idleAt, rows);
        else figures.pose(f, q.idle, q.idleAt, q.walk, q.stride, q.moving, rows);
        auto at = [&](int j) {
            const V a = f.place[j];
            const simd_float4 *r = rows + j * 3;
            const V w{simd_dot(r[0].xyz, a) + r[0].w, simd_dot(r[1].xyz, a) + r[1].w, simd_dot(r[2].xyz, a) + r[2].w};
            const float c = cosf(q.yaw), e = sinf(q.yaw);
            return q.p + V{w.x * c - w.z * e, w.y, w.x * e + w.z * c};
        };
        return Pose{at(5), at(0), {at(14), at(24)}};
    };
    auto go = [&](Play::Mode until, const char *what) {
        Pose was = pose();
        const V seat = was.head;
        float head = 0, hips = 0, slip = 0, deep = 0;
        V down[2];
        bool stands = false;
        int k = 0;
        for (; k < 600 && p.mode != until; ++k) {
            p.tick(1 / 60.f, in);
            const Pose now = pose();
            head = std::max(head, simd_distance(now.head, was.head));
            hips = std::max(hips, simd_distance(now.hips, was.hips));
            const float t = p.climbed();
            if (t > 1.2f && t < 1.9f && p.life.self.climbs) {
                for (int i = 0; i < 2; ++i) {
                    if (!stands) down[i] = now.foot[i];
                    slip = std::max(slip, hypotf(now.foot[i].x - down[i].x, now.foot[i].z - down[i].z));
                }
                stands = true;
            }
            const float road = s.floor.height(p.life.self.p.x, p.life.self.p.z, p.life.car.origin().y + .5f);
            if (t > 2) deep = std::max(deep, fabsf(p.life.self.p.y - road));
            was = now;
        }
        printf("%s took %.1f s: the head moved at most %.1f cm in a frame, the hips %.1f cm, the feet slipped %.1f cm and stood %.1f cm off the road\n", what, k / 60., head * 100, hips * 100, slip * 100, deep * 100);
        assert(p.mode == until && stands && head < .06f && hips < .06f && slip < .10f && deep < .06f && p.life.doors[0] == 0 && p.life.doors[1] == 0);
        return simd_distance(seat, was.head);
    };
    p.act();
    const float away = go(Play::Walking, "getting out");
    const P stands{p.me.p.x, p.me.p.z};
    assert(simd_distance(stands, p.clearOf(p.side)) < .15f && away > .7f && away < 2.5f);
    for (int k = 0; k < 60; ++k) p.tick(1 / 60.f, in);
    assert(p.offer() == Play::GetIn);
    p.act();
    go(Play::Driving, "getting in");
}

static void checkTower(Scene &s) {
    auto b = std::find_if(s.buildings.begin(), s.buildings.end(), [](const Building &q) { return q.id == Landmarks::lookout; });
    assert(b != s.buildings.end());
    P c{0, 0};
    for (P p : b->rings[0]) c += p / float(b->rings[0].size());
    float lawn = s.floor.height(c.x + 4, c.y - 4, b->base + 1), best = 0;
    std::vector<Vehicle *> nobody;
    const std::vector<Bystander> alone;
    int climbs = 0;
    for (float from = 0; from < 2 * pi; from += .2f) {
        Walker w;
        w.p = V{c.x + cosf(from) * 1.65f, lawn, c.y + sinf(from) * 1.65f};
        float high = 0;
        for (int k = 0; k < 60 * 60; ++k) {
            P d = P{w.p.x, w.p.z} - c;
            float r = std::max(simd_length(d), .01f);
            Walker::Want want;
            want.go = simd_normalize(P{-d.y, d.x} / r - d / r * std::clamp((r - 1.65f) * 2, -.7f, .7f));
            w.step(s.floor, s.obstacles, nobody, alone, want, 1 / 60.f);
            high = std::max(high, w.p.y - lawn);
        }
        climbs += high > 11;
        best = std::max(best, high);
    }
    printf("climbed the DNA Tower to %.1f m, from %d of 32 places at its foot\n", best, climbs);
    assert(best > 14 && best < 15.2f); // above the lawn, which falls away from the foot
}

// Daylight is balanced as in a camera: white in the middle of the day, and warm when the sun is low.
static void checkDaylight() {
    Atmosphere air;
    auto warmth = [&](float hour) { auto d = street::daylight(air, day + hour * 3600, 0); return d.beam.x / d.beam.z; };
    float noon = warmth(12.2f), morning = warmth(9), evening = warmth(18.9f);
    printf("red over blue in the sunlight: %.2f at noon, %.2f at 9 am, %.2f before sunset\n", noon, morning, evening);
    assert(noon > 1 && noon < 1.2f && morning < 1.25f && evening > 3);
}

// The player's own car, on its springs and tyres, along random routes. Nothing may throw it about, and someone who
// presses the keys a fifth of a second late must be able to keep it in its lane.
static void checkRide(const Scene &s) {
    const Network &net = s.network;
    Dice dice(11);
    struct Way { V at; P dir; float top; };
    double metres = 0, frames = 0;
    float worst = 0;
    int kicks = 0, lost = 0;
    std::vector<float> aside;
    P where{0, 0};
    for (int route = 0; route < 90; ++route) {
        std::vector<Way> way;
        auto put = [&](const Network::Pose &q, float limit) {
            auto h = s.floor.about(q.at.x, q.at.z, q.at.y, .62f);
            if (!h.found || !h.road || !s.ground.inside(q.at.x, q.at.z, 60)) return false;
            // Nor beside the foreshore strip, whose ground comes with the baked scene.
            for (float side : {-3.f, 0.f, 3.f}) if (s.corridor(q.at.x + leftOf(q.dir).x * side, q.at.z + leftOf(q.dir).y * side)) return false;
            // Not where a lane ends beside the next, nor round the end of a median: that takes a U-turn.
            const size_t k = way.size();
            if (k && simd_distance(way[k - 1].at, q.at) > 2) return false;
            if (k > 10 && simd_dot(way[k - 10].dir, q.dir) < -.3f) return false;
            way.push_back({q.at, q.dir, limit / 3.6f});
            return true;
        };
        int link = -1, lane = 0;
        const bool deep = route < 2; // the first two go through the freeway's tunnel, one each way, between its walls
        if (deep)
            for (const auto &t : net.turns) {
                const auto &a = net.links[size_t(t.from)], &b = net.links[size_t(t.to)];
                if (a.lanes > 1 && !(a.flags & Network::Bore) && b.flags & Network::Bore && (b.length > 20) == !route) { link = t.from; lane = t.la; }
            }
        while (link < 0) {
            const int k = dice.below(int(net.links.size()));
            const auto &l = net.links[size_t(k)];
            if (l.rank >= 1 && !(l.flags & (Network::Tunnel | Network::BusOnly | Network::Service)) && l.end - l.from > 40) { link = k; lane = dice.below(l.lanes); }
        }
        float from = net.links[size_t(link)].from + 6;
        for (bool on = true; on && way.size() < (deep ? 2300 : 900);) {
            const auto &l = net.links[size_t(link)];
            std::vector<int> exits;
            for (int k : l.out) { const auto &t = net.turns[size_t(k)]; if (t.la == lane && t.kind != Network::Around && !(net.links[size_t(t.to)].flags & (Network::Tunnel | Network::BusOnly | Network::Service))) exits.push_back(k); }
            if (exits.empty()) break;
            if (deep) std::sort(exits.begin(), exits.end(), [&](int a, int b) { return net.links[size_t(net.turns[size_t(a)].to)].lanes < net.links[size_t(net.turns[size_t(b)].to)].lanes; }), exits.erase(exits.begin(), exits.end() - 1);
            const auto &t = net.turns[size_t(exits[size_t(dice.below(int(exits.size())))])];
            for (float u = from; on && u < t.leave; u += 1) on = put(net.lane(l, u, lane), float(l.limit));
            for (float u = 0; on && u < t.length; u += 1) on = put(net.through(t, u), float(l.limit));
            link = t.to; lane = t.lb; from = t.into;
        }
        const int n = int(way.size());
        if (n < 60) continue;
        // Slow down in time for a bend and speed up again once the wheel is straight.
        for (int i = 3; i + 3 < n; ++i) {
            const float turned = fabsf(remainderf(yawOf(way[size_t(i + 3)].dir) - yawOf(way[size_t(i - 3)].dir), 2 * pi)) / 6;
            if (turned > .004f) for (int k = std::max(0, i - 4); k < std::min(n, i + 3); ++k) way[size_t(k)].top = std::min(way[size_t(k)].top, sqrtf(2.2f / turned));
        }
        for (int i = n - 2; i >= 0; --i) way[size_t(i)].top = std::min(way[size_t(i)].top, sqrtf(way[size_t(i + 1)].top * way[size_t(i + 1)].top + 3.4f));
        for (int i = 1; i < n; ++i) way[size_t(i)].top = std::min(way[size_t(i)].top, sqrtf(way[size_t(i - 1)].top * way[size_t(i - 1)].top + 2.4f));
        Physics physics;
        physics.floor = &s.floor;
        Obstacles things = {}; // the road alone
        if (deep) things = s.obstacles;
        else things.finish(0, 0, 8, 8);
        physics.things = &things;
        Vehicle c;
        const Machine &m = fleet()[Sedan];
        const float nose = -m.hubs.front().at.z, base = m.hubs.back().at.z + nose;
        const float level = s.floor.about(way[3].at.x, way[3].at.z, way[3].at.y, .62f).y;
        c.place(m, V{way[3].at.x, level, way[3].at.z}, yawOf(way[3].dir), atanf(way[8].at.y - way[3].at.y) / 5);
        c.wake();
        std::vector<Vehicle *> all{&c};
        std::vector<float> asked;
        int i = 3, held = 0;
        const int lostBefore = lost;
        double inside = 0;
        for (int frame = 0; frame < 60 * (deep ? 160 : 90); ++frame) {
            const V f = c.world(V{0, 0, -nose});
            const P F{f.x, f.z};
            while (i + 1 < n && simd_dot(F - P{way[size_t(i)].at.x, way[size_t(i)].at.z}, way[size_t(i)].dir) > .5f) ++i;
            const float v = std::max(0.f, c.speed()), off = simd_dot(F - P{way[size_t(i)].at.x, way[size_t(i)].at.z}, leftOf(way[size_t(i)].dir));
            const int look = std::min(n - 1, i + int(v * .4f + 1.5f));
            if (look + 14 >= n) break;
            if (fabsf(off) > 4) { ++lost; break; }
            const float want = remainderf(yawOf(way[size_t(look)].dir) + atan2f(1.2f * off, v + 2) - c.q.yaw(), 2 * pi);
            const float firm = atanf(6.6f * base * (1 / std::max(1.f, v * v) + 1 / 1800.f));
            const float limit = std::min(m.lock, firm), dead = .035f + .03f * limit;
            asked.push_back(std::clamp(want, -limit, limit));
            const float gap = asked[size_t(std::max(0, frame - 12))] - c.wheelAngle;
            if (held > 0) --held;
            else {
                const bool away = gap * c.wheelAngle < 0 && fabsf(c.wheelAngle) > dead; // letting go may be enough
                const float key = fabsf(gap) < (away ? dead * 4 : dead) ? 0 : gap > 0 ? 1 : -1;
                if (key != c.steer) held = 5;
                c.steer = key;
            }
            aside.push_back(fabsf(off));
            c.pedal = std::clamp((way[size_t(i)].top - v) * .5f, -.6f, .6f);
            const V before = c.v;
            physics.advance(all, 1 / 60.f);
            metres += v / 60;
            inside += s.tunnel.at(c.p).inside ? v / 60 : 0;
            if (frame < 60) continue;
            ++frames;
            const float up = fabsf(c.v.y - before.y) * 60;
            if (up > worst) { worst = up; where = {c.p.x, c.p.z}; }
            kicks += up > 14;
            assert(c.q.turn(V{0, 1, 0}).y > .8f);
        }
        if (deep) {
            printf("through the tunnel: %.0f m of it, now at %.0f, %.0f at %.0f km/h\n", inside, c.p.x, c.p.z, c.speed() * 3.6f);
            assert(inside > 1560 && !s.tunnel.at(c.p).inside && lost == lostBefore);
        }
    }
    std::sort(aside.begin(), aside.end());
    const float often = aside[aside.size() * 95 / 100];
    printf("drove the car with keys for %.0f km: at most %.1f m/s2 up or down, near %.0f, %.0f; %d of %.0f frames over 14\n", metres / 1000, worst, where.x, where.y, kicks, frames);
    printf("95%% of the way within %.2f m of the line, lost it on %d of 90 routes\n", often, lost);
    assert(metres > 30e3 && kicks < 6 && worst < 30 && lost < 3 && often < 1.2f);
}

int main() {
    checkPhysics();
    checkSteering();
    checkWheels();
    checkDaylight();
    Scene s;
    Mesh solid, marks, fine;
    s.build(solid, marks, fine, {});
    s.survey(solid.data(), solid.size());
    checkMesh("solid", solid);
    checkMesh("marks", marks);
    checkMesh("fine", fine);
    Levelling levelling(s.network, s.ground, s.ways, s.floor);
    checkMesh("ramps", levelling.wedges);
    levelling.lift(marks.data(), marks.size());
    checkRoads(s, solid);
    const Mesh drawn[] = {std::move(solid), std::move(marks), std::move(fine)};
    checkTunnel(s, drawn, 3);
    checkRide(s);
    checkSignals(s);
    checkHeads(s, drawn[1]);
    checkTraffic(s);
    checkMotion(s);
    checkBlockage(s);
    checkTimetable(s);
    checkPeople(s);
    checkTower(s);
    checkCrowd(s);
    checkComings(s);
    checkMeeting(s);
    checkMalls(s);
    checkPlay(s);
    checkClimbing(s);
    puts("Street layer passed.");
}
