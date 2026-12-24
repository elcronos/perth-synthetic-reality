#pragma once
#include "street_scene.hpp"
#include "street_people.hpp"
#include "street_vehicles.hpp"
#include <array>
#include <map>

namespace street {
// Everything that moves in the live street mode: the player's car, traffic, buses and parked cars,
// sharing one physics world.
class Life {
  public:
    Scene &scene;
    Physics physics;
    Traffic traffic;
    Pack timetable{"streets/timetable.gz"};
    Transit transit{timetable, traffic};
    Pack figurePack{"streets/people.gz"}, pathPack{"streets/footways.gz"};
    Figures figures{figurePack};
    Crowd crowd{pathPack, figures, traffic, transit, scene.floor, scene.ground, scene.obstacles};
    Vehicle car;
    int carModel = Sedan;
    V carColour{.47f, .062f, .038f};
    struct Parked { Vehicle body; int type; V colour; };
    std::vector<Parked> parked;
    float doors[2] = {0, 0};     // the player's right and left doors, 0 to 1
    bool occupied = true, lights = false, braking = false;
    double now = 0;              // Unix time on the street clock
    float day = 0;               // seconds since midnight in Perth
    int weekday = 0;             // 0 Sunday
    bool holiday = false;
    float night = 0;
    bool person = false;         // the player is on foot
    int pilot = 0;               // agent that drives the player's car, or 0
    int ridden = 0;              // bus with the player on board, or 0
    float sight = 620;           // how far away vehicles are still drawn
    V personAt{0, 0, 0}, personV{0, 0, 0};
    P personWish{0, 0};          // where the player wants to walk, even if somebody is in the way

    explicit Life(Scene &s) : scene(s), traffic(s.network, s.signals, s.floor) {
        physics.floor = &s.floor;
        physics.things = &s.obstacles;
        traffic.things = &s.obstacles;
        car.id = 0;
    }
    void setClock(double unix) {
        now = unix;
        double local = unix + 8 * 3600;
        long d = long(floor(local / 86400));
        day = float(local - double(d) * 86400);
        weekday = int((d + 4) % 7);
        holiday = publicHoliday(d);
        night = smooth01((.05f - sunDirection(unix).y) / .10f);
        transit.setClock(unix);
        // Counts are for an average weekday; the hour's share sets how busy it is now.
        traffic.density = Traffic::share(weekday, holiday, day / 3600);
        crowd.hour = day / 3600;
        crowd.cold = .5f - .5f * cosf(2 * pi * (float(fmod(double(d), 365.2425) / 365.2425) - .05f));
        crowd.weekend = holiday || weekday == 0 || weekday == 6;
        scene.signals.update(fmod(local, 86400. * 7));
    }
    // Put the player's car on the road, facing yaw, and fill the streets around it.
    void begin(V at, float yaw) {
        placeCar(at, yaw);
        traffic.viewer = P{at.x, at.z};
        traffic.look = heading(yaw);
        traffic.clear();
        transit.runs.clear();
        transit.restart();
        hazards(true);
        transit.update(0);
        traffic.populate();
        traffic.rehearse(9);
        crowd.viewer = traffic.viewer;
        crowd.look = traffic.look;
        crowd.clear();
        crowd.populate();
    }
    // The free place on a lane nearest to a point, going the way of yaw where the street allows it. at gets the
    // middle of the car on the road and way its heading. Returns false when no street is near.
    bool spot(P want, float yaw, V &at, float &way) const {
        const Network &net = scene.network;
        const P face = heading(yaw);
        float best = 250;
        for (auto &l : net.links) {
            if (l.flags & Network::Tunnel || l.length < 9) continue;
            V mid = net.points[size_t(l.first + l.count / 2)];
            if (fabsf(mid.x - want.x) > l.length + best || fabsf(mid.z - want.y) > l.length + best) continue;
            // The nearest point of the link, then a car's length or two to either side in case that one is taken.
            float near = 0, gap = 1e9f;
            for (int k = l.first; k + 1 < l.first + l.count; ++k) {
                P a{net.points[size_t(k)].x, net.points[size_t(k)].z}, e = P{net.points[size_t(k + 1)].x, net.points[size_t(k + 1)].z} - a;
                float u = std::clamp(simd_dot(want - a, e) / std::max(1e-4f, simd_length_squared(e)), 0.f, 1.f), d = simd_distance(a + e * u, want);
                if (d < gap) { gap = d; near = net.along[size_t(k)] + u * (net.along[size_t(k + 1)] - net.along[size_t(k)]); }
            }
            float ends = std::min(7.f, l.length * .35f), extra = l.flags & (Network::BusOnly | Network::Motorway) ? 14 : l.flags & (Network::Service | Network::Bridge) ? 6 : 0;
            for (float shift : {0.f, 7.f, -7.f, 14.f, -14.f})
                for (int lane = 0; lane < std::max(1, l.lanes); ++lane) {
                    auto pose = net.lane(l, std::clamp(near + shift, ends, l.length - ends), lane);
                    float score = simd_distance(P{pose.at.x, pose.at.z}, want) + (1 - simd_dot(pose.dir, face)) * 5 + extra;
                    if (score >= best || !scene.ground.inside(pose.at.x, pose.at.z, 12) || !clear(pose)) continue;
                    best = score;
                    at = pose.at;
                    way = yawOf(pose.dir);
                }
        }
        return best < 250;
    }
    // True where a car fits on the road: no wall, post or drop within its outline.
    bool clear(const Network::Pose &pose) const {
        P c{pose.at.x, pose.at.z}, f = pose.dir, l = leftOf(f);
        for (float along : {-2.2f, 0.f, 2.2f}) {
            auto h = scene.floor.under(c.x + f.x * along, c.y + f.y * along, pose.at.y + 1, 0);
            if (!h.found || fabsf(h.y - pose.at.y - along * pose.grade) > .5f) return false;
        }
        bool free = true;
        auto inside = [&](P p, float more) { p -= c; return fabsf(simd_dot(p, f)) < 2.6f + more && fabsf(simd_dot(p, l)) < 1.15f + more; };
        scene.obstacles.near(c, 4, [&](const Obstacles::Wall &w, int) {
            if (w.low > pose.at.y + 1.6f || w.high < pose.at.y + .1f) return;
            for (float u = 0; u <= 1.001f; u += .5f / std::max(.5f, simd_distance(w.a, w.b))) free &= !inside(w.a + (w.b - w.a) * u, .1f);
        }, [&](const Obstacles::Post &p, int) { free &= p.high < pose.at.y || !inside(p.at, p.radius); });
        return free;
    }
    void placeCar(V at, float yaw) {
        auto h = scene.floor.under(at.x, at.z, at.y + 1.2f, .5f);
        V n = h.found ? h.normal : V{0, 1, 0};
        P f = heading(yaw), l = leftOf(f);
        // Rest on the slope of the road.
        float pitch = -asinf(std::clamp(n.x * f.x + n.z * f.y, -.4f, .4f)), roll = asinf(std::clamp(n.x * l.x + n.z * l.y, -.3f, .3f));
        car.place(fleet()[size_t(carModel)], V{at.x, h.found ? h.y : at.y, at.z}, yaw, pitch, roll);
        car.dynamic = false;
        car.wake();
        car.dents.clear();
        car.health = 1;
        car.pull = 0;
        car.gear = 1;
        car.wheelAngle = car.wheelRate = car.steer = car.pedal = 0;
        car.handbrake = false;
    }
    void addParked(P at, float yaw, int seed) {
        Dice d(uint32_t(seed) * 31u + 5u);
        float r = d();
        Parked q;
        q.type = r < .36f ? Sedan : r < .68f ? Crossover : r < .82f ? Wagon : r < .94f ? Ute : Van;
        q.colour = carPaint(seed + 4000);
        auto h = scene.floor.under(at.x, at.y, 200, 0);
        if (!h.found) return;
        P f = heading(yaw), l = leftOf(f);
        q.body.place(fleet()[size_t(q.type)], V{at.x, h.y, at.y}, yaw, -asinf(std::clamp(h.normal.x * f.x + h.normal.z * f.y, -.3f, .3f)), asinf(std::clamp(h.normal.x * l.x + h.normal.z * l.y, -.2f, .2f)));
        q.body.id = 100000 + seed;
        for (size_t i = 0; i < 4; ++i) q.body.wheels[i].angle = d() * 6;
        parked.push_back(std::move(q));
    }
    void step(float dt, P viewer, P look) {
        traffic.viewer = viewer;
        traffic.look = look;
        hazards(occupied);
        transit.ridden = ridden;
        transit.update(dt);
        traffic.update(dt);
        follow();
        crowd.viewer = viewer;
        crowd.look = look;
        crowd.others.clear();
        if (person) crowd.others.push_back({P{personAt.x, personAt.z}, P{personV.x, personV.z}, personWish, personAt.y});
        crowd.update(dt);
        // Only things near something dynamic can collide.
        moving.clear();
        physics.joints.clear();
        std::vector<V> hot{car.p};
        for (auto &a : traffic.agents) if (a->wrecked) hot.push_back(a->body.p);
        for (auto &p : parked) if (p.body.dynamic) hot.push_back(p.body.p);
        auto close = [&](const Vehicle &v) {
            for (V h : hot) if (simd_distance_squared(h, v.p) < 34 * 34) return true;
            return v.dynamic;
        };
        moving.push_back(&car);
        for (auto &a : traffic.agents) if (close(a->body)) {
            if (a->own) { moving.erase(moving.begin()); moving.insert(moving.begin(), &a->body); continue; }
            moving.push_back(&a->body);
            if (a->joined) {
                moving.push_back(&a->rear);
                physics.joints.push_back({&a->body, &a->rear, V{0, .6f, a->machine().length / 2 + .15f}, V{0, .6f, -fleet()[Trailer].length / 2 - .15f}});
            }
        }
        for (auto &p : parked) if (close(p.body)) moving.push_back(&p.body);
        physics.advance(moving, dt);
        // Wrecks and nudged parked cars go back to sleep once they stop.
        for (auto &p : parked) {
            if (!p.body.dynamic) continue;
            p.body.handbrake = true;
            if (simd_length_squared(p.body.v) < .0009f && simd_length_squared(p.body.w) < .0009f) { p.body.dynamic = false; p.body.inverse = 0; p.body.inertia = V{0, 0, 0}; p.body.v = p.body.w = V{0, 0, 0}; }
        }
    }

    // Vehicles whose sides a person near a point could touch.
    std::vector<Vehicle *> bodiesNear(V at, float reach) {
        std::vector<Vehicle *> out;
        auto take = [&](Vehicle &v) { if (v.machine && simd_distance(v.p, at) < reach + v.machine->length / 2) out.push_back(&v); };
        take(car);
        for (auto &a : traffic.agents) { take(a->body); if (a->joined) take(a->rear); }
        for (auto &p : parked) take(p.body);
        return out;
    }

    // What to draw this frame -----------------------------------------------------------------------
    struct Cast { int model, lod; size_t first, count; bool own; };
    std::vector<Actor> actors;
    std::vector<int> boards;     // headsign of each actor, or -1
    std::vector<Cast> groups;
    struct Shade { simd_float4 pose, bulk; float d2; };
    std::vector<Shade> shades; // footprints, nearest first
    bool showCar = true;
    float window = 0; // how far the driver's window is down
    // People: instances by figure and level of detail, and the joints they share.
    std::vector<Body2> bodies;
    std::vector<simd_float4> bones;
    // Levels of detail 0 to 2, then 3 and 4: the finest with its triangles split in 2 and 3, for whoever stands close by.
    struct Group { int figure, lod; size_t first, count; };
    std::vector<Group> troupe;
    std::array<float, 64> nearest{}; // distance to the nearest person of each figure
    std::array<int, 64> wardrobe{};  // where the renderer keeps their clothes at full size, counted from 1
    Person self;                 // the player, when seen from outside
    // The driver and passengers of the bus being ridden. Other buses show theirs through the glass.
    struct Rider { Person who; V seat; bool back; };
    std::vector<Rider> aboard;
    int seatedOn = 0;
    int mySeat = -1;             // index in busSeats, kept free for the player
    void seat() {
        const Agent *a = nullptr;
        for (auto &b : traffic.agents) if (b->id == ridden && ridden) a = b.get();
        if (!a) { aboard.clear(); seatedOn = 0; return; }
        int kind = a->type - BusClass;
        if (seatedOn != ridden) {
            seatedOn = ridden;
            aboard.clear();
            Dice d(uint32_t(a->trip + 1) * 7919u + 3u); // each departure has its own passengers
            // Fuller at the peaks, thinner late at night.
            float hour = day / 3600, full = std::clamp(.12f + .55f * std::max(expf(-powf((hour - 8.1f) / 1.3f, 2)), expf(-powf((hour - 17.1f) / 1.6f, 2))) + (hour > 6 && hour < 20 ? .16f : 0), .06f, .72f);
            auto put = [&](V at, bool back, int figure) {
                Rider r;
                r.seat = at; r.back = back;
                r.who.figure = figure;
                r.who.idle = Figures::Sit;
                r.who.idleAt = d() * 60;
                r.who.seed = d();
                r.who.height = figures.figures[size_t(figure)].woman ? .97f : 1;
                r.who.lean = -1; // tells the shader that this one sits inside
                aboard.push_back(r);
            };
            put(build::busDriver(kind), false, 14 + d.below(8));
            for (int half = 0; half < (a->joined ? 2 : 1); ++half) {
                auto seats = build::busSeats(half ? 2 : kind);
                for (size_t i = 0; i < seats.size(); ++i)
                    if ((half || int(i) != mySeat) && d() < full) put(seats[i], half, d.below(int(figures.figures.size())));
            }
        }
        for (auto &r : aboard) {
            const Vehicle &body = r.back ? a->rear : a->body;
            r.who.p = body.world(r.seat);
            r.who.yaw = body.q.yaw();
            r.who.idleAt += .15f;
        }
    }
    bool showSelf = false;
    void castPeople(V eye) {
        struct Item { int key; Person *q; };
        static thread_local std::vector<Item> items;
        items.clear();
        bodies.clear();
        bones.clear();
        troupe.clear();
        auto add = [&](Person &q) {
            float d = simd_distance(q.p, eye);
            if (d > 330) return;
            items.push_back({q.figure * 8 + (d < 2.4f ? 4 : d < 5 ? 3 : d < 13 ? 0 : d < 45 ? 1 : 2), &q});
            nearest[size_t(q.figure)] = std::min(nearest[size_t(q.figure)], d);
        };
        nearest.fill(1e9f);
        for (auto &q : crowd.people) add(*q);
        if (showSelf) add(self);
        seat();
        for (auto &q : aboard) add(q.who);
        std::sort(items.begin(), items.end(), [](const Item &a, const Item &b) { return a.key < b.key; });
        bones.resize(items.size() * Figures::joints * 3);
        for (size_t i = 0; i < items.size(); ++i) {
            Person &q = *items[i].q;
            if (troupe.empty() || troupe.back().figure * 8 + troupe.back().lod != items[i].key) troupe.push_back({items[i].key / 8, items[i].key % 8, i, 0});
            ++troupe.back().count;
            int go = q.running > .5f ? int(Figures::Run) : q.walk;
            simd_float4 *rows = &bones[i * Figures::joints * 3];
            if (q.climbs) figures.climb(figures.figures[size_t(q.figure)], q.limbs, q.idleAt, rows);
            else figures.pose(figures.figures[size_t(q.figure)], q.idle, q.idleAt, go, q.stride, q.moving, rows);
            if (simd_length_squared(q.sway) > 4e-6f) { // somebody who was pushed leans over their feet
                const float c = cosf(q.yaw), s = sinf(q.yaw), x = q.sway.x * c + q.sway.y * s, z = q.sway.y * c - q.sway.x * s;
                for (int j = 0; j < Figures::joints; ++j) {
                    simd_float4 *r = rows + j * 3;
                    const simd_float4 a = r[0], b = r[1], e = r[2];
                    r[0] = a + b * x; r[1] = b - a * x - e * z; r[2] = e + b * z;
                }
            }
            bodies.push_back({simd_float4{q.p.x, q.p.y, q.p.z, q.yaw}, simd_float4{float(q.figure + 64 * wardrobe[size_t(q.figure)] + 1024 * figures.figures[size_t(q.figure)].uniform), float(i * Figures::joints * 3), q.lean, floorf(q.seed * 999) + q.height * .5f}, {}});
            auto &b = bodies.back();
            b.was = q.drawn.w > 100 || simd_distance(q.drawn.xyz, b.place.xyz) > 3 ? b.place : q.drawn;
            q.drawn = b.place;
        }
    }
    void cast(V eye, float clock) {
        castPeople(eye);
        struct Item { int key; Actor a; int board; bool own; };
        static thread_local std::vector<Item> items;
        items.clear();
        shades.clear();
        bool blink = fmodf(clock, .74f) < .40f;
        auto add = [&](const Vehicle &v, int type, V paint, V accent, float seed, int flags, simd_float4 open, int board = -1, bool own = false) {
            float d = simd_distance(v.p, eye);
            if (d > sight) return;
            bool big = type >= Truck;
            int lod = d < (big ? 46 : 30) ? 0 : d < (big ? 170 : 115) ? 1 : 2;
            Item it;
            it.key = own ? -1 : type * 4 + lod;
            it.board = board;
            it.own = own;
            it.a = actor(v, paint, accent, seed, flags, open);
            auto &was = drawn[v.id]; // the back half of an articulated bus has the number of the front, below zero
            bool jump = simd_distance(was.first.xyz, it.a.place.xyz) > 8;
            it.a.was = jump ? it.a.place : was.first;
            it.a.wasTurn = jump ? it.a.turn : was.second;
            was = {it.a.place, it.a.turn};
            items.push_back(it);
            if (d < 130) {
                P f = simd_normalize(P{v.forward().x, v.forward().z} + P{1e-6f, 0});
                V o = v.origin();
                // Matches the older car list: x, z, cosine and sine of the heading.
                shades.push_back({simd_float4{o.x, o.z, -f.y, f.x}, simd_float4{v.machine->width / 2, v.machine->length / 2, flags & HeadOn ? 1.f : 0.f, o.y}, d * d});
            }
        };
        auto lamps = [&](bool on, bool brake, int way, bool back) {
            int f = Occupied | (on ? HeadOn : 0) | (brake ? BrakeOn : 0) | (back ? ReverseOn : 0);
            if (blink) f |= way == 2 ? LeftOn | RightOn : way < 0 ? LeftOn : way > 0 ? RightOn : 0;
            return f;
        };
        const bool dark = night > .15f;
        auto dim = [&](const Vehicle &v) { return dark || scene.tunnel.at(v.p).inside; }; // lamps come on by themselves
        if (showCar) {
            int f = lamps((lights || dim(car)) && car.engineOn, braking && car.engineOn, 0, car.gear < 0 && car.engineOn && car.speed() < -.1f);
            if (!occupied) f &= ~Occupied;
            add(car, carModel, carColour, V{1, 1, 1}, .372f, f | Mine, simd_float4{smooth01(doors[0]), smooth01(doors[1]), smooth01(window), 0}, -1, true);
        }
        for (auto &a : traffic.agents) {
            if (a->own) continue;
            float seed = float(mix32(uint32_t(a->id)) & 0xffff) / 65536;
            const bool lit = dim(a->body);
            int f = lamps(lit, a->braking, a->signalling, a->v < 0);
            V paint = carPaint(a->paint), accent{1, 1, 1};
            simd_float4 open{0, 0, 0, 0};
            int board = -1;
            if (a->type >= BusClass) {
                f |= lit ? CabinOn : 0;
                paint = V{.70f, .72f, .745f};
                accent = V{.05f, .53f, .30f};
                if (a->paint) { paint = V{float(a->paint >> 16 & 255), float(a->paint >> 8 & 255), float(a->paint & 255)} / 255; accent = V{.93f, .93f, .93f}; }
                if (a->id == ridden) f |= Boarded;
                board = transit.empty;
                if (auto *r = transit.runOf(a->id)) { open.z = open.w = smooth01(r->door); board = transit.trips[size_t(r->trip)].head; }
            } else if (a->type == Truck) paint = seed < .7f ? V{.93f, .93f, .92f} : carPaint(a->paint);
            add(a->body, a->type, paint, accent, seed, f, open, board);
            if (a->joined) add(a->rear, Trailer, paint, accent, seed + .1f, f, open, board);
        }
        for (auto &p : parked) add(p.body, p.type, p.colour, V{1, 1, 1}, float(mix32(uint32_t(p.body.id)) & 0xffff) / 65536, p.body.dynamic && blink ? LeftOn | RightOn : 0, simd_float4{0, 0, 0, 0});
        std::sort(items.begin(), items.end(), [](const Item &a, const Item &b) { return a.key < b.key; });
        actors.clear();
        boards.clear();
        groups.clear();
        int last = -2;
        for (auto &i : items) {
            if (i.key != last) groups.push_back({i.own ? carModel : i.key / 4, i.own ? 0 : i.key % 4, actors.size(), 0, i.own});
            last = i.key;
            actors.push_back(i.a);
            boards.push_back(i.board);
            ++groups.back().count;
        }
        size_t n = std::min<size_t>(shades.size(), 24);
        std::partial_sort(shades.begin(), shades.begin() + long(n), shades.end(), [](const Shade &a, const Shade &b) { return a.d2 < b.d2; });
        shades.resize(n);
    }
    std::map<int, std::pair<simd_float4, simd_float4>> drawn; // where the last frame showed each vehicle
    static Actor actor(const Vehicle &v, V paint, V accent, float seed, int flags, simd_float4 open) {
        Actor a{};
        V o = v.origin();
        a.place = simd_float4{o.x, o.y, o.z, v.wheelAngle};
        a.turn = simd_float4{v.q.x, v.q.y, v.q.z, v.q.w};
        a.paint = simd_float4{paint.x, paint.y, paint.z, float(flags)};
        a.accent = simd_float4{accent.x, accent.y, accent.z, seed};
        for (size_t i = 0; i < std::min<size_t>(4, v.wheels.size()); ++i) { a.spin[int(i)] = v.wheels[i].angle; a.drop[int(i)] = v.wheels[i].squash; a.rate[int(i)] = fabsf(v.wheels[i].spin); }
        a.open = open;
        for (size_t i = 0; i < std::min<size_t>(4, v.dents.size()); ++i) {
            const Dent &d = v.dents[i];
            a.dentAt[i] = simd_float4{d.at.x, d.at.y, d.at.z, d.radius};
            a.dentBy[i] = simd_float4{d.push.x, d.push.y, d.push.z, 0};
        }
        return a;
    }
    // Western Australian public holidays while the timetable is valid, as days since 1970.
    static bool publicHoliday(long d) {
        static const long list[] = {20812, 20815, 20819, 20844, 20878}; // 25 and 28 Dec 2026, 1 and 26 Jan, 1 Mar 2027
        return std::find(std::begin(list), std::end(list), d) != std::end(list);
    }

    // Hand the player's car to the traffic model, which keeps lanes, signals and distance.
    bool engage() {
        const float yaw = car.q.yaw(), high = car.p.y;
        auto n = scene.network.nearest(P{car.p.x, car.p.z}, 12, &yaw, &high);
        if (n.link < 0) return false;
        const auto &l = scene.network.links[size_t(n.link)];
        int lane = 0;
        for (int k = 1; k < l.lanes; ++k) if (fabsf(scene.network.laneAt(l, n.s, k) - n.side) < fabsf(scene.network.laneAt(l, n.s, lane) - n.side)) lane = k;
        Agent *a = traffic.add(carModel, n.link, lane, n.s);
        a->own = true;
        a->body.id = 0;
        a->keen = 1;
        a->headway = 1.5f;
        a->v = std::max(0.f, car.speed());
        a->side = n.side - scene.network.laneAt(l, n.s, lane);
        a->body.wheels = car.wheels;
        // Take over exactly where and how the car is, and ease onto the lane from there.
        const Machine &m = *car.machine;
        V rear = car.world(V{0, 0, m.hubs.back().at.z}), at = car.origin();
        a->axle = P{rear.x, rear.z};
        a->yaw = yaw;
        a->slope = std::clamp(tanf(remainderf(yawOf(scene.network.on(l, n.s, 0).dir) - yaw, 2 * pi)), -.8f, .8f);
        a->spin = -car.w.y;
        a->body.wheelAngle = car.wheelAngle;
        a->body.travelled = car.travelled;
        a->high = {at.y, car.v.y};
        a->nose = {car.q.pitch(), 0};
        a->lean = {car.q.roll(), 0};
        a->placed = a->standing = true;
        pilot = a->id;
        traffic.plan(*a);
        return true;
    }
    void release() {
        if (!pilot) return;
        std::erase_if(traffic.agents, [&](const auto &a) { return a->own; });
        pilot = 0;
        car.dynamic = false;
        car.wake();
        car.gear = std::clamp(int(car.speed() / 7) + 1, 1, 6);
    }
    Agent *driver() const { for (auto &a : traffic.agents) if (a->own) return a.get(); return nullptr; }

  private:
    void follow() {
        if (!pilot) return;
        Agent *a = driver();
        if (!a) { pilot = 0; car.dynamic = false; car.wake(); return; }
        auto wheels = a->body.wheels;
        car.p = a->body.p; car.q = a->body.q; car.v = a->body.v; car.w = a->body.w;
        car.wheels = wheels;
        for (auto &w : car.wheels) { w.grounded = true; w.skid = 0; }
        car.wheelAngle = a->body.wheelAngle;
        car.wheelRate = 0;
        car.travelled = a->body.travelled;
        car.dynamic = false;
        car.inverse = 0;
        car.inertia = V{0, 0, 0};
        braking = a->braking;
        // The gauges still need a gearbox.
        float speed = std::max(0.f, a->v);
        car.gear = speed < 5 ? 1 : speed < 10 ? 2 : speed < 15 ? 3 : speed < 21 ? 4 : speed < 28 ? 5 : 6;
        const Machine &m = *car.machine;
        float turn = speed / m.hubs[0].radius * m.gears[car.gear - 1] * m.final * 9.549f;
        car.rpm += (std::max(820.f, turn + std::max(0.f, a->a) * 260) - car.rpm) * .08f;
        if (a->body.dynamic || a->wrecked) { // knocked off course: the player gets the wheel back
            Vehicle hit = a->body;
            std::erase_if(traffic.agents, [&](const auto &b) { return b->own; });
            pilot = 0;
            car.v = hit.v; car.w = hit.w;
            car.wake();
        }
    }
    std::vector<Vehicle *> moving;
    void hazards(bool driving) {
        traffic.hazards.clear();
        auto put = [&](const Vehicle &v, int owner, float patience = 2) {
            V f = v.forward();
            traffic.hazards.push_back({{v.p.x, v.p.z}, {v.v.x, v.v.z}, v.machine->width / 2, v.machine->length, yawOf(simd_normalize(P{f.x, f.z} + P{1e-6f, 0})), owner, patience, v.p.y});
        };
        if (car.machine && !pilot) put(car, 0, driving ? 9 : 2);
        for (auto &a : traffic.agents) if (a->wrecked) put(a->body, a->id);
        for (auto &p : parked) if (p.body.travelled != 0 || p.body.dynamic) put(p.body, p.body.id);
        if (person) traffic.hazards.push_back({{personAt.x, personAt.z}, {personV.x, personV.z}, .35f, .7f, 0, -1, 5, personAt.y});
        // Drivers brake for everybody who is on the road.
        for (auto &q : crowd.people) if (q->gate >= 0 && q->stuck < 4 && !q->inside && q->state != Person::Standing) traffic.hazards.push_back({{q->p.x, q->p.z}, q->v, .35f, .7f, 0, q->exposed ? -2 : -3, 12, q->p.y});
    }
};
} // namespace street
