#pragma once
#include "street_physics.hpp"
#include "street_signals.hpp"
#include <functional>
#include <memory>
#include <map>

namespace street {
// The fleet: machines by class. The meshes in street_vehicles.hpp follow the same order.
enum Class { Sedan, Crossover, Wagon, Ute, Van, Truck, BusClass, Bendy, Trailer, Classes };
inline const std::vector<Machine> &fleet() {
    static const std::vector<Machine> m = [] {
        std::vector<Machine> v(Classes);
        // The wheels stand where the meshes have them, or they would turn about a point beside their middle.
        auto axles = [](Machine &m, float front, float rear) { for (auto &h : m.hubs) h.at.z = h.at.z < 0 ? front : rear; };
        v[Sedan] = car(4.72f, 1.84f, 1.46f, 1520, 135000, 235, 2.88f, .344f, 1.65f);
        v[Crossover] = car(4.60f, 1.86f, 1.62f, 1640, 130000, 240, 2.88f, .372f, 1.72f);
        v[Wagon] = car(4.78f, 1.84f, 1.50f, 1590, 135000, 235, 2.88f, .344f, 1.65f);
        v[Ute] = car(5.36f, 1.90f, 1.80f, 2100, 150000, 480, 3.22f, .39f, 1.72f);
        v[Van] = car(5.25f, 1.96f, 2.02f, 2050, 120000, 400, 3.20f, .35f, 1.55f);
        v[Truck] = car(8.2f, 2.42f, 3.25f, 7800, 180000, 800, 4.5f, .47f, 1.80f);
        axles(v[Ute], -1.51f, 1.71f);
        axles(v[Van], -1.68f, 1.52f);
        axles(v[Truck], -2.98f, 1.52f);
        v[Truck].cg = 1.1f; v[Truck].grip = .82f; v[Truck].final = 5.2f; v[Truck].rate = 7800 * 18; v[Truck].boxes = {{{0, 1.35f, 0}, {1.21f, .95f, 4.1f}}, {{0, 2.7f, .8f}, {1.2f, .5f, 3.2f}}};
        v[BusClass] = coach(12.5f, 12500, 3.55f, 2.75f);
        v[Bendy] = coach(10.6f, 11500, 2.85f, 2.55f);
        v[Trailer] = coach(7.2f, 6000, 1.0f, 1.95f);
        v[Ute].grip = .94f; v[Van].grip = .92f;
        return v;
    }();
    return m;
}

// Something in the road that is not in the lane lists. patience: seconds before others steer round it.
struct Hazard {
    P at; P v; float half, length, yaw; int owner; float patience = 2, y = -99;
    // On the same street as something at that height, not on a bridge over it or in the tunnel below.
    bool level(float height) const { return y < -90 || fabsf(y - height) < 3.5f; }
};

// A damped spring that follows a moving value.
struct Spring {
    float x = 0, v = 0;
    void follow(float to, float drift, float stiff, float damp, float dt) {
        v += (stiff * stiff * (to - x) + 2 * damp * stiff * (drift - v)) * dt;
        x += v * dt;
    }
};

struct Agent {
    int id = 0, type = 0, paint = 0;
    // Where it is on the network: a link and lane, or a movement through a junction. Then the movements to follow.
    int link = -1, lane = 0, turn = -1, next = -1, later = -1;
    float s = 0, v = 0, a = 0, want = 0;   // its middle in metres along, speed, acceleration, and what the driver asks for
    float side = 0, slope = 0;             // metres left of its line, and how that changes for each metre driven
    float wait = 0, dwell = 0, hold = 0;   // hold: indicating before it moves across
    float round = 0, roundTo = 0;          // passing something that stands in the lane: how far aside, and until where
    float back = 0;                        // metres to reverse first
    int roundLink = -1;
    float keen = 1, headway = 1.3f, blocked = 0, horn = 0;
    int signalling = 0; // -1 left, 1 right, 2 hazard lamps
    bool braking = false, wrecked = false;
    // How it stands on the road: the front wheels steer along its line and the rear ones follow.
    bool placed = false, standing = false;
    P axle{0, 0}, tail{0, 0};              // middle of the rear axle, and of the axle behind the joint
    float yaw = 0, spin = 0;               // heading, and how fast it turns
    float guide = 0, grade = 0;            // height and slope of its line under the front axle
    float over[2] = {0, 0};                // how far the drawn road lies above its line at the front and rear axles
    Spring high, nose, lean;               // height, pitch and roll on the springs
    Vehicle body;
    Vehicle rear;       // the back half of an articulated bus
    bool joined = false;
    // Buses follow a fixed list of movements.
    int trip = -1;
    size_t leg = 0;
    float wreckedFor = 0;
    bool own = false;           // the player's car on autopilot
    const Machine &machine() const { return *body.machine; }
};

class Traffic {
  public:
    Network &net;
    Signals &signals;
    const Floor &floor;
    std::vector<std::unique_ptr<Agent>> agents;
    std::vector<Hazard> hazards;       // the player's car, people on the road, wrecks
    std::vector<int> walkers;          // people on each signalled crossing, by crossing index
    float reach = 430, density = 1;
    P viewer{0, 0}, look{0, -1};
    const Obstacles *things = nullptr;
    int limit = 260;

    Traffic(Network &n, Signals &s, const Floor &f) : net(n), signals(s), floor(f), dice(2026), onLink(n.links.size()), onTurn(n.turns.size()) {
        walkers.assign(n.crossings.size(), 0);
        for (size_t i = 0; i < n.crossings.size(); ++i) crossingsOf[n.crossings[i].link].push_back(int(i));
        // Streets that lead on: round in circles or off the map. Nobody drives to a dead end just to turn round there.
        P lo{1e9f, 1e9f}, hi{-1e9f, -1e9f};
        for (auto &j : n.joints) { lo = simd_min(lo, j.at); hi = simd_max(hi, j.at); }
        for (int bus : {0, 1}) {
            auto &on = onward[bus];
            on.resize(n.links.size());
            for (size_t i = 0; i < n.links.size(); ++i) on[i] = allowed(n.links[i], bus);
            for (bool changed = true; changed;) {
                changed = false;
                for (size_t i = 0; i < n.links.size(); ++i) {
                    if (!on[i]) continue;
                    P at = n.joints[size_t(n.links[i].b)].at;
                    if (std::min({at.x - lo.x, at.y - lo.y, hi.x - at.x, hi.y - at.y}) < 40) continue;
                    bool out = false;
                    for (int k : n.links[i].out) out |= possible(n.turns[size_t(k)], bus) && on[size_t(n.turns[size_t(k)].to)];
                    if (!out) { on[i] = false; changed = true; }
                }
            }
        }
    }

    // Share of a day's traffic in each hour, from the shape of metropolitan counts.
    static float share(int weekday, bool holiday, float hour) {
        static const float work[] = {.006f, .004f, .003f, .004f, .010f, .028f, .058f, .079f, .080f, .062f, .056f, .057f, .060f, .060f, .066f, .076f, .080f, .082f, .058f, .038f, .028f, .022f, .017f, .011f};
        static const float rest[] = {.014f, .010f, .007f, .006f, .007f, .012f, .022f, .034f, .048f, .060f, .070f, .076f, .078f, .076f, .073f, .070f, .066f, .062f, .054f, .044f, .036f, .030f, .026f, .019f};
        bool off = holiday || weekday == 0 || weekday == 6;
        const float *t = off ? rest : work;
        int h = int(hour) % 24;
        float u = hour - floorf(hour);
        return (t[h] * (1 - u) + t[(h + 1) % 24] * u) * (holiday || weekday == 0 ? .70f : weekday == 6 ? .82f : 1);
    }
    void clear() { agents.clear(); }
    // Fill the streets around the viewer at once, as they would be at this hour.
    void populate() {
        stretches([&](const Stretch &q, float) {
            int n = int(q.cars) + (dice() < q.cars - floorf(q.cars));
            for (int k = 0; k < n && int(agents.size()) < limit; ++k) spawn(q.link, dice.range(q.from, q.to), false);
        });
    }
    // Let the traffic settle before anybody sees it.
    void rehearse(float seconds) { for (float t = 0; t < seconds; t += .05f) update(.051f); }
    void update(float dt) {
        // Think at a steady rate and move every frame.
        clock += dt;
        since += dt;
        if (since > .05f) {
            float t = std::min(since, .12f);
            since = 0;
            index();
            for (auto &a : agents) if (!a->wrecked) think(*a, t);
            recycle();
            supply(t);
        }
        for (auto &a : agents) {
            if (a->wrecked) { settle(*a, dt); continue; }
            if (a->body.dynamic) { wreck(*a); continue; }
            move(*a, dt);
        }
    }
    Agent *add(int type, int link, int lane, float s) {
        auto a = std::make_unique<Agent>();
        a->id = ++serial;
        a->type = type;
        a->link = link;
        a->lane = std::clamp(lane, 0, net.links[size_t(link)].lanes - 1);
        a->s = s;
        a->keen = dice.range(.88f, 1.10f);
        a->headway = dice.range(1.0f, 1.7f);
        a->paint = int(dice() * 65536);
        a->body.machine = &fleet()[size_t(type)];
        a->body.id = a->id;
        a->body.wheels.assign(a->body.machine->hubs.size(), {});
        a->joined = type == Bendy;
        if (a->joined) { a->rear.machine = &fleet()[Trailer]; a->rear.id = -a->id; a->rear.wheels.assign(fleet()[Trailer].hubs.size(), {}); }
        agents.push_back(std::move(a));
        return agents.back().get();
    }
    // Where a vehicle's line runs ds metres ahead of its middle, across the joins between pieces.
    Network::Pose ahead(const Agent &a, float ds) const {
        float s = a.s + ds, side = a.side;
        int turn = a.turn, link = a.link, lane = a.lane, next = a.next;
        for (;;) {
            if (turn < 0) {
                const auto &l = net.links[size_t(link)];
                if (next < 0 || s <= net.turns[size_t(next)].leave) return beside(l, s, net.laneAt(l, s, lane) + side);
                const auto &t = net.turns[size_t(next)];
                side = across(l, lane, side, t);
                s -= t.leave;
                turn = next;
                next = next == a.next ? a.later : -1;
            }
            const auto &t = net.turns[size_t(turn)];
            if (s < 0) { const auto &l = net.links[size_t(t.from)]; return beside(l, t.leave + s, net.laneAt(l, t.leave + s, t.la) + side); }
            if (s <= t.length) {
                auto p = net.through(t, s);
                P n = leftOf(p.dir) * side;
                p.at.x += n.x; p.at.z += n.y;
                return p;
            }
            s += t.into - t.length;
            side -= t.shift;
            link = t.to; lane = t.lb; turn = -1;
        }
    }
    // Force a new destination, for buses with a set route.
    std::function<int(Agent &, int, int)> choose; // movement for a bus at the end of the street some legs on, from a lane, or -1
    std::function<float(Agent &, float)> hold;  // extra stopping distance ahead for a bus at its stop
    std::function<int(Agent &)> keepTo;         // lane a bus needs for its next stop, or -1
    std::function<float(const Agent &)> drawIn; // how far a bus moves over to the kerb of its stop
    bool sees(P p) const { return visible(p); }
    // Where the road ends on the left of a street, in metres from its middle: at the first step up. from: where to begin.
    float kerbAt(const Network::Link &l, float s, float from, float most) const {
        auto q = net.on(l, s, from);
        auto g = floor.about(q.at.x, q.at.z, q.at.y, .62f);
        if (!g.found) return 1e9f;
        float y = g.y;
        for (float x = from + .05f; x < from + most; x += .05f) {
            q = net.on(l, s, x);
            g = floor.about(q.at.x, q.at.z, y, .62f);
            if (!g.found) return 1e9f;
            if (g.y - y > .05f) return x;
            y = g.y;
        }
        return 1e9f;
    }
    Agent *find(int id) const { for (auto &a : agents) if (a->id == id) return a.get(); return nullptr; }
    // True where a vehicle reaching half metres to the front and back would stand clear of everything on the road.
    bool room(P at, P dir, float half) const {
        auto clear = [&](P p, P way, float length, float width) {
            P d = p - at;
            float turned = fabsf(simd_dot(way, leftOf(dir))), deep = length / 2 * (1 - turned) + width / 2 * turned, wide = width / 2 * (1 - turned) + length / 2 * turned;
            return fabsf(simd_dot(d, dir)) > half + deep + 3 || fabsf(simd_dot(d, leftOf(dir))) > 1.3f + wide + .3f;
        };
        auto free = [&](const Vehicle &v) { V f = v.forward(); return clear(P{v.p.x, v.p.z}, P{f.x, f.z}, v.machine->length, v.machine->width); };
        for (auto &a : agents) if (!free(a->body) || (a->joined && !free(a->rear))) return false;
        for (auto &h : hazards) if (!clear(h.at, heading(h.yaw), h.length, h.half * 2)) return false;
        return true;
    }
    void settleIn(Agent &a) { if (!a.placed) place(a); stand(a, 1 / 60.f); }
    // Decide where to go next, two junctions ahead.
    void plan(Agent &a) {
        const Network::Turn *t = a.turn >= 0 ? &net.turns[size_t(a.turn)] : nullptr;
        if (a.next < 0) { a.later = -1; a.next = t ? pick(a, t->to, t->lb, t->into, 1) : pick(a, a.link, a.lane, a.s, 0); }
        if (a.next >= 0 && a.later < 0) { const auto &n = net.turns[size_t(a.next)]; a.later = pick(a, n.to, n.lb, n.into, t ? 2 : 1); }
    }

  private:
    Dice dice;
    int serial = 0;
    double clock = 0;
    float since = 0, budget = 0;
    std::vector<std::vector<Agent *>> onLink, onTurn;
    std::vector<int> usedLinks, usedTurns;
    std::map<int, std::vector<int>> crossingsOf;

    // Metres left of a movement's path for a vehicle that comes to it from a lane, side metres left of its middle.
    float across(const Network::Link &l, int lane, float side, const Network::Turn &t) const {
        return net.laneAt(l, t.leave, lane) + side - net.laneAt(l, t.leave, t.la);
    }
    // A place on a link, or straight on past either end of it.
    Network::Pose beside(const Network::Link &l, float s, float side) const {
        auto p = net.on(l, s, side);
        p.at += V{p.dir.x, p.grade, p.dir.y} * (s < 0 ? s : std::max(0.f, s - l.length));
        return p;
    }
    std::vector<uint8_t> onward[2]; // for cars and for buses: streets that lead on
    static bool allowed(const Network::Link &l, bool bus) { return !(l.flags & (Network::Tunnel | (bus ? 0 : Network::BusOnly))); }
    static bool eligible(const Network::Link &l) { return allowed(l, false) && l.length > 7; }
    void index() {
        for (int k : usedLinks) onLink[size_t(k)].clear();
        for (int k : usedTurns) onTurn[size_t(k)].clear();
        usedLinks.clear();
        usedTurns.clear();
        for (auto &a : agents) {
            if (a->wrecked) continue;
            if (a->turn >= 0) { if (onTurn[size_t(a->turn)].empty()) usedTurns.push_back(a->turn); onTurn[size_t(a->turn)].push_back(a.get()); }
            else { if (onLink[size_t(a->link)].empty()) usedLinks.push_back(a->link); onLink[size_t(a->link)].push_back(a.get()); }
        }
    }
    static float reachOf(const Agent &a) { return a.joined ? 9.2f : a.machine().length / 2; }
    // The lane that a vehicle is still partly in while it moves across, or -1.
    static int beside(const Agent &b) { return fabsf(b.side) > .8f ? b.lane + (b.side > 0 ? -1 : 1) : -1; }
    struct Lead { float gap = 1e4f, v = 0; };
    // The nearest vehicle ahead in one lane of a link.
    Lead first(int link, int lane, float from, const Agent *self) const {
        Lead r;
        for (auto *b : onLink[size_t(link)]) {
            if (b == self || b->s <= from) continue;
            if (b->lane != lane && beside(*b) != lane) continue;
            float g = b->s - from - reachOf(*b) - (b->joined ? 5.2f : 0);
            if (g < r.gap) r = {g, b->v};
        }
        return r;
    }
    // The intelligent driver model in its improved form (Treiber and Kesting): keep a speed and a distance, and
    // brake no harder than the situation needs.
    static float follow(float v, float want, float gap, float lead, float headway, float accel) {
        const float brake = 2, near = 2.1f, dv = v - lead;
        want = std::max(want, .1f);
        gap = std::max(gap, .15f);
        float free = v <= want ? accel * (1 - powf(v / want, 4)) : -brake * (1 - powf(want / v, 4 * accel / brake));
        float z = std::min(4.f, (near + std::max(0.f, v * headway + v * dv / (2 * sqrtf(accel * brake)))) / gap), a;
        if (v <= want) a = z >= 1 ? accel * (1 - z * z) : free * (1 - powf(z, 2 * accel / std::max(free, .02f)));
        else a = z >= 1 ? free + accel * (1 - z * z) : free;
        float need = dv > 0 ? -dv * dv / (2 * gap) : 0; // enough if the one in front keeps its speed
        return a >= need ? a : .01f * a + .99f * (need + brake * tanhf((a - need) / brake));
    }
    void think(Agent &a, float dt) {
        const auto &l = net.links[size_t(a.link)];
        bool heavy = a.type >= Truck;
        float accel = heavy ? 1.05f : 1.9f * a.keen, nose = reachOf(a), want, remain, gap = 1e4f, lead = 0;
        auto see = [&](float g, float v) { if (g < gap) { gap = g; lead = v; } };
        plan(a);
        const Network::Turn *t = a.turn >= 0 ? &net.turns[size_t(a.turn)] : a.next >= 0 ? &net.turns[size_t(a.next)] : nullptr;
        // Come down to a speed by a place some metres ahead: off the pedal early, then brake gently.
        float most = accel;
        auto slow = [&](float speed, float left) {
            float need = (a.v * a.v - speed * speed) / (2 * std::max(1.f, left)), u = std::clamp((need - .5f) / .8f, 0.f, 1.f);
            if (need > .5f) most = std::min(most, accel * (1 - u) - std::min(need, 4.5f) * u);
        };
        // Look along the way for two junctions: what is on it, how sharply it turns, and which signals stand there.
        // soFar: what to add to a place on the piece in question for its distance from here.
        int link = a.link, lane = a.lane;
        float soFar = -a.s, from = a.s;
        if (a.turn >= 0) {
            want = std::min(cornerSpeed(*t), net.links[size_t(t->to)].limit / 3.6f * a.keen);
            remain = t->length - a.s;
            inTurn(a, *t, t->leave + a.s, nose, see);
            crossing(a, *t, a.s, nose, see);
            if (t->length > 20) zip(a, *t, -a.s, see); // a long slip road
            // Give way to people who are already on the crossing being turned across.
            if (t->kind != Network::Through) {
                float d = remain + people(t->to, true, t->into) - nose - 1.2f;
                if (d > -.6f) see(d, 0);
            }
            link = t->to; lane = t->lb;
            soFar = remain - t->into; from = t->into - 2;
        } else {
            want = std::min(l.limit / 3.6f * (l.flags & Network::Service ? .55f : .97f) * a.keen, heavy ? 24.f : 40.f);
            // Slow for a bend in the street itself.
            float before = yawOf(net.on(l, a.s, 0).dir);
            for (float d = 7; d < 6 + a.v * 3 && a.s + d < l.end; d += 7) {
                float after = yawOf(net.on(l, a.s + d, 0).dir), turned = fabsf(remainderf(after - before, 2 * pi)) / 7;
                before = after;
                if (turned > .012f) slow(sqrtf(std::max(6.f, 2.3f / turned)), d - 7);
            }
            // Until it is clear of the lane it is leaving, the vehicle ahead there counts as well.
            if (int old = beside(a); old >= 0 && old < l.lanes && a.round == 0) { Lead o = first(a.link, old, a.s, &a); see(o.gap - nose, o.v); }
            remain = (t ? t->leave : l.end) - a.s;
            const float line = l.stop - a.s - nose;
            if (t) {
                // Be ready to stop where somebody else may have the right of way.
                if (line > a.v * a.v / 7 && careful(l, *t)) slow(2.6f, line);
                if (line < 3) crossing(a, *t, -remain, nose, see);
                if (line > -.5f && !clearToGo(a, l, *t, line)) see(std::max(.05f, line), 0);
                zip(a, *t, remain, see);
                // Too late to get into the lane for that turn: take a way out that this lane does have.
                if (a.trip < 0 && a.lane != t->la && line < 8 + a.v * 1.5f && serves(l, a.lane)) {
                    int other = pick(a, a.link, a.lane, l.end, 0);
                    if (other >= 0 && net.turns[size_t(other)].la == a.lane) { a.next = other; a.later = -1; }
                }
            } else see(std::max(.05f, line), 0);
            // Mid-block crossings are signals part-way along.
            if (l.signal >= 0 && signals.list[size_t(l.signal)].midblock && line > -.5f && !signals.pass(l.signal, l.approach, a.v, line)) see(std::max(.05f, line), 0);
        }
        for (int k = 0; k < 3; ++k) {
            const auto &m = net.links[size_t(link)];
            Lead f = first(link, lane, from, &a);
            see(soFar + from + f.gap - nose, f.v);
            if (k || a.turn >= 0) beyond(a, m, soFar, nose, see);
            const int n = k == 0 ? a.next : k == 1 ? a.later : -1;
            if (n < 0 || soFar + net.turns[size_t(n)].leave > 130) break;
            const auto &q = net.turns[size_t(n)];
            inTurn(a, q, -soFar, nose, see);
            slow(cornerSpeed(q), soFar + q.leave - 2);
            soFar += q.leave + q.length - q.into;
            slow(net.links[size_t(q.to)].limit / 3.6f * a.keen, soFar + q.into);
            link = q.to; lane = q.lb; from = q.into - 2;
        }
        if (a.trip >= 0 && hold) { float d = hold(a, dt); if (d < 1e3f) see(std::max(.02f, d), 0); }
        // Anything else in the way: the player, a wreck, somebody on foot.
        auto here = ahead(a, 0);
        P at{here.at.x, here.at.z};
        // The street it is on, or is just coming onto, and where along it.
        const int street = a.turn >= 0 ? t->to : a.link, streetLane = a.turn >= 0 ? t->lb : a.lane;
        const float along = a.turn >= 0 ? a.s - t->length + t->into : a.s;
        if (a.round != 0 && (street != a.roundLink || along > a.roundTo)) { a.round = 0; a.dwell = 2; }
        if (a.round != 0) want = std::min(want, 3.6f);
        bool pass = false;
        struct { float far, across, wide, deep, patience; } block{};
        for (auto &h : hazards) {
            if (h.owner == a.id || !h.level(here.at.y)) continue;
            P d = h.at - at;
            float far = simd_dot(d, here.dir);
            if (far < 0 || far > 42) continue;
            auto there = ahead(a, std::min(far, 40.f));
            P e = h.at - P{there.at.x, there.at.z};
            float turned = fabsf(sinf(h.yaw - yawOf(there.dir)));
            float wide = h.half * (1 - turned) + h.length / 2 * turned, deep = h.length / 2 * (1 - turned) + h.half * turned;
            // By the time it gets there it will have moved over, or back into its lane.
            float across = simd_dot(e, leftOf(there.dir)), space = far - nose - deep, run = std::max(0.f, space);
            float swing = a.round != 0 ? std::min(run * .6f, .09f * run * run + fabsf(a.slope) * (run + 1)) : run * .3f;
            float drift = std::clamp(a.round - a.side, -swing, swing), room = wide + a.machine().width / 2;
            // Somebody on foot who comes this way will be in the lane by then.
            const float comes = h.owner == -1 || h.owner == -2 ? std::clamp(-simd_dot(h.v, leftOf(there.dir)) * (across > 0 ? 1.f : -1.f), 0.f, 1.5f) * 2.2f : 0;
            if (fabsf(across - drift) > room + (a.round != 0 ? .08f : .30f) + comes) continue;
            float moving = std::max(0.f, simd_dot(h.v, there.dir));
            bool still = simd_length(h.v) < .4f;
            across += a.side - (a.turn >= 0 && a.s + far > t->length ? t->shift : 0); // from the middle of the lane there
            if (still && a.round != 0) { // steer a little wider if it would be a close shave
                float half = a.machine().width / 2, to = across + (a.round < 0 ? -1 : 1) * (wide + half + .4f);
                const auto &way = net.links[size_t(street)];
                float kerb = way.width / 2 - half - .1f, lane = net.laneAt(way, a.turn < 0 ? a.s : way.from, streetLane);
                to = a.round < 0 ? std::min(a.round, std::max(to, -kerb - lane)) : std::max(a.round, std::min(to, kerb - lane));
                if (to != a.round && level(way, along, along + far + 2, lane, lane + to + std::copysign(half, to))) a.round = to;
            }
            see(still && a.round == 0 ? space - 6 : space, moving); // leave enough road to steer round it
            if (still && space < 15) { pass = true; block = {far, across, wide, deep, h.patience}; }
        }
        gap = std::max(.05f, gap);
        a.want = std::clamp(follow(a.v, want, gap, lead, a.headway, accel), -7.5f, most);
        a.braking = a.want < -.5f || (a.v < .3f && gap < 6);
        a.blocked = a.v < .3f && a.back <= 0 && gap < 7 ? a.blocked + dt : 0;
        if (pass && a.round == 0 && a.back <= 0 && a.blocked > block.patience + float(a.id % 3)) {
            // Too close to steer out: back up first if there is room.
            float space = block.far - nose - block.deep;
            if (space > 6.2f || !backUp(a, 7.6f - space)) goRound(a, street, streetLane, along, block.far, block.across, block.wide, block.deep, nose);
        }
        if (a.round != 0 && a.blocked > 4 && a.back <= 0) backUp(a, 3); // it did not quite get past
        if (a.turn < 0 && a.round == 0) changeLanes(a, l, t, gap, lead, want, dt);
        int turnWay = t ? t->kind == Network::LeftTurn ? -1 : t->kind == Network::RightTurn ? 1 : 0 : 0;
        a.signalling = a.turn >= 0 ? turnWay : remain < 45 + a.v * 2 && turnWay ? turnWay : a.round != 0 ? (a.round < 0 ? 1 : -1) : fabsf(a.side) > .5f ? (a.side > 0 ? 1 : -1) : 0;
    }
    // Vehicles in the junction ahead that left from the same lane. at: metres along the street.
    template <class See> void inTurn(const Agent &a, const Network::Turn &t, float at, float nose, See see) const {
        for (int k : net.links[size_t(t.from)].out) {
            const auto &o = net.turns[size_t(k)];
            const bool same = &o == &t;
            if (!same && o.la != t.la && (a.turn >= 0 || o.la != a.lane)) continue;
            for (auto *b : onTurn[size_t(k)]) {
                float d = o.leave + b->s - at, tail = b->s - reachOf(*b) - (b->joined ? 5.2f : 0);
                // One that turns off is out of the way once its tail has left the lane.
                if (b != &a && d > 0 && (same || tail < 7)) see(d + tail - b->s - nose, b->v);
            }
        }
    }
    // Standing for something of its own, so there is no point in waiting for it.
    static bool idle(const Agent &b) { return b.v < .2f && b.blocked > 2.5f; }
    // Vehicles in the junction whose path crosses this one: whoever is nearer to the crossing point goes first.
    // at: metres along the movement, below zero before it.
    template <class See> void crossing(const Agent &a, const Network::Turn &t, float at, float nose, See see) const {
        for (auto &c : t.conflicts) {
            float mine = c.near - at - nose;
            if (at - nose > c.past) continue;
            for (auto *b : onTurn[size_t(c.turn)]) {
                float tail = b->s - reachOf(*b) - (b->joined ? 5.2f : 0), theirs = c.from - b->s - reachOf(*b);
                if (tail > c.to || theirs > mine || (theirs == mine && b->id > a.id) || (theirs > .3f && idle(*b))) continue;
                if (mine > -1.5f) see(std::max(.05f, mine - .6f), 0);
            }
        }
    }
    // Seconds until the vehicle has driven some metres into its turn, from where it is now.
    float timeTo(const Agent &a, float metres, float top) const {
        float pull = a.type >= Truck ? 1 : 1.8f, up = std::max(0.f, top - a.v) / pull, run = (a.v + std::max(top, a.v)) / 2 * up;
        return metres < run ? (sqrtf(a.v * a.v + 2 * pull * metres) - a.v) / pull : up + (metres - run) / std::max(top, a.v);
    }
    // Metres until a vehicle begins a movement it is going to make, or a large number.
    float until(const Agent &b, int turn) const {
        const auto &t = net.turns[size_t(turn)];
        float d = b.turn >= 0 ? net.turns[size_t(b.turn)].length - b.s - net.turns[size_t(b.turn)].into : -b.s;
        if (b.next == turn) return d + t.leave;
        if (b.later != turn || b.next < 0) return 1e4f;
        const auto &n = net.turns[size_t(b.next)];
        return d + n.leave + n.length - n.into + t.leave;
    }
    // Reverse for some metres unless somebody stands behind.
    bool backUp(Agent &a, float by) {
        for (auto *b : onLink[size_t(a.link)]) {
            float d = a.s - b->s;
            if (b != &a && b->lane == a.lane && d > 0 && d - reachOf(a) - reachOf(*b) < by + 1) return false;
        }
        for (auto &h : hazards) {
            P d = h.at - P{a.body.p.x, a.body.p.z};
            float far = -simd_dot(d, heading(a.yaw));
            if (h.owner != a.id && h.level(a.body.p.y) && far > 0 && far < by + reachOf(a) + h.length / 2 + 1 && fabsf(simd_dot(d, leftOf(heading(a.yaw)))) < 2.4f) return false;
        }
        if (a.turn >= 0 || a.s - by - reachOf(a) < net.links[size_t(a.link)].from) return false;
        a.back = by;
        return true;
    }
    // Some blocks are only a few cars long, so watch the next set of lights as well.
    // before: what to add to a place on that street for its distance from the vehicle.
    template <class See> void beyond(const Agent &a, const Network::Link &l, float before, float nose, See see) const {
        if (l.signal < 0) return;
        float line = before + l.stop - nose;
        if (line < 90 && line > 0 && !signals.pass(l.signal, l.approach, a.v, line)) see(line, 0);
    }
    bool serves(const Network::Link &l, int lane) const {
        for (int t : l.out) if (net.turns[size_t(t)].la == lane && open(net.turns[size_t(t)])) return true;
        return false;
    }
    // Where two streams join without signals, whoever is closer goes first, like a zip.
    template <class See> void zip(const Agent &a, const Network::Turn &t, float remain, See see) const {
        if (remain > 90 || net.links[size_t(t.from)].signal >= 0) return;
        for (auto &c : t.conflicts) {
            const int k = c.turn;
            const auto &o = net.turns[size_t(k)];
            const auto &from = net.links[size_t(o.from)];
            // Into one lane, or side by side on a freeway where a slip road closes in on the lane beside it.
            const bool beside = abs(o.lb - t.lb) == 1 && (from.flags & net.links[size_t(t.from)].flags & Network::Motorway);
            if (o.to != t.to || (o.lb != t.lb && !beside) || from.signal >= 0) continue;
            if (from.yields && !net.links[size_t(t.from)].yields && !(from.flags & Network::Motorway)) continue;
            float mine = remain + t.length;
            for (auto *b : onTurn[size_t(k)]) { float d = o.length - b->s; if (d < mine && !(idle(*b) && b->s + reachOf(*b) < c.from)) see(mine - d - reachOf(a) - reachOf(*b), b->v); }
            for (auto *b : onLink[size_t(o.from)]) {
                if (b->next != k || idle(*b)) continue;
                float d = o.leave - b->s + o.length;
                if (d < mine - .5f || (fabsf(d - mine) <= .5f && b->id < a.id)) see(std::max(.4f, mine - d - reachOf(a) - reachOf(*b)), b->v);
            }
        }
    }
    static float cornerSpeed(const Network::Turn &t) { return std::clamp(sqrtf((t.radius < 25 ? 2.9f : 2.4f) * t.radius), 2.4f, 40.f); }
    // Movements that give way, unless an arrow holds the others back.
    bool careful(const Network::Link &l, const Network::Turn &t) const {
        bool signalled = l.signal >= 0 && !signals.list[size_t(l.signal)].midblock;
        if (signalled && t.kind == Network::RightTurn) return signals.at(l.signal, l.approach, Signals::Arrow) > .5f;
        return (!signalled && l.yields && !(l.flags & Network::Motorway)) || t.kind == Network::RightTurn || t.kind == Network::Around;
    }
    // Distance beyond a place near the start (or before the end) of a link to somebody on its crossing.
    float people(int link, bool entering, float at = 0) const {
        auto it = crossingsOf.find(link);
        float best = 1e4f;
        if (it != crossingsOf.end())
            for (int c : it->second) if (walkers[size_t(c)] > 0) {
                float s = net.crossings[size_t(c)].s;
                best = std::min(best, entering ? s - at : net.links[size_t(link)].length - s);
            }
        return best < 22 ? best : 1e4f;
    }
    bool clearToGo(Agent &a, const Network::Link &l, const Network::Turn &t, float line) {
        bool signalled = l.signal >= 0 && !signals.list[size_t(l.signal)].midblock;
        float arrow = signalled ? signals.at(l.signal, l.approach, Signals::Arrow) : 3, stopping = a.v * a.v / (2 * 3.2f);
        if (signalled && !signals.pass(l.signal, l.approach, a.v, line)) return false;
        if (line < stopping - 1) return true; // it is as good as in the junction
        if (people(a.link, false) < 1e3f) return false; // somebody is still crossing in front
        // Keep the junction clear when the far side is full.
        const auto &to = net.links[size_t(t.to)];
        for (auto *b : onLink[size_t(t.to)])
            if (b->lane == t.lb && b->s - reachOf(*b) - t.into < reachOf(a) * 2 + 1.5f && b->v < 1.2f) return false;
        if (to.stop - t.into < 40 && (to.signal >= 0 || to.yields) && a.blocked < 20) { // a short street, where vehicles have to wait at the end
            float room = to.stop - t.into;
            for (auto *b : onLink[size_t(t.to)]) if (b->lane == t.lb && b->s < to.stop) room -= 2 * reachOf(*b) + 2.2f;
            for (int k : net.joints[size_t(t.joint)].turns)
                if (net.turns[size_t(k)].to == t.to && net.turns[size_t(k)].lb == t.lb) for (auto *b : onTurn[size_t(k)]) room -= 2 * reachOf(*b) + 2.2f;
            if (room < 2 * reachOf(a) && room < to.stop - t.into - 1) return false;
        }
        if (signalled && (t.kind == Network::Through || (t.kind == Network::RightTurn && arrow < .5f))) {
            // Green, but nobody drives up to a vehicle that is stuck across the way.
            for (auto &c : t.conflicts)
                for (auto *b : onTurn[size_t(c.turn)])
                    if (b->v < 1.5f && b->s + reachOf(*b) > c.from - 1 && b->s - reachOf(*b) - (b->joined ? 5.2f : 0) < c.to) return false;
            return true;
        }
        bool yields = l.yields || t.kind == Network::RightTurn || t.kind == Network::Around;
        if (!signalled && l.yields && line > 2 && a.v > 5 && !(l.flags & Network::Motorway)) return false; // slow down and look first
        if (!yields && !signalled) return true;
        a.wait = a.v < .5f ? a.wait + .05f : 0;
        // Drivers accept less room the longer they wait, but never too little to get across.
        const float spare = std::max(.5f, 1.8f - a.wait * .04f), top = std::max(3.f, cornerSpeed(t)), before = t.leave - a.s + reachOf(a);
        for (auto &c : t.conflicts) {
            const auto &o = net.turns[size_t(c.turn)];
            const auto &from = net.links[size_t(o.from)];
            const bool joins = o.to == t.to && o.lb == t.lb;
            if (!signalled && (l.flags & Network::Motorway) && (joins || (from.flags & Network::Motorway))) continue; // streams on a freeway zip, or run on side by side
            bool first = signalled ? o.kind == Network::Through || (o.kind == Network::LeftTurn && t.kind == Network::RightTurn) : (!from.yields && l.yields) || (from.yields == l.yields && o.kind == Network::Through && t.kind != Network::Through);
            for (auto *b : onTurn[size_t(c.turn)])
                if (b->s - reachOf(*b) < c.to && (first || b->v > .5f || b->s > 2) && !(idle(*b) && b->s + reachOf(*b) < c.from)) return false;
            if (!first || (signalled && from.signal >= 0 && signals.at(from.signal, from.approach, Signals::Main) > 1.5f)) continue;
            const float need = timeTo(a, before + (joins ? c.near + 9 : c.past), top) + spare;
            for (auto &b : agents) {
                if (b->wrecked || (b->next != c.turn && b->later != c.turn)) continue;
                float d = until(*b, c.turn) + c.from - reachOf(*b);
                if (d > 160 || (b->v < .4f && b->turn < 0 && b->next == c.turn && from.stop - b->s - reachOf(*b) > -1)) continue; // or it is waiting too
                if (timeTo(*b, std::max(0.f, d), std::max(b->v, std::min(from.limit / 3.6f, cornerSpeed(o)))) < need) return false;
            }
        }
        for (auto &h : hazards) if (h.owner == 0 && h.level(t.y0)) { // the player has the same rights as anybody
            P d = h.at - net.joints[size_t(t.joint)].at;
            float v = simd_length(h.v);
            if (v > 2 && simd_dot(d, h.v) < 0 && simd_length(d) / v < timeTo(a, before + t.length, top) + .8f && simd_length(d) < 80) return false;
        }
        return true;
    }
    // Choose a movement at the end of a street for a vehicle that is at s metres in one of its lanes. legs: how many
    // streets ahead that is.
    int pick(Agent &a, int link, int lane, float s, int legs) {
        if (a.trip >= 0 && choose) return choose(a, legs, lane);
        const auto &l = net.links[size_t(link)];
        const bool bus = a.type >= BusClass; // one that has finished its route
        // Close to the junction only the movements of this lane are still open.
        bool here = l.end - s < 45 || l.lanes == 1, served = false;
        for (int t : l.out) served |= net.turns[size_t(t)].la == lane && open(net.turns[size_t(t)], bus);
        here &= served;
        float total = 0;
        static thread_local std::vector<float> weight;
        weight.assign(l.out.size(), 0);
        for (size_t i = 0; i < l.out.size(); ++i) {
            const auto &t = net.turns[size_t(l.out[i])];
            const auto &to = net.links[size_t(t.to)];
            if (!open(t, bus) || (here && t.la != lane)) continue;
            float w = float(to.flow) + 30;
            if (t.kind == Network::Through) w *= 2.6f;
            if (to.flags & Network::Service) w *= .15f;
            if (t.la == lane) w *= 1.8f; else if (abs(t.la - lane) > 1 && l.end - s < 60) w *= .1f;
            if (t.radius < (a.type >= Truck ? 7 : 3)) w *= .01f;
            if (a.type == Truck && to.rank < 3) w *= .1f;
            // Nor one that comes too soon to slow down for.
            const float far = legs == 0 ? t.leave - s : a.turn >= 0 ? net.turns[size_t(a.turn)].length - a.s + t.leave - s : 1e9f, slow = cornerSpeed(t);
            if (legs < 2 && a.v * a.v - slow * slow > 5 * std::max(.5f, far - reachOf(a))) w *= .003f;
            if (to.out.empty() && simd_distance(net.joints[size_t(to.b)].at, viewer) < reach * .8f) w *= .02f;
            total += weight[i] = w;
        }
        float at = dice() * total;
        for (size_t i = 0; i < l.out.size(); ++i) if (weight[i] > 0 && (at -= weight[i]) <= 0) return l.out[i];
        for (int t : l.out) if (open(net.turns[size_t(t)], bus)) return t;
        return -1;
    }
    static bool possible(const Network::Turn &t, bool bus) { return t.kind != Network::Around && (bus || !t.tight); }
    bool open(const Network::Turn &t, bool bus = false) const { return possible(t, bus) && onward[bus][size_t(t.to)]; }
    void changeLanes(Agent &a, const Network::Link &l, const Network::Turn *t, float gap, float lead, float want, float dt) {
        a.dwell = std::max(0.f, a.dwell - dt);
        if (l.lanes < 2 || fabsf(a.side) > .15f || a.dwell > 0 || a.v < .8f) return;
        float remain = l.stop - a.s;
        int target = a.lane;
        int kerb = a.trip >= 0 && keepTo ? keepTo(a) : -1, want_ = kerb >= 0 ? kerb : t ? t->la : a.lane;
        bool must = want_ != a.lane;
        if (must) target += want_ > a.lane ? 1 : -1;
        else if (gap < 32 && gap > 9 && lead < want * .55f && remain > 90 && a.type < BusClass) {
            for (int k : {a.lane + 1, a.lane - 1}) {
                if (k < 0 || k >= l.lanes) continue;
                Lead f = first(a.link, k, a.s, &a);
                if (f.gap > gap + 14 || f.v > lead + 3) { target = k; break; }
            }
        }
        if (target == a.lane) return;
        for (auto *b : onLink[size_t(a.link)]) {
            if (b == &a || (b->lane != target && beside(*b) != target)) continue;
            float d = b->s - a.s, room = reachOf(a) + reachOf(*b) + (must ? 1.6f : 4);
            float back = d < 0 ? std::max(0.f, (b->v - a.v)) * 1.6f : std::max(0.f, (a.v - b->v)) * 1.4f;
            if (fabsf(d) < room + back) return;
        }
        // Nor behind something that stands there, such as a parked or wrecked car.
        const auto here = net.lane(l, a.s, target);
        for (auto &h : hazards) {
            P d = h.at - P{here.at.x, here.at.z};
            float along = simd_dot(d, here.dir);
            if (h.owner != a.id && h.level(here.at.y) && along > -reachOf(a) - h.length / 2 - 2 && along < 18 + a.v * 3 && fabsf(simd_dot(d, leftOf(here.dir))) < a.machine().width / 2 + h.half + .5f) return;
        }
        // Nor into somebody who is just coming round the corner into that lane.
        if (a.s < l.from + 40)
            for (int k : net.joints[size_t(l.a)].turns) {
                const auto &o = net.turns[size_t(k)];
                if (o.to != a.link || o.lb != target) continue;
                for (auto *b : onTurn[size_t(k)]) if (a.s - o.into + o.length - b->s < reachOf(a) + reachOf(*b) + 3 + std::max(0.f, b->v - a.v) * 1.6f) return;
            }
        a.side += net.laneAt(l, a.s, a.lane) - net.laneAt(l, a.s, target);
        a.lane = target;
        if (a.next >= 0 && !must) a.next = a.later = -1; // the way on from here may differ
        a.dwell = 5;
        a.hold = must && remain < 40 ? .3f : 1.1f;
    }
    // Whether the road runs on without a kerb from a lane to a line beside it, both given as metres left of the middle.
    bool level(const Network::Link &l, float from, float to, float lane, float side) const {
        const int steps = std::max(1, int(std::ceil(fabsf(side - lane) / .3f)));
        for (float s = std::max(from, 0.f); s <= std::min(to, l.length); s += 2) {
            float y = 0;
            for (int k = 0; k <= steps; ++k) {
                auto q = net.on(l, s, lane + (side - lane) * float(k) / float(steps));
                auto g = floor.about(q.at.x, q.at.z, k ? y : q.at.y, .62f);
                if (!g.found || (k && fabsf(g.y - y) > .05f)) return false;
                y = g.y;
            }
        }
        return true;
    }
    // Steer past something that stands in the lane, between the kerbs, once there is nobody to meet.
    void goRound(Agent &a, int link, int lane_, float at, float far, float across, float wide, float deep, float nose) {
        const auto &l = net.links[size_t(link)];
        float half = a.machine().width / 2, lane = net.laneAt(l, at, lane_), span = far + deep + nose + 2;
        if (at + span + 4 > l.end) return;
        // A queue at a red light is not an obstacle.
        if (l.signal >= 0 && l.stop - at < 110 && l.stop > at && signals.at(l.signal, l.approach, Signals::Main) > .5f) return;
        for (float way : {-1.f, 1.f}) { // on its right if possible
            float to = across + way * (wide + half + .5f), middle = lane + to;
            if (fabsf(middle) + half > l.width / 2 - .1f || middle - half < net.limit(l, at) - 1.2f) continue; // over the kerb or the middle of the road
            if (!level(l, at, at + span, lane, middle + way * half)) continue;
            bool clear = true;
            for (auto *b : onLink[size_t(link)]) {
                float d = b->s - at, r = reachOf(*b);
                if (b == &a || fabsf(net.laneAt(l, b->s, b->lane) + b->side - middle) > half + b->machine().width / 2 + .3f) continue;
                if (d + r > -nose - 2 - std::max(0.f, b->v - 2) * 2.4f && d - r < span) { clear = false; break; }
            }
            if (clear && l.twin >= 0 && middle - half < .2f) {
                const auto &m = net.links[size_t(l.twin)];
                for (auto *b : onLink[size_t(l.twin)]) {
                    float d = l.length - b->s - at;
                    if (d > -8 && d < span + 14 + (b->v + 2) * span / 3.4f && fabsf(net.laneAt(m, b->s, b->lane) + b->side + middle) < half + b->machine().width / 2 + .3f) { clear = false; break; }
                }
            }
            if (!clear) continue;
            a.round = to;
            a.roundTo = at + span;
            a.roundLink = link;
            return;
        }
    }
    void move(Agent &a, float dt) {
        if (!a.placed) place(a);
        if (a.back > 0) { // in reverse, at walking pace
            a.a = 0;
            a.v = std::max(-.9f, a.v - 1.2f * dt);
            if ((a.back += a.v * dt) <= 0) { a.back = a.v = 0; a.blocked = 0; }
        } else {
            // Pedals take a moment, so speed changes without a jerk.
            float quick = a.want < -4 ? 30.f : a.want < a.a ? 7.f : a.a < 0 ? 12.f : 3.6f;
            a.a += std::clamp(a.want - a.a, -quick * dt, quick * dt);
            a.v += a.a * dt;
            if (a.v < .04f && a.want < .12f) a.v = a.a = 0;
            a.v = std::max(0.f, a.v);
        }
        a.hold = std::max(0.f, a.hold - dt);
        const float was = a.yaw;
        for (float left = dt; left > 1e-5f; left -= 1 / 40.f) roll(a, std::min(left, 1 / 40.f));
        a.spin = remainderf(a.yaw - was, 2 * pi) / std::max(dt, 1e-3f);
        stand(a, dt);
    }
    // How far left of its line a vehicle wants to be.
    float aim(const Agent &a) const {
        if (a.round != 0) return a.round;
        if (a.hold > 0) return a.side;
        if (a.trip >= 0 && a.turn < 0 && drawIn) if (const float x = drawIn(a); x > 0) return x;
        // Begin to move across before a lane that starts to one side of this one.
        const Network::Turn *t = a.turn >= 0 ? &net.turns[size_t(a.turn)] : a.next >= 0 ? &net.turns[size_t(a.next)] : nullptr;
        if (!t || t->shift == 0) return 0;
        float left = (a.turn >= 0 ? 0 : t->leave) + t->length - a.s, room = std::max(14.f, a.v * 2.4f);
        // Never on the wrong side of a two-way street: move left before one begins, and right only after it ends.
        const bool from = net.links[size_t(t->from)].twin >= 0, to = net.links[size_t(t->to)].twin >= 0;
        float share = (to && t->shift > 0) || net.joints[size_t(t->joint)].in.size() > 1 ? 1.f : from && t->shift < 0 ? 0.f : .5f;
        return left < room ? t->shift * share * smooth01(1 - left / room) : 0;
    }
    // One short step. The rear axle runs straight on, and the front wheels are turned to keep to the line.
    void roll(Agent &a, float dt) {
        const Machine &m = a.machine();
        const bool heavy = a.type >= Truck;
        const float f = -m.hubs.front().at.z, base = f + m.hubs.back().at.z, step = a.v * dt;
        float &steer = a.body.wheelAngle;
        // Ease across the lane as a driver does, no faster than the wheels could take it.
        if (a.v > .2f) {
            const bool past = a.round != 0 || fabsf(a.side) > 1.6f;
            const float pace = a.round != 0 ? 2.6f : 1.5f, most = std::min(past ? 1.9f : 1.1f, (heavy ? .10f : past ? .20f : .16f) * a.v * a.v), steep = std::max(fabsf(a.slope), past ? .8f : .3f);
            float pull = std::clamp(pace * pace * (aim(a) - a.side) - 2 * pace * a.slope * a.v, -most, most);
            a.slope = std::clamp(a.slope + pull / a.v * dt, -steep, steep);
            a.side += a.slope / sqrtf(1 + a.slope * a.slope) * step;
        }
        const float bend = step * tanf(steer) / base;
        a.axle += heading(a.yaw + bend / 2) * step;
        a.yaw = remainderf(a.yaw + bend, 2 * pi);
        a.s += step;
        enter(a);
        // The front axle against the line it should be on.
        auto line = ahead(a, f);
        P off = a.axle + heading(a.yaw) * base - P{line.at.x, line.at.z};
        float aside = simd_dot(off, leftOf(line.dir));
        a.s += std::clamp(simd_dot(off, line.dir), -.7f * fabsf(step), .7f * fabsf(step));
        a.guide = line.at.y;
        a.grade = line.grade;
        float way = yawOf(line.dir) - atanf(a.slope) + atan2f(1.6f * aside, fabsf(a.v) + 1.2f);
        // No further than the tyres could follow, or a vehicle that gets off its line at speed would swing wider and wider.
        const float most = std::min(m.lock, atanf(base * (heavy ? 5.f : 8.f) / std::max(1.f, a.v * a.v)));
        float want = a.v < 0 ? 0 : std::clamp(remainderf(way - a.yaw, 2 * pi), -most, most);
        float quick = (heavy ? .75f : 1.1f) / (1 + fabsf(a.v) / 14) * std::min(1.f, fabsf(a.v) * 2);
        steer += std::clamp(want - steer, -quick * dt, quick * dt);
        if (a.joined) { // the back half hangs from the turntable and follows its own axle
            const Machine &r = fleet()[Trailer];
            P joint = jointOf(a);
            a.tail = joint - simd_normalize(joint - a.tail + P{1e-5f, 0}) * (r.length / 2 + r.hubs.back().at.z);
        }
    }
    // Pass from a link to a movement, and on to the next link.
    void enter(Agent &a) {
        for (int k = 0; k < 4; ++k) {
            if (a.turn < 0) {
                if (a.next < 0) return;
                const auto &l = net.links[size_t(a.link)];
                const auto &t = net.turns[size_t(a.next)];
                if (a.s < t.leave) return;
                a.s -= t.leave;
                a.side = across(l, a.lane, a.side, t);
                a.turn = a.next;
                a.next = a.later;
                a.later = -1;
                a.wait = 0;
            } else {
                const auto &t = net.turns[size_t(a.turn)];
                if (a.s < t.length) return;
                a.s += t.into - t.length;
                a.side -= t.shift;
                a.link = t.to; a.lane = t.lb; a.turn = -1;
                ++a.leg;
                plan(a);
            }
        }
    }
    P jointOf(const Agent &a) const { return a.axle - heading(a.yaw) * (a.machine().length / 2 + .15f - a.machine().hubs.back().at.z); }
    // Put a vehicle that was not there before on its line.
    void place(Agent &a) {
        const Machine &m = a.machine();
        const float f = -m.hubs.front().at.z, b = m.hubs.back().at.z;
        auto front = ahead(a, f), back = ahead(a, -b);
        P nose{front.at.x, front.at.z}, h = simd_normalize(nose - P{back.at.x, back.at.z} + P{1e-5f, 0});
        a.axle = nose - h * (f + b);
        a.yaw = yawOf(h);
        a.guide = front.at.y;
        a.grade = front.grade;
        a.body.wheelAngle = std::clamp(remainderf(yawOf(front.dir) - a.yaw, 2 * pi), -m.lock, m.lock);
        if (a.joined) { auto t = ahead(a, -(m.length / 2 + .15f + fleet()[Trailer].length / 2 + fleet()[Trailer].hubs.back().at.z)); a.tail = P{t.at.x, t.at.z}; }
        a.placed = true;
        a.standing = false;
    }
    // Set the body on the road over its wheels. The springs let it dip, lean and follow bumps.
    void stand(Agent &a, float dt) {
        const Machine &m = a.machine();
        const float f = -m.hubs.front().at.z, b = m.hubs.back().at.z, base = f + b;
        P h = heading(a.yaw), n = leftOf(h), bp = a.axle, fp = bp + h * base, c = bp + h * b;
        bool close = simd_distance_squared(fp, viewer) < 170 * 170;
        float yf = a.guide, yb = a.guide - a.grade * base, tilt = 0;
        // The drawn road at its line, met over a metre or so where they part.
        auto road = [&](P at, float &over, float line) {
            auto g = floor.about(at.x, at.y, line, .62f);
            float to = g.found ? g.y - line : 0, most = fabsf(a.v) * dt * .16f;
            over = a.standing ? over + std::clamp(to - over, -most, most) : to;
            return line + over;
        };
        if (close) {
            yf = road(fp, a.over[0], yf);
            yb = road(bp, a.over[1], yb);
            P w = n * (m.width * .4f);
            auto left = floor.about(fp.x + w.x, fp.y + w.y, yf, .25f), right = floor.about(fp.x - w.x, fp.y - w.y, yf, .25f);
            if (left.found && right.found) tilt = (left.y - right.y) / (m.width * .8f);
        }
        float slope = (yf - yb) / base, middle = yb + slope * b, across = atanf(tilt), up = atanf(slope), rise = slope * a.v;
        if (!a.standing || fabsf(middle - a.high.x) > .7f) { a.high = {middle, rise}; a.nose = {up, 0}; a.lean = {across, 0}; a.standing = true; }
        bool heavy = a.type >= Truck;
        float dip = std::clamp(a.a * (heavy ? .0035f : .005f), -.026f, .016f), sway = std::clamp(a.v * a.spin * (heavy ? .009f : .0065f), -.045f, .045f);
        for (float left = std::min(dt, .1f); left > 1e-5f; left -= 1 / 60.f) {
            float t = std::min(left, 1 / 60.f);
            a.high.follow(middle, rise, 17, .8f, t);
            a.nose.follow(up + dip, 0, heavy ? 8.f : 11.f, .5f, t);
            a.lean.follow(across - sway, 0, heavy ? 7.f : 10.f, .5f, t);
        }
        a.body.q = Quat::pose(a.yaw, a.nose.x, a.lean.x);
        a.body.p = V{c.x, a.high.x, c.y} + a.body.q.turn(V{0, m.cg, 0});
        a.body.v = V{h.x * a.v - n.x * a.spin * b, a.high.v, h.y * a.v - n.y * a.spin * b};
        a.body.w = V{0, -a.spin, 0};
        a.body.travelled += a.v * dt;
        for (size_t i = 0; i < a.body.wheels.size(); ++i) {
            // Wheels stay on the road while the body moves on its springs.
            const Hub &w = m.hubs[i];
            float ground = middle - slope * w.at.z - tilt * w.at.x, body = a.high.x - a.nose.x * w.at.z - a.lean.x * w.at.x;
            a.body.wheels[i].squash = std::clamp(ground - body, -.10f, .10f);
            a.body.wheels[i].spin = a.v / (w.steers ? cosf(a.body.wheelAngle) : 1) / w.radius;
            a.body.wheels[i].angle = fmodf(a.body.wheels[i].angle + a.body.wheels[i].spin * dt, 2 * pi);
        }
        if (a.joined) {
            const Machine &r = fleet()[Trailer];
            P j = jointOf(a), e = a.tail, k = simd_normalize(j - e + P{1e-5f, 0});
            float len = std::max(1.f, simd_distance(j, e)), yj = middle - slope * (m.length / 2 + .15f), yt = yj - a.grade * len;
            if (close) { auto g = floor.about(e.x, e.y, yt, .5f); if (g.found) yt = g.y; }
            P mid = j - k * (r.length / 2);
            a.rear.q = Quat::pose(yawOf(k), atanf((yj - yt) / len));
            a.rear.p = V{mid.x, yj + (yt - yj) * (r.length / 2) / len, mid.y} + a.rear.q.turn(V{0, r.cg, 0});
            a.rear.v = V{k.x * a.v, 0, k.y * a.v};
            a.rear.travelled = a.body.travelled;
            for (auto &w : a.rear.wheels) w.angle = a.body.wheels.back().angle;
        }
    }
    // A collision has knocked it off its rails: physics owns it now and the driver brakes to a stop.
    void wreck(Agent &a) {
        a.wrecked = true;
        a.signalling = 2;
        a.trip = -1;
        a.body.manualBrake = true;
        for (size_t i = 0; i < a.body.wheels.size(); ++i) a.body.wheels[i].spin = a.v / a.machine().hubs[i].radius;
    }
    void settle(Agent &a, float dt) {
        a.wreckedFor += dt;
        a.body.brakeAsk = a.wreckedFor > .35f ? .8f : 0; // reaction time
        a.body.pedal = 0;
        a.braking = a.wreckedFor > .35f;
        a.v = simd_length(a.body.v);
        a.signalling = 2;
    }
    bool visible(P p) const {
        P d = p - viewer;
        float l = simd_length(d);
        if (l < 12) return true;
        if (simd_dot(d / l, look) < .25f) return l < 60;
        return !things || things->ray(viewer, d / l, l, 3) > l - 3 ? l < reach * .95f : false;
    }
    void recycle() {
        std::erase_if(agents, [&](const std::unique_ptr<Agent> &a) {
            P p{a->body.p.x, a->body.p.z};
            float d = simd_distance(p, viewer);
            if (a->trip >= 0 || a->own) return false; // the timetable retires its own buses
            if (d > reach + 90) return true;
            if (a->wrecked) return a->wreckedFor > 45 && a->v < .5f && !visible(p);
            const auto &l = net.links[size_t(a->link)];
            bool stuck = a->turn < 0 && a->next < 0 && l.end - a->s < reachOf(*a) + 4;
            return (stuck || a->blocked > (a->turn >= 0 ? 40 : 90)) && (d > 90 || !visible(p));
        });
    }
    void supply(float dt) {
        // Keep the number of vehicles near what the counts imply for this hour.
        if ((budget += dt) < .2f) return;
        budget = 0;
        if (simd_distance(ringAt, viewer) > 50 || fabsf(ringDensity - density) > .1f * density) {
            for (auto &r : ring) r.clear();
            expected[0] = expected[1] = 0;
            ringAt = viewer;
            ringDensity = density;
            stretches([&](const Stretch &q, float far) {
                const int kind = freeway(q.link);
                expected[kind] += q.cars;
                if (far > reach * .42f) ring[kind].push_back(q);
            });
        }
        // Freeways empty faster than streets do, so each gets its own share.
        int cars[2] = {0, 0};
        for (auto &a : agents) if (a->trip < 0) ++cars[freeway(a->link)];
        for (int kind : {0, 1}) {
            float total = 0;
            for (auto &q : ring[kind]) total += q.cars;
            for (int k = 0; k < 4 && cars[0] + cars[1] < limit && float(cars[kind]) < expected[kind]; ++k, ++cars[kind]) {
                float at = dice() * total;
                for (auto &q : ring[kind]) if ((at -= q.cars) <= 0) { spawn(q.link, dice.range(q.from, q.to), true); break; }
            }
        }
    }
    // The streets within reach, in pieces of a hundred metres or so, each with the vehicles that belong on it at this
    // hour. A long one, such as the tunnel, counts only where it is near.
    struct Stretch { int link; float from, to, cars; };
    template <class Do> void stretches(Do fn) const {
        for (size_t i = 0; i < net.links.size(); ++i) {
            const auto &l = net.links[i];
            if (!eligible(l)) continue;
            const int n = std::max(1, int(l.length / 110));
            const float each = l.length / float(n), pace = std::max(5.f, l.limit / 3.6f * (l.flags & Network::Motorway ? .85f : .62f));
            for (int k = 0; k < n; ++k) {
                const auto mid = net.on(l, each * (float(k) + .5f), 0);
                const float far = simd_distance(P{mid.at.x, mid.at.z}, viewer);
                if (far > reach) continue;
                const float from = std::clamp(each * float(k), l.from, l.end), to = std::clamp(each * float(k + 1), l.from, l.end);
                fn(Stretch{int(i), from, to, l.flow * density / 3600 * each / pace}, far);
            }
        }
    }
    bool freeway(int link) const { return net.links[size_t(link)].flags & Network::Motorway; }
    std::vector<Stretch> ring[2]; // streets, freeways
    P ringAt{1e9f, 0};
    float expected[2] = {0, 0}, ringDensity = 0;

    void spawn(int link, float s, bool hidden) {
        const auto &l = net.links[size_t(link)];
        if (!onward[0][size_t(link)]) return;
        int lane = dice.below(l.lanes);
        auto q = net.lane(l, s, lane);
        P p{q.at.x, q.at.z};
        if (hidden && visible(p)) return;
        const bool fast = freeway(link);
        for (auto &a : agents) if (simd_distance(P{a->body.p.x, a->body.p.z}, p) < (fast && a->link == link && a->lane == lane ? 26.f : 11.f) || (a->joined && simd_distance_squared(P{a->rear.p.x, a->rear.p.z}, p) < 11 * 11)) return;
        for (auto &h : hazards) if (h.level(q.at.y) && simd_distance_squared(h.at, p) < 12 * 12) return;
        float r = dice();
        int type = r < .33f ? Sedan : r < .62f ? Crossover : r < .74f ? Wagon : r < .87f ? Ute : r < .95f ? Van : l.rank >= 3 ? int(Truck) : int(Van);
        Agent *a = add(type, link, lane, s);
        a->v = fast ? l.limit / 3.6f * .85f : std::min(l.limit / 3.6f * .6f, 11.f);
        settleIn(*a);
    }
};
} // namespace street
