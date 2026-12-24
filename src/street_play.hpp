#pragma once
#include "camera.hpp"
#include "street_effects.hpp"
#include "street_walker.hpp"

namespace street {
// The player in the live streets: at the wheel, stepping out of the door, on foot, riding a bus,
// or looking down from the air.
class Play {
  public:
    enum Mode { Driving, Leaving, Walking, Entering, Riding, Flying };
    struct Input {
        float pedal = 0, steer = 0;           // at the wheel
        bool handbrake = false;
        float ahead = 0, across = 0, rise = 0; // on foot and in the air
        bool run = false, jump = false;
    };
    Life life;
    Walker me;
    Effects effects;
    std::vector<std::pair<double, Crash>> events; // collisions of the last second or so, for the sound
    Mode mode = Driving;
    bool cockpit = true;       // at the wheel: from the seat, or behind the car
    bool eyes = true;          // on foot: through the eyes, or over the shoulder
    float look = 0, tilt = 0;  // glance away from straight ahead, degrees
    float yaw = 0, pitch = 0;  // view on foot and in the air, degrees
    float along = 0;           // progress through the door, seconds
    float outward = 0;         // where the driver turns once out of the car, in degrees from its nose towards their side
    P stepped{0, 0};           // where their feet were one step ago
    int side = 1;              // which door: 1 the driver's, -1 the passenger's
    bool stopFirst = false;    // brake to a halt, then get out
    Camera drone{{0, 200, 0}, 0, -35, 0, 70};
    int bus = 0;               // agent being ridden
    bool tour = false;         // in the air: follow the guided flight
    float tourAt = 0;
    V seat{.82f, 1.56f, 0};
    float shake = 0, wetFor = 0;
    const char *closed = nullptr; // the street for people on foot that the car has stopped for
    // For the display, refreshed twice a second.
    std::string street;
    int stop = -1;
    std::vector<Transit::Call> board_;
    double clock = 0;          // seconds since the start, for animation
    double modeAt = 0;         // when the mode last changed
    Mode lastMode = Driving;

    explicit Play(Scene &s) : life(s) {}

    static constexpr float turn = 180 / pi; // radians to degrees

    void begin(V at, float heading_) {
        mode = Driving;
        life.occupied = true;
        life.car.engineOn = true;
        life.doors[0] = life.doors[1] = 0;
        life.begin(at, heading_);
        look = tilt = 0;
        yaw = heading_ * turn;
        chaseYaw = heading_;
        safeAt = life.car.origin();
        safeYaw = heading_;
        stopFirst = false;
        wetFor = 0;
        eyeBase = life.car.world(driverEye());
        for (int i = 0; i < 30; ++i) settle();
        effects.clear();
    }
    // The main action key: get out, get in, board a bus, step off.
    enum Offer { None, GetOut, GetIn, Board, StepOff, Land };
    Offer offer() const {
        if (mode == Driving) return fabsf(life.car.speed()) < 14 ? GetOut : None;
        if (mode == Walking) {
            if (reachCar() < 1.7f && life.car.q.turn(V{0, 1, 0}).y > .6f) return GetIn;
            return nearbyBus() ? Board : None;
        }
        if (mode == Riding) { auto *a = agent(bus); return a && (doorOpen(*a) || (a->wrecked && a->v < .5f)) ? StepOff : None; }
        return mode == Flying ? Land : None;
    }
    void act() {
        switch (offer()) {
        case GetOut: life.release(); stopFirst = true; break;
        case GetIn: getIn(); break;
        case Board: board(); break;
        case StepOff: stepOff(); break;
        default: break;
        }
    }
    // Autopilot: the car joins the traffic until the wheel or a pedal is touched.
    bool cruising() const { return life.pilot != 0; }
    void cruise() {
        if (mode == Flying) { tour = !tour; return; }
        if (mode != Driving) return;
        if (cruising()) life.release();
        else life.engage();
    }
    void takeOff() {
        if (mode == Flying) return;
        life.release();
        Camera c = camera();
        before = mode == Riding ? Walking : mode == Leaving || mode == Entering ? Driving : mode;
        if (mode == Riding) stepOff();
        if (mode == Leaving || mode == Entering) finishIn();
        drone = c;
        if (life.scene.tunnel.at(c.position).inside) drone.position.y = life.scene.ground.surface(c.position.x, c.position.z) + 2; // up through the roof
        drone.roll = 0;
        drone.fov = 70;
        rising = 1.6f;
        mode = Flying;
        life.car.pedal = 0;
        life.car.handbrake = true;
        life.occupied = false;
        yaw = c.yaw;
        pitch = c.pitch;
    }
    // Back to the street in the same way as before take-off.
    void comeDown() {
        if (mode != Flying) return;
        mode = before;
        life.occupied = before == Driving;
        life.car.handbrake = before != Driving;
        look = tilt = 0;
    }
    bool aerial() const { return mode == Flying; }
    bool onFoot() const { return mode == Walking || mode == Riding; }

    void tick(float dt, Input in) {
        clock += dt;
        if (mode != lastMode) { lastMode = mode; modeAt = clock; }
        shake = std::max(0.f, shake - dt * 2.2f);
        Vehicle &car = life.car;
        bool driving = mode == Driving;
        if (cruising() && (fabsf(in.pedal) > .1f || fabsf(in.steer) > .1f || in.handbrake)) life.release();
        life.occupied = driving || ((mode == Leaving || mode == Entering) && (cockpit || climbed() < .9f));
        // Whoever parks lets the window down. It goes up again behind them, and when the car picks up speed.
        const bool air = !cockpit && (mode == Leaving || (mode == Entering && along >= 0) || (driving && fabsf(life.car.speed()) < 6.5f));
        life.window = std::clamp(life.window + (air ? dt : -dt) / 1.1f, 0.f, 1.f);
        // A foot on the pedal: quick to touch, slower to press right down, and quick to let go.
        float ask = driving && !stopFirst ? in.pedal : 0, press = ask * foot < 0 || fabsf(ask) < fabsf(foot) ? 7.f : fabsf(foot) < .5f ? 4.f : 1.4f;
        foot = driving ? foot + std::clamp(ask - foot, -press * dt, press * dt) : 0;
        car.pedal = foot;
        car.steer = driving ? in.steer : 0;
        car.handbrake = driving ? in.handbrake || stopFirst : true;
        // Streets for people on foot are closed to cars. The car sees them coming and brakes by itself.
        closed = driving && !cruising() ? mallAhead() : nullptr;
        car.manualBrake = closed;
        car.brakeAsk = closed ? 1 : 0;
        if (closed) car.pedal = 0;
        if (!cruising()) life.braking = driving && (car.handbrake || closed || in.pedal * car.speed() < -.1f);
        if (driving && stopFirst && fabsf(car.speed()) < .35f && fabsf(car.v.y) < .6f) getOut();
        if (mode == Leaving || mode == Entering) door(dt);
        if (mode == Walking) walk(dt, in);
        if (mode == Flying) fly(dt, in);
        if (mode == Riding) {
            ride();
            auto *r = life.transit.runOf(bus);
            if (r && r->done && r->open && r->dwell > 45) stepOff(); // the end of the route, and the driver has to go
        }
        Camera view = camera();
        P at{view.position.x, view.position.z}, ahead = heading(view.yaw / turn);
        if (mode == Flying) {
            // Fill the ground in the middle of the picture.
            float d = std::clamp(view.position.y / std::max(.18f, -sinf(view.pitch / turn)) * cosf(view.pitch / turn), 0.f, 520.f);
            at += ahead * d;
            life.traffic.reach = std::clamp(430 + view.position.y * 1.1f, 430.f, 820.f);
            life.traffic.limit = 420;
        } else { life.traffic.reach = 430; life.traffic.limit = 260; }
        life.person = mode == Walking;
        life.personAt = me.p;
        life.personV = me.v;
        life.showSelf = visibleSelf();
        embody(dt);
        life.ridden = mode == Riding ? bus : 0;
        life.physics.crashes.clear();
        life.step(dt, at, ahead);
        std::erase_if(events, [&](const auto &e) { return e.first < clock - 1.2; });
        for (auto &c : life.physics.crashes) {
            if (c.a == 0 || c.b == 0) shake = std::min(1.f, shake + c.force * .06f);
            // One loud blow, not every contact of the same collision.
            bool same = false;
            for (auto &e : events) if (simd_distance_squared(e.second.at, c.at) < 9 && clock - e.first < .22) { same = true; if (c.force > e.second.force * 1.6f) same = false; }
            if (!same && events.size() < 24) events.push_back({clock, c});
        }
        effects.update(life, dt);
        settle(dt);
        guard(dt);
        if ((noticed -= dt) < 0) { noticed = .5f; notice(); }
    }
    // Set the car back on its wheels at the last good place.
    void recover() {
        life.placeCar(safeAt + V{0, .3f, 0}, safeYaw);
        wetFor = 0;
        eyeBase = life.car.world(driverEye());
    }
    // The name of a place without cars that this one is about to enter, going the way it goes or is asked to.
    const char *mallAhead() const {
        const Vehicle &car = life.car;
        const float v = car.speed(), way = fabsf(v) > .4f ? (v > 0 ? 1.f : -1.f) : foot < 0 ? -1.f : 1.f;
        const P at{car.p.x, car.p.z}, f = simd_normalize(P{car.forward().x, car.forward().z} + P{1e-6f, 0}) * way;
        if (Malls::at(at) || (fabsf(v) < .4f && foot == 0 && !closed)) return nullptr;
        const float need = car.machine->length / 2 + .5f + v * v / 13;
        for (float s = 0; s <= need; s += .5f) if (auto *name = Malls::at(at + f * s)) return name;
        return nullptr;
    }
    bool overturned() const { return life.car.q.turn(V{0, 1, 0}).y < .45f && simd_length(life.car.v) < 2; }
    bool inWater() const { return wetFor > 0; }

    Camera camera() const {
        const Vehicle &car = life.car;
        if (mode == Flying) return drone;
        if (mode == Riding) {
            const Vehicle *b = body(bus);
            if (!b) return drone;
            return fromAxes(b->world(seat), b->q, look, tilt, 82);
        }
        if (mode == Walking) return walkCamera();
        if (mode == Leaving || mode == Entering) {
            if (along < 0) return walkCamera();
            float u = cockpit ? smooth01((mode == Leaving ? along - .42f : 1.15f - along) / .95f) : smooth01((climbed() - .7f) / 2);
            Camera in = seatCamera(), out = walkCamera();
            if (!cockpit) in = chaseCamera();
            Camera c = in;
            c.position = in.position + (out.position - in.position) * u;
            // Swing out over the sill, not through the roof.
            if (cockpit) { V up{0, 1, 0}; c.position -= up * (.10f * sinf(u * pi)); }
            c.yaw = in.yaw + remainderf(out.yaw - in.yaw, 360.f) * u;
            c.pitch = in.pitch * (1 - u) + out.pitch * u;
            c.roll = in.roll * (1 - u);
            c.fov = in.fov + (out.fov - in.fov) * u;
            return c;
        }
        (void)car;
        return cockpit ? seatCamera() : chaseCamera();
    }
    bool seated() const { return cockpit && (mode == Driving || (mode == Leaving && along < .42f) || (mode == Entering && along > 1.15f)); }
    // The person is drawn when seen from outside.
    bool visibleSelf() const {
        if (mode == Walking || (mode == Entering && along < 0)) return !eyes;
        return !cockpit && (mode == Leaving || mode == Entering || (mode == Driving && life.window > .02f));
    }
    V driverEye() const { return V{.308f, 1.27f, .18f}; }
    // How far the player has come on the way out of the car, in seconds, as seen from outside.
    float climbed() const { return mode == Leaving ? along : mode == Entering ? climbing - std::max(0.f, along) : 0; }
    P clearOf(int s) const { // beside the back door, where the front one swings past
        V w = life.car.world(V{1.36f * s, 0, .86f});
        return P{w.x, w.z};
    }
    P doorSpot(int s) const {
        V w = life.car.world(V{1.42f * s, 0, -.25f});
        return P{w.x, w.z};
    }
    Agent *agent(int id) const { for (auto &a : life.traffic.agents) if (a->id == id) return a.get(); return nullptr; }

    Agent *nearbyBus() const {
        for (auto &a : life.traffic.agents) {
            if (a->trip < 0 || !doorOpen(*a) || life.transit.last(*life.transit.runOf(a->id))) continue;
            V l = a->body.local(me.p);
            float hz = a->machine().length / 2;
            if (l.x > -4.2f && l.x < -.9f && l.z > -hz - 1 && l.z < hz * .5f) return a.get();
        }
        return nullptr;
    }

  private:
    float noticed = 0, foot = 0;
    void notice() {
        const auto &net = life.scene.network;
        V at = mode == Driving ? life.car.p : mode == Flying ? drone.position : me.p;
        P p{at.x, at.z};
        const float along = life.car.q.yaw(), high = at.y;
        const bool under = life.scene.tunnel.at(at).inside;
        auto n = net.nearest(p, mode == Flying ? 60 : 34, mode == Driving ? &along : nullptr, mode == Flying && !under ? nullptr : &high);
        if (n.link >= 0 && !net.names[size_t(net.links[size_t(n.link)].name)].empty()) street = net.names[size_t(net.links[size_t(n.link)].name)];
        else if (n.link < 0) street.clear();
        const std::string deep = "Northbridge Tunnel";
        if (under) street = deep;
        else if (street == deep) street = "Graham Farmer Freeway";
        stop = -1;
        board_.clear();
        if (mode != Walking) return;
        float best = 13;
        for (size_t i = 0; i < life.transit.stops.size(); ++i) {
            const auto &o = life.transit.stops[i];
            float d = o.link < 0 ? 1e9f : simd_distance(P{o.kerb.x, o.kerb.z}, p);
            if (d < best) { best = d; stop = int(i); }
        }
        if (stop >= 0) board_ = life.transit.departures(stop, 5, 5400);
    }
    float chaseYaw = 0, chaseY = 0, chaseBack = 7.4f, rising = 0, wasEyes = 1;
    V eyeBase{0, 0, 0};
    V safeAt{0, 0, 0};
    float safeYaw = 0, safeClock = 0, waiting = 0;
    Mode before = Driving;
    std::vector<Vehicle *> close;
    std::vector<Bystander> folk; // people within reach

    static Camera fromAxes(V at, const Quat &q, float look, float tilt, float fov) {
        // Turn the head inside the car: about the car's up axis, then nod.
        float a = look / turn, b = tilt / turn;
        V f = q.turn(V{sinf(a) * cosf(b), sinf(b), -cosf(a) * cosf(b)}), u = q.turn(V{-sinf(a) * sinf(b), cosf(b), cosf(a) * sinf(b)});
        Camera c{at, atan2f(f.x, -f.z) * turn, asinf(std::clamp(f.y, -1.f, 1.f)) * turn, 0, fov};
        V r = c.right(), level = simd_cross(r, c.forward());
        c.roll = atan2f(simd_dot(u, r), simd_dot(u, level)) * turn;
        // Camera::right turns by +roll towards -up, so the sign follows that.
        Camera t = c;
        if (simd_dot(t.up(), u) < .9999f) { t.roll = -c.roll; if (simd_dot(t.up(), u) > simd_dot(c.up(), u)) c = t; }
        return c;
    }
    Camera seatCamera() const {
        const Vehicle &car = life.car;
        Camera c = fromAxes(car.world(driverEye()), car.q, look, tilt + 1.2f, 87);
        float s = shake * shake;
        c.yaw += s * 1.6f * sinf(float(clock) * 47);
        c.pitch += s * 1.3f * sinf(float(clock) * 39 + 1);
        return c;
    }
    Camera chaseCamera() const {
        const Vehicle &car = life.car;
        float speed = simd_length(car.v), quick = std::min(1.f, speed / 28);
        V focus = car.p + V{0, .95f, 0};
        float a = chaseYaw + look / turn;
        P d = heading(a);
        V eye = V{focus.x - d.x * chaseBack, chaseY, focus.z - d.y * chaseBack};
        Camera c{eye, a * turn, atan2f(focus.y - eye.y, chaseBack) * turn + tilt + 3, 0, 64 + 10 * quick};
        float s = shake * shake;
        c.yaw += s * 1.1f * sinf(float(clock) * 43);
        c.pitch += s * .9f * sinf(float(clock) * 37 + 1);
        return c;
    }
    Camera walkCamera() const {
        float bob = me.grounded ? std::min(1.f, me.pace / 2) : 0, step = me.gait * 2 * pi / 1.5f;
        V feet = me.p;
        float eye = me.down > .5f ? .45f : Walker::eye;
        if (eyes || mode == Leaving || (mode == Entering && along >= 0)) {
            Camera c{feet + V{0, eye + bob * .022f * sinf(step * 2), 0}, yaw, pitch, 0, 74};
            c.position += c.right() * (bob * .016f * sinf(step));
            return c;
        }
        // Over the right shoulder, pulled in by walls and the ground.
        float a = yaw / turn, b = pitch / turn;
        V pivot = feet + V{0, 1.52f, 0};
        P f = heading(a), r{-f.y, f.x};
        V shoulder = pivot + V{r.x, 0, r.y} * .38f;
        float back = 2.75f;
        P from{shoulder.x, shoulder.z};
        back = std::min(back, life.scene.obstacles.ray(from, -f, back + .3f, shoulder.y) - .3f);
        for (auto *v : const_cast<Life &>(life).bodiesNear(me.p, 6)) back = std::min(back, bodyRay(*v, from, -f, back + .2f, shoulder.y) - .2f);
        back = std::max(.35f, back);
        V eyeAt = shoulder - V{f.x * cosf(b), sinf(b), f.y * cosf(b)} * back;
        float floor_ = life.scene.floor.height(eyeAt.x, eyeAt.z, feet.y + .6f);
        eyeAt.y = std::max(eyeAt.y, floor_ + .25f);
        return {eyeAt, yaw, pitch, 0, 66};
    }
    // Distance along a level ray to the side of a vehicle.
    static float bodyRay(const Vehicle &b, P from, P d, float most, float y) {
        const Machine &m = *b.machine;
        if (y > b.p.y - m.cg + m.height || y < b.p.y - m.cg) return most;
        P f = simd_normalize(P{b.forward().x, b.forward().z} + P{1e-6f, 0}), r{-f.y, f.x}, o = from - P{b.p.x, b.p.z};
        float lo = 0, hi = most;
        for (int k = 0; k < 2; ++k) {
            P axis = k ? f : r;
            float h = k ? m.length / 2 : m.width / 2, a = simd_dot(o, axis), c = simd_dot(d, axis);
            if (fabsf(c) < 1e-5f) { if (fabsf(a) > h) return most; continue; }
            float t0 = (-h - a) / c, t1 = (h - a) / c;
            if (t0 > t1) std::swap(t0, t1);
            lo = std::max(lo, t0);
            hi = std::min(hi, t1);
        }
        return lo < hi ? lo : most;
    }
    void settle(float dt = 1 / 30.f) {
        // The chase camera trails the car and keeps out of walls and hillsides.
        const Vehicle &car = life.car;
        if (!car.machine) return;
        V f = car.forward();
        float want = car.speed() < -1.5f && mode == Driving ? chaseYaw : yawOf(simd_normalize(P{f.x, f.z} + P{1e-6f, 0}));
        chaseYaw += remainderf(want - chaseYaw, 2 * pi) * (1 - expf(-dt * (2.6f + std::min(4.f, simd_length(car.v) * .22f))));
        P d = heading(chaseYaw + look / turn), from{car.p.x, car.p.z};
        float room = life.scene.obstacles.ray(from, -d, 8.2f, car.p.y + 1.6f) - .45f, back = std::clamp(room, 2.6f, 7.4f);
        chaseBack += (back - chaseBack) * (1 - expf(-dt * (back < chaseBack ? 12 : 2.5f)));
        V eye{car.p.x - d.x * chaseBack, car.p.y + 1.95f, car.p.z - d.y * chaseBack};
        float ground = life.scene.floor.height(eye.x, eye.z, car.p.y + 2.2f);
        float y = std::max(eye.y - tilt * .02f, ground + 1.25f);
        if (const auto in = life.scene.tunnel.at(eye); in.inside) y = std::min(y, eye.y - in.up + Tunnel::room - .45f);
        chaseY += (y - chaseY) * (1 - expf(-dt * 7));
        if (fabsf(chaseY - y) > 6) chaseY = y;
    }
    void guard(float dt) {
        // Remember where the car last stood properly on a road, and notice the river.
        Vehicle &car = life.car;
        bool wet = car.p.y < -.35f || !life.scene.ground.inside(car.p.x, car.p.z, 1);
        if (wet) { wetFor += dt; car.v *= 1 - std::min(1.f, dt * 1.6f); car.v.y = std::max(car.v.y, -1.2f); if (wetFor > 2.2f) recover(); return; }
        wetFor = 0;
        if ((safeClock += dt) < 1) return;
        safeClock = 0;
        bool good = car.q.turn(V{0, 1, 0}).y > .93f;
        for (auto &w : car.wheels) good &= w.grounded;
        if (good && (life.scene.ground.onRoad(car.p.x, car.p.z) || life.scene.tunnel.at(car.p).inside)) { safeAt = car.origin(); safeYaw = car.q.yaw(); }
    }
    // The player's own figure.
    void embody(float dt) {
        Person &q = life.self;
        q.figure = Figures::player;
        q.p = me.p;
        q.yaw = me.facing;
        q.idle = Figures::Breathe;
        q.height = 1;
        float speed = me.pace;
        q.moving += (std::clamp((speed - .1f) / .4f, 0.f, 1.f) - q.moving) * (1 - expf(-dt * 9));
        q.running += ((speed > 2.6f ? 1.f : 0.f) - q.running) * (1 - expf(-dt * 7));
        q.walk = Figures::Brisk;
        const auto &f = life.figures.figures[size_t(q.figure)];
        const auto &l = life.figures.loop(f.woman, q.running > .5f ? int(Figures::Run) : q.walk);
        q.stride += speed / l.speed * l.rate * dt;
        q.idleAt += dt * 12;
        q.lean += ((me.down > .4f ? 1.f : 0.f) - q.lean) * (1 - expf(-dt * 7));
        q.balance(dt);
        q.climbs = false;
        if (mode == Driving || mode == Leaving || (mode == Entering && along >= 0)) climb(dt);
    }
    // How the driver gets out, as seen from outside: the door opens, they swing their legs over the sill, stand up, step
    // clear of the door and shut it behind them. Getting in is the same backwards.
    static constexpr float climbing = 3;
    void climb(float dt) {
        Person &q = life.self;
        const Vehicle &car = life.car;
        const auto &f = life.figures.figures[size_t(q.figure)];
        const float t = climbed(), s = mode == Driving ? 1.f : float(side), quarter = 1.46f, high = .46f;
        auto part = [&](float from, float to) { return smooth01((t - from) / (to - from)); };
        const float swing = part(.42f, 1.18f), rise = part(1.12f, 2), aside = part(1.94f, 2.84f);
        Figures::Limbs l;
        l.stand = rise;
        l.drive = 1 - part(.36f, .96f);
        l.lean = .07f * (1 - swing) + .16f * swing * (1 - rise) + .56f * sinf(pi * powf(rise, .8f));
        q.yaw = car.q.yaw() + s * quarter * swing;
        // From a place in the figure's frame to the street.
        auto out = [&](V w) { const float c = cosf(q.yaw), n = sinf(q.yaw); return V{w.x * c - w.z * n, 0, w.x * n + w.z * c}; };
        q.p = car.world(V{(.37f + .17f * swing) * s, 0, .16f + .04f * swing});
        if (rise <= 0) l.hip = high;
        else { // the feet stay where they came down
            static thread_local simd_float4 rows[Figures::joints * 3];
            const V down = life.figures.climb(f, {0, 0, .16f, high}, q.idleAt, rows), now = life.figures.climb(f, l, q.idleAt, rows);
            q.p += out(down) - out(now);
            const float road = life.scene.floor.height(q.p.x, q.p.z, car.origin().y + .5f);
            q.p.y += (road - q.p.y) * rise;
        }
        q.limbs = l;
        q.climbs = aside <= 0;
        if (q.climbs) return;
        const V from = q.p;
        q.p = from + (me.p - from) * aside;
        const float step = simd_distance(P{q.p.x, q.p.z}, stepped) / std::max(dt, 1e-3f), pace = step < 3 ? step : 0;
        const P went = P{q.p.x, q.p.z} - stepped;
        stepped = P{q.p.x, q.p.z};
        q.yaw += remainderf(car.q.yaw() + outward * s / turn - q.yaw, 2 * pi) * aside;
        q.moving = std::clamp(pace / .5f, 0.f, 1.f);
        q.running = 0;
        const auto &walk = life.figures.loop(f.woman, q.walk);
        q.stride += (simd_dot(went, heading(q.yaw)) < 0 ? -pace : pace) / walk.speed * walk.rate * dt;
    }
    // Through the door ------------------------------------------------------------------------------
    void getOut() {
        stopFirst = false;
        side = clearSpot(1) || !clearSpot(-1) ? 1 : -1;
        P s = cockpit ? doorSpot(side) : clearOf(side);
        me = Walker{};
        me.p = V{s.x, life.scene.floor.height(s.x, s.y, life.car.origin().y + .5f), s.y};
        me.facing = life.car.q.yaw() + (cockpit ? 0 : outward * float(side) / turn);
        yaw = me.facing * turn;
        stepped = s;
        pitch = -2;
        eyes = cockpit;
        mode = Leaving;
        along = 0;
    }
    bool clearSpot(int s) const {
        P at = doorSpot(s), from{life.car.p.x, life.car.p.z}, d = at - from;
        float l = simd_length(d);
        if (life.scene.obstacles.ray(from, d / l, l + .4f, life.car.p.y + .6f) < l + .3f) return false;
        for (auto &p : life.parked) if (simd_distance(P{p.body.p.x, p.body.p.z}, at) < 1.6f) return false;
        return true;
    }
    void getIn() {
        P me_{me.p.x, me.p.z};
        side = simd_distance(me_, doorSpot(1)) <= simd_distance(me_, doorSpot(-1)) + .6f ? 1 : -1;
        cockpit = eyes;
        outward = 0;
        mode = Entering;
        along = -1;
        waiting = 0;
    }
    // From the person to the nearest side of the car.
    float reachCar() const {
        V l = life.car.local(me.p);
        const Machine &m = *life.car.machine;
        return fabsf(l.y) > 1.5f ? 1e3f : hypotf(std::max(0.f, fabsf(l.x) - m.width / 2), std::max(0.f, fabsf(l.z) - m.length / 2));
    }
    void approach(float dt) {
        // Walk round the nearer end of the car to the door.
        V l = life.car.local(me.p);
        const Machine &m = *life.car.machine;
        float hx = m.width / 2 + .52f, hz = m.length / 2 + .55f, end = l.z > 0 ? 1.f : -1.f, at = cockpit ? -.25f : .86f;
        V to{hx * side, 0, at};
        if (l.x * side < m.width / 2 + .1f) to = fabsf(l.z) < hz - .25f ? V{l.x > 0 ? hx : -hx, 0, end * hz} : V{hx * side, 0, end * hz};
        V goal = life.car.world(to);
        P d = P{goal.x, goal.z} - P{me.p.x, me.p.z};
        float left = simd_length(d);
        close.clear();
        for (auto *v : life.bodiesNear(me.p, 9)) close.push_back(v);
        life.crowd.near(me.p, 2.5f, folk);
        me.step(life.scene.floor, life.scene.obstacles, close, folk, {life.crowd.guide(P{me.p.x, me.p.z}, me.p.y, P{me.v.x, me.v.z}, d / std::max(left, .01f)), left > 2.2f, false}, dt);
        jostle();
        yaw += remainderf(yawOf(d) * turn - yaw, 360.f) * (1 - expf(-dt * 6));
        pitch += (-6 - pitch) * (1 - expf(-dt * 4));
        waiting += dt;
        V k = life.car.world(V{hx * side, 0, at});
        if (simd_distance(P{k.x, k.z}, P{me.p.x, me.p.z}) < .42f || waiting > 6) along = 0;
    }
    void door(float dt) {
        if (along < 0) { approach(dt); return; }
        along += dt;
        float &d = life.doors[side > 0 ? 0 : 1];
        d = cockpit ? smooth01(along / .42f) * (1 - smooth01((along - 1.35f) / .40f)) : smooth01((climbed() - .04f) / .62f) * (1 - smooth01((climbed() - 2.32f) / .62f));
        if (mode == Entering) {
            // Close the last steps to the door while it opens.
            P s = cockpit ? doorSpot(side) : clearOf(side);
            float k = 1 - expf(-dt * 7);
            me.p.x += (s.x - me.p.x) * k;
            me.p.z += (s.y - me.p.z) * k;
            yaw += remainderf(life.car.q.yaw() * turn - yaw, 360.f) * k;
        }
        if (along < (cockpit ? 1.8f : climbing)) return;
        d = 0;
        if (mode == Leaving) { mode = Walking; life.car.engineOn = false; look = tilt = 0; }
        else finishIn();
    }
    void finishIn() {
        mode = Driving;
        cockpit = eyes;
        life.doors[0] = life.doors[1] = 0;
        life.car.engineOn = true;
        look = tilt = 0;
        chaseYaw = life.car.q.yaw();
    }
    // What a bump does to the other person and to the player.
    void jostle() {
        for (auto &b : me.bumps) {
            life.crowd.bump(b.id, b.n, b.into);
            if (b.into > .4f) life.self.swaying -= b.n * std::min(b.into, 3.f) * .9f;
        }
    }
    void walk(float dt, const Input &in) {
        P f = heading(yaw / turn), r{-f.y, f.x};
        Walker::Want w{f * in.ahead + r * in.across, in.run, in.jump};
        close.clear();
        for (auto *v : life.bodiesNear(me.p, 9)) close.push_back(v);
        // Round people in good time, as anybody would, and into them only when there is no way round.
        const float pace = w.run ? Walker::sprint : Walker::walking;
        life.personWish = w.go * pace;
        w.go = life.crowd.guide(P{me.p.x, me.p.z}, me.p.y, P{me.v.x, me.v.z}, w.go * pace) / pace;
        life.crowd.near(me.p, 2.5f, folk);
        me.step(life.scene.floor, life.scene.obstacles, close, folk, w, dt);
        jostle();
        if (me.blow > 0) shake = 1;
    }
    const Vehicle *body(int id) const { auto *a = agent(id); return a ? &a->body : nullptr; }
    bool doorOpen(const Agent &a) const { auto *r = const_cast<Transit &>(life.transit).runOf(a.id); return r && r->door > .8f && r->open; }
    // As a bus passenger.
    void board() {
        Agent *a = nearbyBus();
        if (!a) return;
        bus = a->id;
        // A window seat on the left, facing forward, with a view ahead past the front door.
        auto seats = build::busSeats(a->type - BusClass);
        life.mySeat = 0;
        float best = 1e9f;
        for (size_t i = 0; i < seats.size(); ++i) {
            float cost = fabsf(seats[i].z + (a->joined ? .9f : 1.6f)) + (seats[i].x < -.8f ? 0 : 5);
            if (cost < best) { best = cost; life.mySeat = int(i); }
        }
        seat = seats[size_t(life.mySeat)] + V{.05f, 1.22f, -.06f};
        life.seatedOn = 0;
        look = tilt = 0;
        mode = Riding;
    }
    void ride() {
        auto *a = agent(bus);
        if (!a) { mode = Walking; return; } // the trip has ended
        V p = a->body.world(V{-1.9f, 0, -a->machine().length / 2 + 1.0f});
        me.p = V{p.x, life.scene.floor.height(p.x, p.z, a->body.origin().y + .5f), p.z};
        me.v = V{0, 0, 0};
        yaw = a->body.q.yaw() * turn - 90;
    }
    void stepOff() {
        ride();
        mode = Walking;
        pitch = 0;
        bus = 0;
        look = tilt = 0;
    }
    void fly(float dt, const Input &in) {
        if (tour) {
            if (in.ahead != 0 || in.across != 0 || in.rise != 0) { tour = false; }
            else {
                tourAt = tourAt >= 40 ? 0 : tourAt + dt * .55f;
                float fov = drone.fov;
                drone = pathAt(std::min(40.f, tourAt));
                if (fabsf(fov - 70) > .5f) drone.fov = fov;
                yaw = drone.yaw; pitch = drone.pitch; glide = V{0, 0, 0};
                return;
            }
        }
        drone.roll *= 1 - std::min(1.f, dt * 3);
        // Free flight. Speed grows with height, so both alleys and suburbs are easy to cross.
        // In the tunnel the road below counts, not the city above it.
        const auto &tunnel = life.scene.tunnel;
        const V from = drone.position;
        const bool under = tunnel.at(from).inside;
        float ground = life.scene.floor.height(from.x, from.z, under ? from.y + .5f : 400), high = std::max(2.f, drone.position.y - std::max(0.f, ground < 399 ? ground : 0.f));
        float fast = (8 + std::min(110.f, high * .45f)) * (in.run ? 3.2f : 1.f);
        V want = drone.forward() * in.ahead + drone.right() * in.across + V{0, 1, 0} * in.rise;
        glide += (want * fast - glide) * (1 - expf(-dt * 4));
        drone.position += glide * dt;
        if (rising > 0) { rising -= dt; drone.position.y += dt * 26 * smooth01(rising); drone.position -= V{drone.forward().x, 0, drone.forward().z} * (dt * 10); pitch += (-24 - pitch) * dt * 1.4f; }
        drone.yaw = yaw;
        drone.pitch = pitch;
        float floor_ = std::max(1.6f, ground < 399 ? ground + (under ? .6f : 1.4f) : 1.6f), roof = under ? from.y - tunnel.at(from).up + Tunnel::room - .5f : 1500;
        drone.position.y = std::clamp(drone.position.y, floor_, roof);
        if (const auto now = tunnel.at(drone.position), was = tunnel.at(from); under && !now.inside && std::min(was.from, was.to) > 2) { drone.position = from; glide = V{0, 0, 0}; }
        const auto &g = life.scene.ground;
        drone.position.x = std::clamp(drone.position.x, g.x0 - 900, g.x1 + 900);
        drone.position.z = std::clamp(drone.position.z, g.z0 - 900, g.z1 + 900);
    }
    V glide{0, 0, 0};
};
} // namespace street
