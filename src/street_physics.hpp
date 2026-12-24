#pragma once
#include "street_floor.hpp"
#include <memory>

// A small rigid-body engine for vehicles: six degrees of freedom, sprung wheels on the exact road
// surface, tyres with combined slip, oriented-box collisions solved with impulses, and crush damage.
// Vehicle axes: +x right, +y up, -z forward. Units are metres, kilograms, newtons and seconds.
namespace street {
struct Quat {
    float x = 0, y = 0, z = 0, w = 1;
    static Quat about(V axis, float a) {
        float s = sinf(a / 2);
        return {axis.x * s, axis.y * s, axis.z * s, cosf(a / 2)};
    }
    Quat operator*(Quat b) const {
        return {w * b.x + x * b.w + y * b.z - z * b.y, w * b.y - x * b.z + y * b.w + z * b.x,
                w * b.z + x * b.y - y * b.x + z * b.w, w * b.w - x * b.x - y * b.y - z * b.z};
    }
    V turn(V v) const {
        V u{x, y, z}, t = simd_cross(u, v) * 2;
        return v + t * w + simd_cross(u, t);
    }
    V back(V v) const { return Quat{-x, -y, -z, w}.turn(v); }
    void advance(V omega, float dt) {
        Quat d = Quat{omega.x * dt / 2, omega.y * dt / 2, omega.z * dt / 2, 0} * *this;
        x += d.x; y += d.y; z += d.z; w += d.w;
        float k = 1 / sqrtf(x * x + y * y + z * z + w * w);
        x *= k; y *= k; z *= k; w *= k;
    }
    // Heading clockwise from north, then pitch (nose up) and roll (right side down).
    static Quat pose(float yaw, float pitch = 0, float roll = 0) {
        return about(V{0, 1, 0}, -yaw) * about(V{1, 0, 0}, pitch) * about(V{0, 0, 1}, -roll);
    }
    float yaw() const { V f = turn(V{0, 0, -1}); return atan2f(f.x, -f.z); }
    float pitch() const { return asinf(std::clamp(turn(V{0, 0, -1}).y, -1.f, 1.f)); }
    float roll() const { V r = turn(V{1, 0, 0}); return -asinf(std::clamp(r.y, -1.f, 1.f)); }
};

struct Box { V centre, half; };
struct Hub { V at; float radius; bool steers, driven; };

struct Machine { // what a vehicle is made of
    float mass = 1520, cg = .55f;          // centre of mass above the ground
    V inertia{2100, 2350, 560};            // about right, up, forward
    std::vector<Hub> hubs;                 // wheel centres at rest, from the ground centre of the body
    std::vector<Box> boxes;                // collision shape
    float rate = 34000, damp = 3400, travel = .20f, sway = 14000; // spring, damper, bump travel, anti-roll
    float grip = 1.02f, slipX = .105f, slipY = .135f;             // friction, and the slips at its peak
    float lock = .62f;                     // most road-wheel angle, radians
    float steering = 14.5f;                // how much further the steering wheel turns than the road wheels
    float power = 135000, torque = 235;    // watts and newton metres at the crank
    float brakes = 9.5f;                   // most deceleration the brakes can ask for
    float drag = .42f, roll = .013f;       // half rho Cd A, rolling resistance
    float gears[7] = {3.55f, 2.10f, 1.45f, 1.10f, .84f, .66f, .58f}, final = 3.9f, reverse = 3.4f;
    int count = 6;
    float length = 4.6f, width = 1.85f, height = 1.47f;
};

struct Dent { V at, push; float radius; }; // local place, displacement at its centre, reach

struct Body {
    V p{0, 0, 0}, v{0, 0, 0}, w{0, 0, 0};
    Quat q;
    float inverse = 0;    // one over the mass, zero while something else moves it
    V inertia{0, 0, 0};   // inverse, about the local axes
    V push(V torque) const { return q.turn(q.back(torque) * inertia); }
    V velocity(V at) const { return v + simd_cross(w, at - p); }
    void hit(V impulse, V at) {
        v += impulse * inverse;
        w += push(simd_cross(at - p, impulse));
    }
    float resistance(V at, V n) const { // effective inverse mass along n
        V r = at - p;
        return inverse + simd_dot(simd_cross(push(simd_cross(r, n)), r), n);
    }
};

struct Wheel {
    float spin = 0, angle = 0, squash = 0, load = 0, slipX = 0, slipY = 0, skid = 0, road = 0;
    bool grounded = false;
    int surface = 0;
};

struct Vehicle : Body {
    const Machine *machine = nullptr;
    std::vector<Wheel> wheels;
    // Controls: pedal from -1 (brake, then reverse) to 1, steer from -1 to 1.
    float pedal = 0, steer = 0, wheelAngle = 0, wheelRate = 0;
    bool handbrake = false, dynamic = false, engineOn = true, manualBrake = false;
    float brakeAsk = 0;
    int gear = 1;
    float rpm = 800, shift = 0, travelled = 0, idle = 0;
    // Damage.
    std::vector<Dent> dents;
    float health = 1, pull = 0, lastHit = 0; // engine health, steering pull, strength of the latest blow
    float hitClock = 1e9f;
    int id = 0;

    void place(const Machine &m, V ground, float yaw, float pitch = 0, float roll = 0) {
        machine = &m;
        wheels.assign(m.hubs.size(), {});
        q = Quat::pose(yaw, pitch, roll);
        p = ground + q.turn(V{0, m.cg, 0});
        v = w = V{0, 0, 0};
    }
    // The point on the ground between the wheels, which the meshes use as their origin.
    V origin() const { return p - q.turn(V{0, machine->cg, 0}); }
    V local(V world) const { return q.back(world - p) + V{0, machine->cg, 0}; }
    V world(V l) const { return p + q.turn(l - V{0, machine->cg, 0}); }
    V forward() const { return q.turn(V{0, 0, -1}); }
    float speed() const { return simd_dot(v, forward()); }
    void wake() {
        if (dynamic) return;
        dynamic = true;
        inverse = 1 / machine->mass;
        inertia = V{1 / machine->inertia.x, 1 / machine->inertia.y, 1 / machine->inertia.z};
    }
};

struct Crash { V at; float force; int a, b; }; // for sound, sparks and glass

class Physics {
  public:
    const Floor *floor = nullptr;
    Obstacles *things = nullptr;
    std::vector<Crash> crashes;
    struct Joint { Vehicle *a, *b; V la, lb; }; // a pin between two vehicles, in each one's own frame
    std::vector<Joint> joints;
    struct Broken { int post; V push; float force; };
    std::vector<Broken> broken; // posts knocked down in this step
    static constexpr float gravity = 9.81f;
    float tick = 1 / 240.f;

    // Move everything by a whole frame, in equal steps, so what is drawn is never a fraction of a step behind.
    void advance(std::vector<Vehicle *> &all, float dt) {
        dt = std::min(dt, .1f);
        int steps = std::max(1, int(ceilf(dt * 240 - .01f)));
        tick = dt / float(steps);
        for (int i = 0; i < steps; ++i) step(all);
    }
    void step(std::vector<Vehicle *> &all) {
        contacts.clear();
        for (auto *c : all)
            if (c->dynamic) {
                c->v.y -= gravity * tick;
                c->hitClock += tick;
                run(*c);
            }
        // A moving car sweeps up neighbours that are still on rails.
        for (size_t i = 0; i < all.size(); ++i)
            for (size_t j = i + 1; j < all.size(); ++j) {
                Vehicle &a = *all[i], &b = *all[j];
                if (!a.dynamic && !b.dynamic) continue;
                float reach = (a.machine->length + b.machine->length) / 2 + .8f;
                if (simd_length_squared(a.p - b.p) > reach * reach || (a.id == -b.id && a.id)) continue; // halves of one bus
                collide(a, b);
            }
        for (auto &j : joints)
            if (j.a->dynamic != j.b->dynamic) { j.a->wake(); j.b->wake(); }
        for (auto *c : all)
            if (c->dynamic) world(*c);
        solve();
        for (auto *c : all)
            if (c->dynamic) {
                c->p += c->v * tick;
                c->q.advance(c->w, tick);
                c->travelled += c->speed() * tick;
            }
    }

  private:
    struct Contact {
        Vehicle *a, *b; // b may be null for the fixed world
        V at, n;        // n points from b into a
        float depth, bounce, friction, jn = 0, jt = 0, ju = 0, mass = 0, target = 0, approach = 0;
        int post = -1;
        bool soft = false;
        float ease = 2.2f; // how fast it may push apart what already overlaps
    };
    std::vector<Contact> contacts;

    // Wheels, drivetrain, brakes and air ----------------------------------------------------------
    void run(Vehicle &c) {
        const Machine &m = *c.machine;
        V up = c.q.turn(V{0, 1, 0}), ahead = c.forward(), right = c.q.turn(V{1, 0, 0});
        float vf = simd_dot(c.v, ahead), speed = simd_length(c.v);
        // Steering, at the pace of a pair of hands: they get going, turn and slow down again. A full turn asks for a
        // firm corner at this speed and no more. Let go, and the wheel runs back by itself as the car rolls.
        const float base = m.hubs.back().at.z - m.hubs.front().at.z, firm = atanf(6.6f * base * (1 / std::max(1.f, vf * vf) + 1 / 1800.f));
        float want = std::clamp(c.steer, -1.f, 1.f) * std::min(m.lock, firm) + c.pull * std::min(1.f, speed / 8);
        const bool back = c.steer == 0 || want * c.wheelAngle < 0;
        const float pace = (back ? 6 : 5) * (1 + .4f * std::max(0.f, 1 - speed / 14)); // quicker in a slow corner
        const float most = (c.steer == 0 ? std::min(9.6f, 1.2f + 1.5f * speed) : 7.9f) / m.steering, start = 80 / m.steering;
        c.wheelRate += std::clamp(pace * pace * (want - c.wheelAngle) - 2 * pace * c.wheelRate, -start, start) * tick;
        c.wheelRate = std::clamp(c.wheelRate, -most, most);
        c.wheelAngle = std::clamp(c.wheelAngle + c.wheelRate * tick, -m.lock, m.lock);
        // The pedal: brake while still rolling the other way, otherwise drive.
        bool braking = c.manualBrake ? c.brakeAsk > 0 : c.pedal * vf < 0 && fabsf(vf) > .5f;
        float drive = c.manualBrake ? c.pedal : braking ? 0 : c.pedal, brake = c.manualBrake ? c.brakeAsk : braking ? fabsf(c.pedal) : 0;
        if (!c.manualBrake && c.pedal == 0 && fabsf(vf) < 1.2f) brake = std::max(brake, .25f);
        if (drive < -.05f && vf < .6f) c.gear = -1;
        else if (c.gear < 0 && drive > .05f) c.gear = 1;
        float driven = 0;
        int count = 0;
        for (size_t i = 0; i < m.hubs.size(); ++i) if (m.hubs[i].driven) { driven += c.wheels[i].spin; ++count; }
        driven /= std::max(1, count);
        float ratio = (c.gear < 0 ? -m.reverse : m.gears[c.gear - 1]) * m.final;
        float turn = fabsf(driven * ratio) * 9.549f;
        c.rpm += (std::max(820.f, turn + 900 * fabsf(drive) * std::max(0.f, 1 - turn / 2600)) - c.rpm) * std::min(1.f, tick * 14);
        c.shift = std::max(0.f, c.shift - tick);
        if (c.gear > 0 && c.shift <= 0) {
            if (turn > 2300 + 3900 * fabsf(drive) && c.gear < m.count) { ++c.gear; c.shift = .28f; }
            else if (c.gear > 1 && turn < 1250 + 1500 * fabsf(drive)) { --c.gear; c.shift = .22f; }
        }
        float crank = std::min(m.torque, m.power / std::max(60.f, c.rpm * .10472f)) * (.72f + .28f * std::min(1.f, c.rpm / 3000));
        float converter = 1 + .85f * std::max(0.f, 1 - turn / 2100);
        float thrust = c.engineOn ? fabsf(drive) * crank * converter * c.health * (c.shift > 0 ? .25f : 1.f) * ratio : 0;
        float overrun = c.gear > 0 && drive == 0 && fabsf(vf) > 2 ? -.06f * m.torque * ratio * (vf > 0 ? 1 : -1) : 0;

        // Springs first: axle loads feed the tyres and the anti-roll bars.
        size_t n = m.hubs.size();
        V at[8], normal[8];
        // What each wheel carries at rest: the axle nearer to the middle takes more.
        const float before = -m.hubs.front().at.z, behind = m.hubs.back().at.z;
        auto due = [&](const Hub &h) { return m.mass * gravity * (h.at.z < 0 ? behind : before) / (before + behind) / (float(n) / 2); };
        for (size_t i = 0; i < n; ++i) {
            Wheel &t = c.wheels[i];
            const Hub &h = m.hubs[i];
            V top = c.world(h.at + V{0, m.travel, 0});
            auto hit = floor->under(top.x, top.z, top.y - h.radius + .45f, .02f);
            if (hit.found && t.grounded && fabsf(hit.y - t.road) < .5f) {
                // Follow the slope. A tyre rolls up or down a sudden step, over a metre or so where one piece of
                // road meets the next, and more sharply at a kerb.
                const V go = c.velocity(V{top.x, hit.y, top.z}) * tick;
                t.road -= (hit.normal.x * go.x + hit.normal.z * go.z) / std::max(.3f, hit.normal.y);
                const float most = hypotf(go.x, go.z) * (hit.road ? .12f : .45f) + tick * .05f;
                hit.y = t.road + std::clamp(hit.y - t.road, -most, most);
            }
            t.road = hit.y;
            float gap = hit.found ? (top.y - hit.y) / std::max(.3f, up.y) - h.radius : 1e3f; // hub drop to touch the ground
            float squash = m.travel - gap; // zero at rest height
            const float last = t.squash;
            t.grounded = hit.found && squash > -.10f && up.y > .25f;
            t.squash = t.grounded ? std::clamp(squash, -.10f, .16f) : std::max(-.10f, t.squash - tick * 1.5f);
            normal[i] = hit.normal;
            at[i] = V{top.x, hit.y, top.z};
            const float rest = due(h) / m.rate; // sag that carries the car's own weight
            const float sink = std::clamp((t.squash - last) / tick, -3.f, 3.f); // dampers give way to a sharp blow
            float force = t.grounded ? m.rate * (t.squash + rest) + m.damp * sink / (1 + .6f * fabsf(sink)) : 0;
            if (squash > .11f && t.grounded) force += 160000 * (squash - .11f); // bump stop
            t.load = std::max(0.f, force);
        }
        for (size_t i = 0; i + 1 < n; i += 2) {
            float bar = m.sway * (c.wheels[i].squash - c.wheels[i + 1].squash);
            if (c.wheels[i].grounded) c.wheels[i].load = std::max(0.f, c.wheels[i].load + bar);
            if (c.wheels[i + 1].grounded) c.wheels[i + 1].load = std::max(0.f, c.wheels[i + 1].load - bar);
        }
        float yawRate = simd_dot(c.w, up);
        for (size_t i = 0; i < n; ++i) {
            Wheel &t = c.wheels[i];
            const Hub &h = m.hubs[i];
            float axle = 24.f * h.radius * h.radius * (m.mass > 5000 ? 5 : 1), effort = 0;
            if (h.driven) effort += (thrust + overrun) / count;
            float hold = brake * m.brakes * m.mass / n * h.radius * (h.at.z < 0 ? 1.25f : .75f);
            if (c.handbrake && h.at.z > 0) hold = std::max(hold, m.mass * 4.6f * h.radius / 2);
            if (t.grounded) {
                float a = h.steers ? c.wheelAngle : 0;
                V f = ahead * cosf(a) + right * sinf(a);
                f = simd_normalize(f - normal[i] * simd_dot(f, normal[i]));
                V s = simd_cross(f, normal[i]);
                V u = c.velocity(at[i]);
                float vx = simd_dot(u, f), vy = simd_dot(u, s), roll = fabsf(vx);
                // Slip builds over a relaxation length, which also carries a car that stands on a slope.
                float relax = .18f, sweep = std::max(roll, 1.2f);
                float sx = t.spin * h.radius - vx;
                t.slipX += (sx - sweep * t.slipX) * tick / relax;
                t.slipY += (-vy - sweep * t.slipY) * tick / (relax * 1.6f);
                float ax = t.slipX / m.slipX, ay = t.slipY / m.slipY, total = sqrtf(ax * ax + ay * ay);
                // Grip falls a little with load and past the peak.
                float ideal = due(h), mu = m.grip * (1.06f - .06f * t.load / ideal) * (t.surface ? .74f : 1.f);
                float x = std::min(total, 6.f), shape = sinf(1.55f * atanf(1.45f * x)) * (x > 1 ? 1 - .035f * (x - 1) : 1);
                float force = mu * t.load * shape;
                float fx = total > 1e-4f ? force * ax / total : 0, fy = total > 1e-4f ? force * ay / total : 0;
                // Anti-lock brakes and traction control keep a keyboard driver out of trouble.
                if (hold > 0 && !(c.handbrake && h.at.z > 0) && t.slipX * vx < 0 && fabsf(t.slipX) > m.slipX * 1.15f) hold *= .25f;
                if (h.driven && effort * t.slipX > 0 && fabsf(t.slipX) > m.slipX * 1.3f) effort *= .22f;
                t.slipX = std::clamp(t.slipX, -1.2f, 1.2f);
                t.slipY = std::clamp(t.slipY, -1.4f, 1.4f);
                t.skid = t.load > 200 ? std::max(0.f, total - 1.05f) * std::min(1.f, speed / 3) : 0;
                V push = normal[i] * t.load + f * (fx - (vx > 0 ? 1 : -1) * m.roll * t.load * std::min(1.f, roll * 2)) + s * fy;
                // Side force acts a little above the road, near the roll centre.
                c.v += push * (c.inverse * tick);
                V arm = at[i] + up * .10f - c.p;
                c.w += c.push(simd_cross(arm, push)) * tick;
                effort -= fx * h.radius;
            } else {
                t.skid = 0;
                t.slipX *= .98f; t.slipY *= .98f;
            }
            t.spin += effort / axle * tick;
            float stop = hold / axle * tick;
            t.spin = fabsf(t.spin) <= stop ? 0 : t.spin - copysignf(stop, t.spin);
            t.angle = fmodf(t.angle + t.spin * tick, 2 * pi);
        }
        // Stability control: damp a yaw rate that the front wheels did not ask for.
        if (speed > 6 && !c.handbrake && c.wheels[0].grounded) {
            float ask = std::clamp(-vf * tanf(c.wheelAngle) / (base * (1 + vf * vf / 700)), -8.f / speed, 8.f / speed);
            float excess = yawRate - ask;
            if (fabsf(excess) > .12f) c.w -= up * (std::clamp(excess, -1.2f, 1.2f) * 2.2f * tick);
        }
        c.v -= c.v * (speed * m.drag * c.inverse * tick);
        c.w *= 1 - .12f * tick;
        // A car that has come to rest on its wheels stays exactly there until its driver or a blow moves it.
        const float creep = std::max(fabsf(c.v.x), fabsf(c.v.z)), rock = simd_length(c.w);
        if (creep < .12f && fabsf(drive) < .02f && rock < .1f && up.y > .9f) {
            c.idle = creep < .05f && rock < .03f && c.wheels[0].grounded ? c.idle + tick : 0;
            float left = c.idle > .5f ? 0 : .97f;
            c.v.x *= left; c.v.z *= left; c.w *= left;
        } else c.idle = 0;
    }

    // Contacts ------------------------------------------------------------------------------------
    void add(Vehicle *a, Vehicle *b, V at, V n, float depth, float friction, float bounce, int post = -1, bool soft = false) {
        if (contacts.size() < 400) contacts.push_back({a, b, at, n, depth, bounce, friction});
        contacts.back().post = post;
        contacts.back().soft = soft;
    }
    struct Shape { V c, x[3]; float e[3]; };
    static Shape shape(const Vehicle &v, const Box &b) {
        return {v.world(b.centre), {v.q.turn(V{1, 0, 0}), v.q.turn(V{0, 1, 0}), v.q.turn(V{0, 0, 1})}, {b.half.x, b.half.y, b.half.z}};
    }
    void collide(Vehicle &a, Vehicle &b) {
        for (auto &p : a.machine->boxes)
            for (auto &q : b.machine->boxes) boxes(a, b, shape(a, p), shape(b, q));
    }
    void boxes(Vehicle &va, Vehicle &vb, const Shape &a, const Shape &b) {
        V d = a.c - b.c;
        float best = 1e9f;
        V axis{0, 1, 0};
        int kind = -1;
        auto test = [&](V n, int k, float favour) {
            float l = simd_length(n);
            if (l < 1e-4f) return true;
            n /= l;
            float ra = 0, rb = 0;
            for (int i = 0; i < 3; ++i) { ra += a.e[i] * fabsf(simd_dot(n, a.x[i])); rb += b.e[i] * fabsf(simd_dot(n, b.x[i])); }
            float s = simd_dot(d, n), gap = ra + rb - fabsf(s);
            if (gap < 0) return false;
            if (gap * favour < best) { best = gap * favour; axis = s < 0 ? -n : n; kind = k; }
            return true;
        };
        for (int i = 0; i < 3; ++i) if (!test(a.x[i], i, i == 1 ? 1.6f : 1.f)) return;
        for (int i = 0; i < 3; ++i) if (!test(b.x[i], 3 + i, i == 1 ? 1.6f : 1.f)) return;
        for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) if (!test(simd_cross(a.x[i], b.x[j]), 6 + i * 3 + j, 1.12f)) return;
        if (!va.dynamic) va.wake();
        if (!vb.dynamic) vb.wake();
        // Clip the face of one box against the sides of the other.
        bool onA = kind < 3 || kind >= 6;
        const Shape &r = onA ? a : b, &o = onA ? b : a;
        V n = onA ? -axis : axis; // outward from the reference box
        int f = 0;
        for (int i = 1; i < 3; ++i) if (fabsf(simd_dot(n, r.x[i])) > fabsf(simd_dot(n, r.x[f]))) f = i;
        int g = 0;
        for (int i = 1; i < 3; ++i) if (fabsf(simd_dot(n, o.x[i])) > fabsf(simd_dot(n, o.x[g]))) g = i;
        float side = simd_dot(n, o.x[g]) > 0 ? -1.f : 1.f;
        V centre = o.c + o.x[g] * (side * o.e[g]), u = o.x[(g + 1) % 3] * o.e[(g + 1) % 3], w = o.x[(g + 2) % 3] * o.e[(g + 2) % 3];
        V poly[16] = {centre + u + w, centre - u + w, centre - u - w, centre + u - w};
        int count = 4;
        for (int k = 1; k < 3; ++k) {
            int i = (f + k) % 3;
            for (float s : {-1.f, 1.f}) {
                V out[16];
                int m = 0;
                for (int j = 0; j < count; ++j) {
                    V p = poly[j], q = poly[(j + 1) % count];
                    float dp = s * simd_dot(p - r.c, r.x[i]) - r.e[i], dq = s * simd_dot(q - r.c, r.x[i]) - r.e[i];
                    if (dp <= 0) out[m++] = p;
                    if ((dp < 0) != (dq < 0) && m < 15) out[m++] = p + (q - p) * (dp / (dp - dq));
                }
                count = std::min(m, 15);
                std::copy_n(out, count, poly);
                if (!count) return;
            }
        }
        float face = r.e[f];
        V fn = r.x[f] * (simd_dot(n, r.x[f]) > 0 ? 1.f : -1.f);
        V sum{0, 0, 0};
        float deep = 0;
        int used = 0;
        for (int j = 0; j < count; ++j) {
            float depth = face - simd_dot(poly[j] - r.c, fn);
            if (depth <= 0) continue;
            if (count > 5 && j % 2) { sum += poly[j]; ++used; deep = std::max(deep, depth); continue; }
            add(&va, &vb, poly[j], axis, std::min(depth, best), .45f, .12f);
        }
        if (used) add(&va, &vb, sum / float(used), axis, std::min(deep, best), .45f, .12f);
    }
    void world(Vehicle &c) {
        const Machine &m = *c.machine;
        for (auto &b : m.boxes) {
            Shape s = shape(c, b);
            // The ground, under each corner of the shell. What stands higher than its sill is not underneath.
            for (int k = 0; k < 8; ++k) {
                V p = s.c;
                for (int i = 0; i < 3; ++i) p += s.x[i] * (((k >> i) & 1) ? s.e[i] : -s.e[i]);
                if (!(k & 2) && s.x[1].y > .5f) p += s.x[1] * .12f; // bumpers curve up in front and behind
                auto h = floor->under(p.x, p.z, p.y + .28f, 0);
                if (h.found && p.y < h.y) { add(&c, nullptr, p, h.normal, h.y - p.y, .45f, .02f); contacts.back().ease = .6f; }
            }
        }
        if (!things) return;
        // Walls and posts, in plan, against the footprint of the lower shell.
        const Box &b = m.boxes[0];
        Shape s = shape(c, b);
        P centre{s.c.x, s.c.z}, ax = simd_normalize(P{s.x[0].x, s.x[0].z} + P{1e-6f, 0}), az = simd_normalize(P{s.x[2].x, s.x[2].z} + P{0, 1e-6f});
        float hx = b.half.x, hz = b.half.z, low = c.p.y - m.cg + .15f, high = low + m.height;
        things->near(centre, hypotf(hx, hz) + .3f,
            [&](const Obstacles::Wall &w, int) {
                if (high < w.low || low > w.high) return;
                P e = w.b - w.a;
                float len = simd_length(e);
                if (len < .02f) return;
                P t = e / len, n = P{t.y, -t.x}; // towards the street
                float d = simd_dot(centre - w.a, n);
                if (d < 0) n = -n, d = -d;
                float reach = hx * fabsf(simd_dot(ax, n)) + hz * fabsf(simd_dot(az, n));
                if (d > reach) return;
                // Corners behind the wall, or the wall's end inside the car.
                bool any = false;
                for (float i : {-1.f, 1.f})
                    for (float j : {-1.f, 1.f}) {
                        P p = centre + ax * (hx * i) + az * (hz * j);
                        float gap = simd_dot(p - w.a, n), along = simd_dot(p - w.a, t);
                        if (gap < 0 && gap > -1.6f && along > -.05f && along < len + .05f) {
                            any = true;
                            add(&c, nullptr, V{p.x, c.p.y, p.y}, V{n.x, 0, n.y}, -gap, .42f, .12f);
                        }
                    }
                if (any) return;
                for (P q : {w.a, w.b}) {
                    P r = q - centre;
                    float u = simd_dot(r, ax), v = simd_dot(r, az);
                    if (fabsf(u) < hx && fabsf(v) < hz) {
                        float px = hx - fabsf(u), pz = hz - fabsf(v);
                        P k = px < pz ? ax * (u > 0 ? -1.f : 1.f) : az * (v > 0 ? -1.f : 1.f);
                        add(&c, nullptr, V{q.x, c.p.y, q.y}, V{k.x, 0, k.y}, std::min(px, pz), .42f, .12f);
                    }
                }
            },
            [&](const Obstacles::Post &q, int id) {
                if (high < q.low || low > q.high || q.kind < 0) return;
                P r = q.at - centre;
                float u = simd_dot(r, ax), v = simd_dot(r, az), cu = std::clamp(u, -hx, hx), cv = std::clamp(v, -hz, hz);
                P k{u - cu, v - cv};
                float d = simd_length(k);
                if (d > q.radius) return;
                P n;
                float depth;
                if (d > 1e-4f) { n = (ax * k.x + az * k.y) / -d; depth = q.radius - d; }
                else { float px = hx - fabsf(u), pz = hz - fabsf(v); n = px < pz ? ax * (u > 0 ? -1.f : 1.f) : az * (v > 0 ? -1.f : 1.f); depth = std::min(px, pz) + q.radius; }
                P at = centre + ax * cu + az * cv;
                add(&c, nullptr, V{at.x, c.p.y, at.y}, V{n.x, 0, n.y}, depth, .35f, .08f, id);
            });
    }
    void solve() {
        for (auto &c : contacts) {
            V u = c.a->velocity(c.at) - (c.b ? c.b->velocity(c.at) : V{0, 0, 0});
            c.approach = simd_dot(u, c.n);
            float r = c.a->resistance(c.at, c.n) + (c.b ? c.b->resistance(c.at, c.n) : 0);
            c.mass = r > 0 ? 1 / r : 0;
            c.target = std::max(0.f, -c.approach - 1.f) * c.bounce + std::min(c.ease, std::max(0.f, c.depth - .008f) * .16f / tick * .25f);
        }
        for (int k = 0; k < 10; ++k) {
            for (auto &j : joints) {
                if (!j.a->dynamic) continue;
                V a = j.a->world(j.la), b = j.b->world(j.lb), gap = b - a;
                for (int i = 0; i < 3; ++i) {
                    V n{0, 0, 0};
                    n[i] = 1;
                    float u = simd_dot(j.a->velocity(a) - j.b->velocity(b), n);
                    float push = (std::clamp(gap[i] * .15f / tick, -3.f, 3.f) - u) / (j.a->resistance(a, n) + j.b->resistance(b, n));
                    j.a->hit(n * push, a);
                    j.b->hit(-n * push, b);
                }
            }
            for (auto &c : contacts) {
                V u = c.a->velocity(c.at) - (c.b ? c.b->velocity(c.at) : V{0, 0, 0});
                float j = (c.target - simd_dot(u, c.n)) * c.mass, before = c.jn;
                // A thin post gives way before it can stop a car dead.
                float most = c.post >= 0 && things->posts[size_t(c.post)].kind == 1 ? 5200.f : 1e9f;
                c.jn = std::clamp(before + j, 0.f, most);
                apply(c, c.n * (c.jn - before));
                u = c.a->velocity(c.at) - (c.b ? c.b->velocity(c.at) : V{0, 0, 0});
                V slide = u - c.n * simd_dot(u, c.n);
                float l = simd_length(slide);
                if (l > 1e-4f) {
                    V t = slide / l;
                    float r = c.a->resistance(c.at, t) + (c.b ? c.b->resistance(c.at, t) : 0);
                    float q = std::min(l / std::max(r, 1e-9f), std::max(0.f, c.friction * c.jn - c.jt));
                    c.jt += q;
                    apply(c, -t * q);
                }
            }
        }
        for (auto &c : contacts) {
            if (c.post >= 0 && things->posts[size_t(c.post)].kind == 1 && c.jn > 4200) {
                broken.push_back({c.post, c.a->v, c.jn});
                things->posts[size_t(c.post)].kind = -1;
            }
            float blow = c.jn * c.a->inverse;
            if (-c.approach > 1.8f && fabsf(c.n.y) < .8f) {
                damage(*c.a, c.at, c.n, blow);
                if (c.b) damage(*c.b, c.at, -c.n, c.jn * c.b->inverse);
                crashes.push_back({c.at, -c.approach, c.a->id, c.b ? c.b->id : -1});
            } else if (-c.approach > 3 && fabsf(c.n.y) >= .8f) crashes.push_back({c.at, -c.approach * .5f, c.a->id, -1});
        }
    }
    static void apply(Contact &c, V j) {
        c.a->hit(j, c.at);
        if (c.b) c.b->hit(-j, c.at);
    }
    // Crush: the change of speed at the contact sets how far the panel moves.
    static void damage(Vehicle &c, V at, V n, float blow) {
        if (blow < .5f) return;
        const Machine &m = *c.machine;
        V l = c.local(at), k = c.q.back(n);
        const Box &b = m.boxes[0];
        l = simd_min(simd_max(l, b.centre - b.half), b.centre + b.half);
        float depth = std::min(.42f, .020f * powf(blow, 1.15f));
        c.lastHit = c.hitClock < .3f ? std::max(c.lastHit, blow) : blow;
        c.hitClock = 0;
        c.health = std::max(l.z < 0 ? .25f : .6f, c.health - (l.z < -b.half.z * .6f ? .035f : .012f) * blow);
        if (fabsf(l.x) > b.half.x * .6f && blow > 4) c.pull = std::clamp(c.pull + (l.x > 0 ? .0025f : -.0025f) * blow, -.05f, .05f);
        for (auto &d : c.dents)
            if (simd_distance(d.at, l) < .55f) {
                float now = simd_length(d.push), more = std::min(.46f, sqrtf(now * now + depth * depth));
                d.push = simd_normalize(d.push + k * depth) * more;
                d.radius = std::min(1.05f, d.radius + depth * .5f);
                return;
            }
        if (c.dents.size() < 4) c.dents.push_back({l, k * depth, .42f + depth * 1.3f});
        else {
            auto weakest = std::min_element(c.dents.begin(), c.dents.end(), [](const Dent &a, const Dent &b) { return simd_length(a.push) < simd_length(b.push); });
            if (simd_length(weakest->push) < depth) *weakest = {l, k * depth, .42f + depth * 1.3f};
        }
    }
};

// Typical machines on Perth roads. Lengths and weights are for the class, not a particular make.
inline Machine car(float length, float width, float height, float mass, float power, float torque, float base, float radius, float track) {
    Machine m;
    m.length = length; m.width = width; m.height = height; m.mass = mass; m.power = power; m.torque = torque;
    m.cg = height * .37f;
    m.inertia = V{mass * (length * length + height * height) / 12.5f, mass * (length * length + width * width) / 12.2f, mass * (width * width + height * height) / 11.f};
    float z = base / 2, x = track / 2;
    m.hubs = {{{-x, radius, -z}, radius, true, true}, {{x, radius, -z}, radius, true, true}, {{-x, radius, z}, radius, false, false}, {{x, radius, z}, radius, false, false}};
    m.boxes = {{{0, height * .36f, 0}, {width / 2, height * .24f, length / 2}}, {{0, height * .78f, length * .06f}, {width * .40f, height * .20f, length * .24f}}};
    m.rate = mass * 22; m.damp = mass * 2.2f; m.sway = mass * 9;
    return m;
}
inline Machine coach(float length, float mass, float front, float rear) {
    Machine m = car(length, 2.5f, 3.1f, mass, 235000, 1200, front + rear, .48f, 2.1f);
    m.cg = 1.05f;
    m.hubs = {{{-1.05f, .48f, -front}, .48f, true, false}, {{1.05f, .48f, -front}, .48f, true, false}, {{-1.0f, .48f, rear}, .48f, false, true}, {{1.0f, .48f, rear}, .48f, false, true}};
    m.boxes = {{{0, 1.1f, 0}, {1.25f, .82f, length / 2}}, {{0, 2.4f, 0}, {1.2f, .62f, length / 2 - .15f}}};
    m.rate = mass * 17; m.damp = mass * 2.6f; m.sway = mass * 10;
    m.lock = .78f; m.steering = 19; m.brakes = 7; m.drag = 2.9f; m.grip = .86f; m.final = 5.6f; m.power = 235000; m.torque = 1200;
    return m;
}
} // namespace street
