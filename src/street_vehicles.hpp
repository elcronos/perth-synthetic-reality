#pragma once
#include "drive_cars.hpp"
#include "street_font.hpp"
#include "street_traffic.hpp"
#include <unordered_map>
#include <array>

// Meshes for every class in the fleet. Each vertex names the part it belongs to, and actorVertex in
// street.metal moves the parts: wheels, doors, bus door leaves, dents.
namespace street {
// One drawn vehicle. street.metal declares the same struct.
struct Actor {
    simd_float4 place;  // the ground under its middle, road-wheel angle
    simd_float4 turn;   // orientation
    simd_float4 paint;  // body colour, ActorFlag bits
    simd_float4 accent; // second colour, a random number for its occupants
    simd_float4 spin, drop; // roll and suspension of each wheel
    simd_float4 open;   // right door, left door, front and centre bus doors, each 0 to 1
    simd_float4 was, wasTurn; // place and orientation one frame ago
    simd_float4 rate;   // how fast each wheel turns, radians a second
    simd_float4 dentAt[4], dentBy[4];
};
static_assert(sizeof(Actor) == 288);
enum ActorFlag { HeadOn = 1, BrakeOn = 2, LeftOn = 4, RightOn = 8, ReverseOn = 16, Occupied = 32, CabinOn = 64, Boarded = 128, Mine = 256 };
enum Part { Shell = 0, WheelPart = 1, UprightPart = 5, DoorPart = 7, LeafPart = 9, RigidPart = 13, BlockPart = 14, PlatePart = 20 };
enum LampCode { HeadLamp = 1, TailLamp, LeftFront, RightFront, LeftRear, RightRear, BackLamp, StopLamp, CabinLamp };
constexpr int Coat = 9;       // clear-coated paint, see solid() in street.metal
constexpr float Bulb = 59;    // vehicle lamps

struct Model {
    Mesh mesh[3];             // close, middle distance, far
    simd_float4 hub[4], hinge[2];
    Mesh cabin;               // shown when a door is open
};

namespace build {
// Keep the first vertex of each small cell. Parts and materials never merge with each other.
inline Mesh coarse(const Mesh &in, float cell) {
    std::unordered_map<uint64_t, simd_float4> bins;
    auto key = [&](const Vert &v) {
        auto q = [&](float a, int bias) { return uint64_t(int(lroundf(a / cell)) + bias); };
        return q(v.x, 512) | q(v.y, 512) << 11 | q(v.z, 1024) << 22 | uint64_t(int(v.vx)) << 34 | uint64_t(int(v.kind)) << 40;
    };
    for (auto &v : in) { auto &b = bins[key(v)]; b += simd_float4{v.x, v.y, v.z, 1}; }
    Mesh out;
    for (size_t i = 0; i + 2 < in.size(); i += 3) {
        Vert t[3];
        V p[3];
        for (int k = 0; k < 3; ++k) {
            t[k] = in[i + size_t(k)];
            simd_float4 b = bins[key(t[k])];
            p[k] = V{b.x / b.w, b.y / b.w, b.z / b.w};
            t[k].x = p[k].x; t[k].y = p[k].y; t[k].z = p[k].z;
        }
        if (simd_length_squared(simd_cross(p[1] - p[0], p[2] - p[0])) < 1e-9f) continue;
        out.insert(out.end(), t, t + 3);
    }
    return out;
}

// A body made by carrying a rounded plan up through several levels. Every cell of the grid is painted
// by asking what is there: glass, trim, a coloured band, a hole for a door.
struct Look { V colour{1, 1, 1}; float aux = 0, param = code(Bare, Coat), kind = Solid; int part = Shell; bool skip = false; };
struct ShellPoint { P at, n; };
struct Body {
    Mesh &out;
    std::vector<ShellPoint> plan;
    std::vector<float> levels;

    // Half of a rounded rectangle from the nose round the right side to the tail. cuts: extra stations.
    void outline(float half, float nose, float tail, float rf, float rt, std::vector<float> cuts) {
        std::vector<ShellPoint> r;
        for (float u : {0.f, .25f, .5f, .72f, .88f}) r.push_back({{u * (half - rf), nose}, {0, -1}});
        int arc = 9;
        for (int i = 0; i <= arc; ++i) { float a = i * pi / 2 / arc; r.push_back({{half - rf + rf * sinf(a), nose + rf - rf * cosf(a)}, {sinf(a), -cosf(a)}}); }
        std::sort(cuts.begin(), cuts.end());
        for (float z : cuts) if (z > nose + rf + .01f && z < tail - rt - .01f) r.push_back({{half, z}, {1, 0}});
        arc = 5;
        for (int i = 0; i <= arc; ++i) { float a = i * pi / 2 / arc; r.push_back({{half - rt + rt * cosf(a), tail - rt + rt * sinf(a)}, {cosf(a), sinf(a)}}); }
        for (float u : {.8f, .5f, .25f, 0.f}) r.push_back({{u * (half - rt), tail}, {0, 1}});
        plan = r;
        for (size_t i = r.size() - 1; i-- > 1;) plan.push_back({{-r[i].at.x, r[i].at.y}, {-r[i].n.x, r[i].n.y}});
    }
    // bend(point, y) gives the surface; look(middle, normal) the material.
    template <class Bend, class Paint> void build(Bend bend, Paint look, bool roof = true) {
        size_t n = plan.size();
        auto normal = [&](size_t i, float y) {
            const auto &a = plan[(i + n - 1) % n], &b = plan[(i + 1) % n];
            V along = bend(b, y) - bend(a, y), up = bend(plan[i], y + .02f) - bend(plan[i], y - .02f);
            V m = simd_cross(up, along);
            if (simd_length_squared(m) < 1e-12f) return V{plan[i].n.x, 0, plan[i].n.y};
            m = simd_normalize(m);
            return m.x * plan[i].n.x + m.z * plan[i].n.y < 0 ? -m : m;
        };
        for (size_t j = 0; j + 1 < levels.size(); ++j)
            for (size_t i = 0; i < n; ++i) {
                size_t k = (i + 1) % n;
                float y0 = levels[j], y1 = levels[j + 1];
                V q[4] = {bend(plan[i], y0), bend(plan[k], y0), bend(plan[k], y1), bend(plan[i], y1)};
                V m[4] = {normal(i, y0), normal(k, y0), normal(k, y1), normal(i, y1)};
                V mid = (q[0] + q[1] + q[2] + q[3]) / 4;
                Look l = look(mid, simd_normalize(m[0] + m[1] + m[2] + m[3]), (y0 + y1) / 2);
                if (l.skip) continue;
                for (int c : {0, 1, 2, 2, 3, 0}) put(q[c], m[c], l);
            }
        if (!roof) return;
        float y = levels.back();
        V centre{0, bend(plan[0], y).y + .03f, 0};
        for (auto &p : plan) centre.z += bend(p, y).z / float(n);
        Look l = look(V{0, y + .1f, centre.z}, V{0, 1, 0}, y + .1f);
        for (size_t i = 0; i < n; ++i) {
            put(bend(plan[i], y), V{0, 1, 0}, l);
            put(bend(plan[(i + 1) % n], y), V{0, 1, 0}, l);
            put(centre, V{0, 1, 0}, l);
        }
    }
    void put(V p, V n, const Look &l) {
        bool glass = l.kind == float(Glazed);
        out.push_back({p.x, p.y, p.z, l.kind, n.x, n.y, n.z, l.param, glass ? p.x : p.z, p.y, float(l.part), 0, l.colour.x, l.colour.y, l.colour.z, glass ? p.z : l.aux});
    }
    // Fill the square left for a wheel with a round arch, a lip and a dark well.
    void arch(float x, float axle, float hub, float R, float z0, float z1, float y0, float top, const Look &paint) {
        float s = x > 0 ? 1.f : -1.f;
        auto rim = [&](int i) { float a = i * pi / 16; float y = std::max(y0, hub + R * sinf(a)); return V{x, y, axle + R * cosf(a)}; };
        auto edge = [&](int i) {
            float a = i * pi / 16, c = cosf(a), t = sinf(a), k = 1e9f;
            if (c > 1e-4f) k = std::min(k, (z1 - axle) / c);
            if (c < -1e-4f) k = std::min(k, (z0 - axle) / c);
            if (t > 1e-4f) k = std::min(k, (top - hub) / t);
            return V{x, std::max(y0, hub + k * t), axle + k * c};
        };
        Look dark{V{.10f, .10f, .103f}, 0, code(Bare, Rubber), Solid, RigidPart, false}, lip{V{.13f, .135f, .14f}, 0, code(Bare, Satin), Solid, Shell, false};
        V side{s, 0, 0};
        auto quad = [&](V a, V b, V c, V d, V n, const Look &l) { for (V p : {a, b, c, c, d, a}) put(p, n, l); };
        for (int i = 0; i < 16; ++i) {
            quad(rim(i), rim(i + 1), edge(i + 1), edge(i), side, paint);
            // Corners of the square between two spokes.
            V a = edge(i), b = edge(i + 1);
            if (fabsf(a.y - b.y) > 1e-3f && fabsf(a.z - b.z) > 1e-3f) { V c{x, top, a.y < b.y ? a.z : b.z}; for (V p : {a, b, c}) put(p, side, paint); }
            V in{-s * .42f, 0, 0}, out_{s * .012f, 0, 0};
            V m = simd_normalize(V{0, hub, axle} - V{0, (rim(i).y + rim(i + 1).y) / 2, (rim(i).z + rim(i + 1).z) / 2} + V{0, 1e-4f, 0});
            quad(rim(i) + out_, rim(i + 1) + out_, rim(i + 1) + in, rim(i) + in, m, dark);
            auto wide = [&](int k) { V r = rim(k); V d = r - V{x, hub, axle}; float l = std::max(.01f, simd_length(d)); return r + d / l * .035f + out_; };
            quad(rim(i) + out_, rim(i + 1) + out_, wide(i + 1), wide(i), side, lip);
        }
        // Back wall of the well.
        V a{x - s * .42f, y0, z0}, b{x - s * .42f, y0, z1}, c{x - s * .42f, top, z1}, d{x - s * .42f, top, z0};
        quad(a, b, c, d, side, dark);
    }
};

// A heavy wheel: tread, wall, dished steel rim with hand holes and nuts. Outboard is along s.
inline void truckWheel(Mesh &out, V hub, float R, float width, float s, int part, bool dished) {
    auto put = [&](V p, V n, V colour, int finish) {
        out.push_back({p.x, p.y, p.z, Solid, n.x, n.y, n.z, code(Bare, finish), 0, 0, float(part), 0, colour.x, colour.y, colour.z, 0});
    };
    V rubber{.12f, .12f, .123f}, tread{.15f, .15f, .15f}, steel = dished ? V{.70f, .71f, .72f} : V{.46f, .47f, .48f}, dark{.12f, .12f, .125f};
    float dish = dished ? .16f : .03f;
    struct Row { float x, r; V colour; int finish; };
    const Row rows[] = {{-width, .55f, rubber, Rubber}, {-width + .02f, .97f, tread, Rubber}, {-width + .04f, 1, tread, Rubber}, {-.04f, 1, tread, Rubber}, {-.015f, .97f, rubber, Rubber},
                        {0, .82f, rubber, Rubber}, {-.012f, .62f, steel, Satin}, {-.03f, .59f, steel, Satin}, {-dish, .55f, steel, Satin}, {-dish - .01f, .40f, steel, Satin}, {-dish + .03f, .30f, steel, Satin},
                        {-dish + .05f, .20f, steel, Satin}, {-dish + .10f, .16f, dark, Satin}, {-dish + .11f, 0, dark, Satin}};
    constexpr int sides = 28;
    auto at = [&](int k, int i) { float a = i * 2 * pi / sides; return V{hub.x + s * rows[k].x, hub.y + R * rows[k].r * cosf(a), hub.z + R * rows[k].r * sinf(a)}; };
    for (int k = 0; k + 1 < int(std::size(rows)); ++k)
        for (int i = 0; i < sides; ++i) {
            V a = at(k, i), b = at(k, i + 1), c = at(k + 1, i + 1), d = at(k + 1, i);
            float dx = s * (rows[k + 1].x - rows[k].x), dr = R * (rows[k + 1].r - rows[k].r), l = std::max(1e-4f, hypotf(dx, dr));
            auto nor = [&](int j) { float t = j * 2 * pi / sides; return V{-s * dr / l * s * s, cosf(t) * fabsf(dx) / l, sinf(t) * fabsf(dx) / l}; };
            V n = nor(i), m = nor(i + 1);
            const Row &r = rows[k + 1];
            put(a, n, r.colour, r.finish); put(b, m, r.colour, r.finish); put(c, m, r.colour, r.finish);
            put(c, m, r.colour, r.finish); put(d, n, r.colour, r.finish); put(a, n, r.colour, r.finish);
        }
    auto disc = [&](float r, float angle, float size, float x, V colour, int finish) {
        V c{hub.x + s * x, hub.y + R * r * cosf(angle), hub.z + R * r * sinf(angle)};
        for (int i = 0; i < 8; ++i) {
            auto e = [&](int j) { float t = j * pi / 4; return c + V{0, cosf(t) * size, sinf(t) * size}; };
            put(c, V{s, 0, 0}, colour, finish); put(e(i), V{s, 0, 0}, colour, finish); put(e(i + 1), V{s, 0, 0}, colour, finish);
        }
    };
    for (int i = 0; i < 10; ++i) {
        disc(.475f, i * pi / 5, R * .055f, -dish + .004f, dark * .5f, Matte);
        disc(.25f, i * pi / 5 + .3f, R * .028f, -dish + .055f, steel * .7f, Metal);
    }
}

inline void bulbs(Mesh &out, V a, V b, V c, V d, int lamp, float bright, int part = Shell) {
    V n = simd_normalize(simd_cross(b - a, d - a));
    V colour = lamp == TailLamp || lamp == StopLamp || lamp == LeftRear || lamp == RightRear ? V{1, .10f, .05f} : V{1, 1, 1};
    for (V p : {a, b, c, c, d, a}) out.push_back({p.x, p.y, p.z, Bulb, n.x, n.y, n.z, float(lamp), 0, bright, float(part), 0, colour.x, colour.y, colour.z, 0});
}
// Characters of the number plate. The shader picks each one from the car's own random number.
inline void plate(Mesh &out, V centre, float facing, float width, float height) {
    // facing: -1 for the nose, 1 for the tail.
    V right{-facing, 0, 0}; // seen from outside, left to right
    if (facing > 0) right = V{1, 0, 0};
    else right = V{-1, 0, 0};
    V n{0, 0, facing}, up{0, 1, 0}, c = centre + n * .004f;
    auto quad = [&](V a, V b, V d, V e, float kind, float param, V colour, float part, bool letters) {
        P t[] = {{0, 1}, {1, 1}, {1, 0}, {0, 0}};
        V q[] = {a, b, d, e};
        for (int k : {0, 1, 2, 2, 3, 0}) out.push_back({q[k].x, q[k].y, q[k].z, kind, n.x, n.y, n.z, param, letters ? t[k].x : 0, letters ? t[k].y : 0, part, 0, colour.x, colour.y, colour.z, 0});
    };
    V r = right * (width / 2), u = up * (height / 2);
    quad(c - r - u, c + r - u, c + r + u, c - r + u, Solid, code(Bare, Satin), V{.93f, .94f, .95f}, Shell, false);
    c += n * .003f;
    float pitch = width / 8.2f, cell = pitch * 1.30f;
    for (int k = 0; k < 7; ++k) {
        V o = c + right * ((k - 3 + (k > 3 ? .32f : -.32f)) * pitch + pitch * .02f) - up * (height * .02f);
        V a = o - right * (cell / 2) - up * (cell / 2), b = a + right * cell;
        quad(a, b, b + up * cell, a + up * cell, Text, 0, V{.10f, .16f, .42f}, float(PlatePart + k), true);
    }
}

// Turn the drive-mode car shells into actor meshes at road level.
inline Mesh shell(int model) {
    std::vector<float> f;
    // Magenta marks painted panels: no other trim has zero green.
    driveCar(f, 0, 0, 0, 0, V{1, 0, 1}, model, true);
    Mesh out;
    out.reserve(f.size() / 16);
    for (size_t i = 0; i < f.size(); i += 16) {
        const float *p = &f[i];
        V c{p[12], p[13], p[14]}, n = simd_normalize(V{p[4], p[5], p[6]} + V{0, 1e-6f, 0});
        int m = int(p[3] + .5f);
        if (m == 0 && fabsf(c.x - .072f) < .001f && fabsf(c.z - .15f) < .001f) continue; // moulded characters
        Vert v{p[0], p[1], p[2], Solid, n.x, n.y, n.z, code(Bare, Matte), p[2], p[1], 0, 0, c.x, c.y, c.z, 0};
        bool painted = c.y == 0 && c.x > .1f && fabsf(c.x - c.z) < .01f, wheel = m != 3 && p[8] > 0;
        if (wheel) v.vx = float(WheelPart + (p[9] > 0) * 2 + (p[0] > 0));
        else if (p[11] != 0) v.vx = float(p[11] == 2 ? BlockPart : p[11] > 0 ? DoorPart : DoorPart + 1);
        if (painted) { v.r = v.g = v.b = c.x; v.aux = 1; v.param = code(Bare, Coat); }
        else if (m == 13) v.param = code(Bare, Satin);
        else if (m == 9) v.param = code(Bare, simd_dot(c, V{.333f, .333f, .333f}) > .5f ? Chrome : Metal);
        else if (m == 3 && p[7] >= 40) { v.kind = Glazed; v.param = float(model); v.u = p[0]; v.v = p[1]; v.aux = p[2]; v.r = v.g = v.b = 1; }
        else if (m == 3) { v.param = code(Bare, GlassFinish); }
        else if (m == 14) {
            bool red = c.x > c.y * 2, strip = fabsf(p[7] - (red ? .85f : 1.f)) < .01f, right = p[0] > 0;
            v.kind = Bulb;
            v.param = float(strip ? (red ? LeftRear : LeftFront) + int(right) : red ? (fabsf(p[7] - .48f) < .01f ? BackLamp : fabsf(p[0]) < .43f ? StopLamp : TailLamp) : HeadLamp);
            v.v = p[7];
        } else if (m == 0 && c.x > .4f && c.y < .1f) v.vx = float(UprightPart + (p[0] > 0)), v.param = code(Bare, Satin);
        else if (m == 0) v.r = std::max(.06f, sqrtf(c.x) * .37f), v.g = std::max(.06f, sqrtf(c.y) * .37f), v.b = std::max(.06f, sqrtf(c.z) * .37f), v.param = code(Bare, Rubber);
        out.push_back(v);
    }
    // Triangles that straddle a tag keep the tag of the majority, so nothing stretches when a door opens.
    for (size_t i = 0; i + 2 < out.size(); i += 3) {
        float a = out[i].vx, b = out[i + 1].vx, c = out[i + 2].vx, m = a == b || a == c ? a : b;
        out[i].vx = out[i + 1].vx = out[i + 2].vx = m;
    }
    float lift = model == 1 ? .098f : 0;
    // The skirt behind the diffuser is black plastic.
    for (size_t i = 0; i + 2 < out.size(); i += 3) {
        const float low = std::min({out[i].z, out[i + 1].z, out[i + 2].z}), high = std::max({out[i].y, out[i + 1].y, out[i + 2].y});
        if (out[i].aux != 1 || low < 2.03f || high > .325f + lift) continue;
        for (size_t k = i; k < i + 3; ++k) { out[k].aux = 0; out[k].r = out[k].g = out[k].b = .045f; out[k].param = code(Bare, Satin); }
    }
    // The painted arches end behind the black sill, not below it.
    for (Vert &v : out) if (v.aux == 1 && fabsf(v.z) > .96f && fabsf(v.z) < 1.10f) v.y = std::max(v.y, model == 1 ? .258f : .203f);
    plate(out, V{0, .449f + lift, -2.428f}, -1, .372f, .105f);
    plate(out, V{0, .629f + lift, 2.428f}, 1, .372f, .105f);
    return out;
}
// A dual-cab ute: the crossover's cab, cut behind the back doors, with a tray and a soft cover.
inline Mesh ute() {
    Mesh cab = shell(1), out;
    const float sy = 1.075f, sz = 1.05f, end = 1.02f, up = .06f, R = .39f;
    for (size_t i = 0; i + 2 < cab.size(); i += 3) {
        Vert t[3] = {cab[i], cab[i + 1], cab[i + 2]};
        int part = int(t[0].vx);
        bool wheel = part >= WheelPart && part < UprightPart + 2;
        if (wheel && part >= WheelPart + 2 && part < UprightPart) continue; // back wheels are placed below
        if (!wheel && t[0].z > end && t[1].z > end && t[2].z > end) continue;
        for (auto &v : t) {
            if (wheel) {
                float hub = .372f, k = R / hub;
                v.y = R + (v.y - hub) * k;
                v.z = -1.51f + (v.z + 1.44f) * k;
            } else {
                float z = std::min(v.z, end);
                v.y = v.y * sy + up;
                v.z = z * sz;
                if (v.kind == float(Glazed)) { v.param = 3; }
            }
            out.push_back(v);
        }
        if (wheel && part >= WheelPart && part < WheelPart + 2) // copy each front wheel to the back axle
            for (auto v : t) { v.vx += 2; v.z += 1.51f + 1.71f; out.insert(out.end() - 0, v); }
    }
    float w = .955f, z0 = end * sz, z1 = 2.66f, y0 = .60f, y1 = 1.19f, axle = 1.71f;
    Builder b(out);
    V black{.12f, .125f, .13f};
    // Close the cab with a bulkhead and its window.
    b.paint(V{.9f, .9f, .9f}, Coat); b.aux = 1;
    b.quad({-.80f, y0, z0}, {.80f, y0, z0}, {.80f, 1.30f, z0}, {-.80f, 1.30f, z0});
    b.quad({-.80f, 1.30f, z0}, {.80f, 1.30f, z0}, {.70f, 1.775f, z0 - .05f}, {-.70f, 1.775f, z0 - .05f});
    size_t glass = out.size();
    b.quad({-.62f, 1.36f, z0 + .008f}, {.62f, 1.36f, z0 + .008f}, {.58f, 1.68f, z0 - .025f}, {-.58f, 1.68f, z0 - .025f});
    for (size_t i = glass; i < out.size(); ++i) { auto &v = out[i]; v.kind = Glazed; v.param = 3; v.u = v.x; v.v = v.y; v.aux = v.z; v.r = v.g = v.b = 1; }
    Body body{out, {}, {}};
    for (float s : {-1.f, 1.f}) {
        Look coat{V{1, 1, 1}, 1, code(Bare, Coat), Solid, Shell, false};
        float a0 = axle - .56f, a1 = axle + .56f, top = .98f;
        auto wall = [&](float za, float zb, float ya, float yb) {
            V p[] = {{s * w, ya, za}, {s * w, ya, zb}, {s * w, yb, zb}, {s * w, yb, za}};
            for (int k : {0, 1, 2, 2, 3, 0}) body.put(p[k], V{s, 0, 0}, coat);
        };
        wall(z0 + .02f, a0, y0, y1); wall(a1, z1, y0, y1); wall(a0, a1, top, y1);
        body.arch(s * w, axle, R, R + .085f, a0, a1, y0, top, coat);
        b.paint(black, Satin);
        b.box(s * (w - .03f), y1, (z0 + z1) / 2, .07f, .035f, z1 - z0 - .02f);            // rail
        b.box(s * .84f, .43f, -.05f, .13f, .05f, 1.75f);                                    // side step
        // Upright tail lamps.
        float x = s * (w - .07f);
        bulbs(out, V{x - .07f, .84f, z1 + .012f}, V{x + .07f, .84f, z1 + .012f}, V{x + .07f, 1.13f, z1 + .012f}, V{x - .07f, 1.13f, z1 + .012f}, TailLamp, 1.6f);
        bulbs(out, V{x - .07f, .74f, z1 + .012f}, V{x + .07f, .74f, z1 + .012f}, V{x + .07f, .84f, z1 + .012f}, V{x - .07f, .84f, z1 + .012f}, s > 0 ? RightRear : LeftRear, .85f);
        bulbs(out, V{x - .07f, .66f, z1 + .012f}, V{x + .07f, .66f, z1 + .012f}, V{x + .07f, .74f, z1 + .012f}, V{x - .07f, .74f, z1 + .012f}, BackLamp, .48f);
    }
    b.paint(V{1, 1, 1}, Coat); b.aux = 1;
    b.box(0, .64f, z1 - .025f, 1.62f, y1 - .64f, .05f);     // tailgate
    b.box(0, y0, z1 - .02f, 2 * w, .05f, .035f);
    b.paint(black, Satin);
    b.box(0, y1 - .02f, (z0 + z1) / 2, 2 * w - .10f, .05f, z1 - z0 - .06f);               // cover
    b.box(0, .42f, z1 + .05f, 1.78f, .16f, .18f);                                             // step bumper
    b.box(0, .98f, z1 + .008f, .24f, .07f, .03f);                                             // handle
    b.paint(V{.2f, .2f, .21f}, Matte);
    b.box(0, .34f, .55f, .9f, .26f, 4.1f);                                                    // chassis
    plate(out, V{0, .50f, z1 + .142f}, 1, .37f, .13f);
    return out;
}

// A delivery van with a short bonnet and sliding side doors.
inline Mesh van() {
    Mesh out;
    Body b{out, {}, {.24f, .34f, .46f, .60f, .86f, .96f, 1.04f, 1.12f, 1.20f, 1.30f, 1.60f, 1.72f, 1.80f, 1.86f, 1.92f, 1.97f, 2.0f}};
    const float half = .975f, nose = -2.625f, tail = 2.625f, hub = .35f, front = -1.68f, rear = 1.52f;
    std::vector<float> cuts{-2.10f, -1.98f, -1.35f, -1.28f, -1.0f, -.42f, -.36f, -.34f, .2f, .66f, .70f, 1.98f, 2.2f};
    for (float a : {front, rear}) for (float d : {-.44f, .44f}) cuts.push_back(a + d);
    b.outline(half, nose, tail, .30f, .12f, cuts);
    auto lead = [](float y) { // how far the front face leans back at a height
        return y < .62f ? .02f : y < .96f ? .02f + (y - .62f) * .22f : y < 1.12f ? .095f + (y - .96f) * 2.9f : .56f + (y - 1.12f) * 1.02f;
    };
    auto bend = [&](const ShellPoint &q, float y) {
        float lean = y < .5f ? .045f * (.5f - y) / .26f : y > 1.1f ? .10f * powf((y - 1.1f) / .9f, 1.4f) : 0;
        float r = y > 1.72f ? .24f - sqrtf(std::max(0.f, .24f * .24f - (y - 1.72f) * (y - 1.72f))) : 0;
        if (y > 1.95f) r = std::max(r, .20f);
        float inset = lean + r * .8f;
        P p = q.at;
        p.x -= q.n.x > 0 ? inset * fabsf(q.n.x) : -inset * fabsf(q.n.x);
        float z0 = nose + lead(y) + r * .6f;
        if (p.y < nose + .31f) p.y = z0 + (p.y - nose); else p.y = std::max(p.y, z0 + .30f + (p.y - nose - .30f) * .02f);
        if (q.n.y > .3f) p.y -= (y > 1.1f ? .06f * (y - 1.1f) : 0) + r * .8f;
        return V{p.x, y, p.y};
    };
    V black{.10f, .105f, .11f};
    Look coat{V{1, 1, 1}, 1}, trim{black, 0, code(Bare, Satin)}, glass{V{1, 1, 1}, 0, 4, Glazed}, dark{V{.08f, .08f, .085f}, 0, code(Bare, Matte)};
    b.build(bend, [&](V p, V n, float y) {
        float side = fabsf(n.x), zc = p.z;
        if (y < .46f) { if (side > .8f) for (float a : {front, rear}) if (fabsf(zc - a) < .44f) return Look{V{}, 0, 0, Solid, Shell, true}; return trim; }
        if (side > .8f && y < .86f) for (float a : {front, rear}) if (fabsf(zc - a) < .44f) return Look{V{}, 0, 0, Solid, Shell, true};
        if (n.z < -.35f || (zc < -1.4f && n.y > .25f)) {
            if (y > 1.20f && y < 1.80f) return fabsf(p.x) > .80f ? trim : glass;
            if (y > 1.12f && y <= 1.20f) return trim;
            if (y > .60f && y < .86f && fabsf(p.x) < .55f) return dark;
        }
        if (side > .8f) {
            if (y > 1.12f && y < 1.72f && zc < -.42f && zc > -1.35f) return y > 1.20f && zc < -.42f ? glass : trim;
            if (y > 1.12f && y < 1.72f && zc <= -1.35f) return y > 1.20f && zc > -1.9f ? trim : coat;
            if (y > .60f && y < .66f) return trim;
        }
        if (n.z > .7f && y > 1.20f && y < 1.72f) return fabsf(p.x) < .12f ? trim : fabsf(p.x) < .74f ? glass : coat;
        return coat;
    });
    for (float s : {-1.f, 1.f})
        for (float a : {front, rear}) {
            b.arch(s * half, a, hub, hub + .07f, a - .44f, a + .44f, .24f, .86f, coat);
        }
    Builder q(out);
    for (float s : {-1.f, 1.f}) {
        // Shut lines, slide rail, handles, mirror, lamps.
        q.paint(black, Matte);
        for (float z : {-1.34f, -.38f, .68f}) q.box(s * (half + .001f), .47f, z, .006f, 1.25f, .008f);
        q.box(s * (half + .002f), 1.06f, 1.35f, .008f, .02f, 1.25f);
        q.paint(black, Satin);
        for (float z : {-.52f, -.24f}) q.box(s * (half + .012f), 1.0f, z, .02f, .028f, .13f);
        q.box(s * (half + .11f), 1.18f, -1.40f, .19f, .23f, .10f);
        q.box(s * (half + .02f), 1.20f, -1.38f, .06f, .05f, .05f);
        q.paint(V{.8f, .85f, .9f}, GlassFinish);
        q.quad({s * (half + .11f) - .08f, 1.20f, -1.348f}, {s * (half + .11f) + .08f, 1.20f, -1.348f}, {s * (half + .11f) + .08f, 1.39f, -1.348f}, {s * (half + .11f) - .08f, 1.39f, -1.348f});
        // Head lamps wrap the corner.
        float x0 = s * .58f, x1 = s * .90f;
        V a{x0, .74f, nose + .042f}, c{x1, .76f, nose + .20f}, up{0, .15f, .03f};
        if (s > 0) std::swap(a, c);
        V out_{0, 0, -.03f};
        q.paint(black, GlassFinish);
        q.quad(c + out_ * .6f, a + out_ * .6f, a + up + out_ * .6f, c + up + out_ * .6f);
        bulbs(out, c + out_ + up * .45f, a + out_ + up * .45f, a + up * .9f + out_, c + up * .9f + out_, HeadLamp, 3.f);
        bulbs(out, c + out_ + up * .08f, a + out_ + up * .08f, a + up * .36f + out_, c + up * .36f + out_, s > 0 ? RightFront : LeftFront, 1);
        float x = s * .885f, z = tail + .012f;
        bulbs(out, V{x - .06f, 1.02f, z}, V{x + .06f, 1.02f, z}, V{x + .06f, 1.34f, z - .012f}, V{x - .06f, 1.34f, z - .012f}, TailLamp, 1.6f);
        bulbs(out, V{x - .06f, .88f, z}, V{x + .06f, .88f, z}, V{x + .06f, 1.02f, z}, V{x - .06f, 1.02f, z}, s > 0 ? RightRear : LeftRear, .85f);
        bulbs(out, V{x - .06f, .80f, z}, V{x + .06f, .80f, z}, V{x + .06f, .88f, z}, V{x - .06f, .88f, z}, BackLamp, .48f);
        for (int k = 0; k < 2; ++k) truckWheel(out, V{s * .84f, hub, k ? rear : front}, hub, .21f, s, WheelPart + k * 2 + (s > 0), false);
    }
    q.paint(black, Satin);
    q.box(0, .40f, nose + .02f, 1.55f, .16f, .10f);
    q.box(0, .38f, tail + .03f, 1.80f, .18f, .12f);
    q.box(.30f, 1.02f, tail + .01f, .20f, .05f, .03f);
    q.paint(black, Matte);
    q.box(0, .47f, tail - .002f, .010f, 1.40f, .012f);
    q.box(0, .22f, 0, 1.5f, .06f, 4.6f);
    plate(out, V{0, .47f, nose - .032f}, -1, .37f, .10f);
    plate(out, V{0, .86f, tail + .008f}, 1, .37f, .13f);
    return out;
}

// A rigid delivery truck: tilt cab, chassis and an insulated box body.
inline Mesh truck() {
    Mesh out;
    const float half = 1.10f, nose = -4.10f, back = -2.35f, front = -2.98f, rear = 1.52f, hub = .47f;
    Body b{out, {}, {.42f, .60f, .80f, 1.06f, 1.16f, 1.38f, 1.48f, 1.62f, 2.20f, 2.32f, 2.44f, 2.54f, 2.60f, 2.63f}};
    std::vector<float> cuts{front - .56f, front + .56f, -3.62f, -3.55f, -2.60f, -2.52f};
    b.outline(half, nose, back, .22f, .07f, cuts);
    auto bend = [&](const ShellPoint &q, float y) {
        float r = y > 2.32f ? .32f - sqrtf(std::max(0.f, .32f * .32f - (y - 2.32f) * (y - 2.32f))) : 0, rake = y > 1.4f ? (y - 1.4f) * .16f : 0;
        P p = q.at;
        p.x -= copysignf(std::min(fabsf(p.x), (r * .5f + (y > 1.4f ? (y - 1.4f) * .04f : 0)) * fabsf(q.n.x)), p.x);
        if (q.n.y < .1f) p.y += (rake + r * .9f) * std::max(0.f, -q.n.y);
        return V{p.x, y, p.y};
    };
    V black{.10f, .105f, .11f};
    Look coat{V{1, 1, 1}, 1}, trim{black, 0, code(Bare, Satin)}, glass{V{1, 1, 1}, 0, 5, Glazed}, hole{V{}, 0, 0, Solid, Shell, true};
    b.build(bend, [&](V p, V n, float y) {
        if (fabsf(n.x) > .8f && y < 1.16f && fabsf(p.z - front) < .56f) return hole;
        if (n.z < -.35f) {
            if (y > 1.48f && y < 2.20f) return glass;
            if (y > 1.38f && y < 1.48f) return trim;
            if (y > .80f && y < 1.06f && fabsf(p.x) < .8f) return trim;
            if (y < .60f) return trim;
        }
        if (fabsf(n.x) > .8f && y > 1.48f && y < 2.20f) return p.z < -3.62f || p.z > -2.60f ? coat : p.z < -3.55f ? trim : glass;
        if (n.z > .8f && y > 1.62f && y < 2.20f) return fabsf(p.x) < .7f ? glass : coat;
        return coat;
    });
    for (float s : {-1.f, 1.f}) b.arch(s * half, front, hub, hub + .10f, front - .56f, front + .56f, .42f, 1.16f, coat);
    Builder q(out);
    q.paint(black, Matte);
    for (float s : {-1.f, 1.f}) q.box(s * .42f, .72f, .85f, .09f, .24f, 6.4f);                 // rails
    q.box(0, .50f, front, 1.7f, .12f, .12f);
    q.box(0, .47f - .08f, rear, 1.7f, .16f, .16f);
    // The box, with folded edges and door hardware.
    float z0 = -2.20f, z1 = 4.10f, y0 = 1.02f, y1 = 3.25f, w = 1.21f;
    q.paint(V{.95f, .95f, .94f}, Satin);
    q.box(0, y0, (z0 + z1) / 2, 2 * w, y1 - y0, z1 - z0);
    q.paint(V{.72f, .73f, .74f}, Metal);
    for (float s : {-1.f, 1.f}) {
        q.box(s * w, y0 - .02f, (z0 + z1) / 2, .05f, .10f, z1 - z0 + .02f);
        q.box(s * w, y1 - .06f, (z0 + z1) / 2, .05f, .08f, z1 - z0 + .02f);
        for (float z : {z0, z1}) q.box(s * (w - .01f), y0, z, .07f, y1 - y0, .05f);
        q.box(s * .30f, y0 + .08f, z1 + .02f, .025f, y1 - y0 - .2f, .025f);
        q.box(s * .85f, y0 + .08f, z1 + .02f, .025f, y1 - y0 - .2f, .025f);
        q.paint(black, Matte);
        q.box(s * 1.0f, .55f, -.55f, .06f, .30f, 2.6f);                                          // side guard
        q.box(s * .98f, .70f, rear - .75f, .44f, .30f, .03f);
        q.box(s * .98f, .40f, rear + .80f, .44f, .50f, .02f);                                    // mud flap
        q.box(s * 1.30f, 1.55f, -3.72f, .10f, .56f, .10f);                                       // mirror
        q.box(s * 1.20f, 2.00f, -3.70f, .20f, .04f, .04f);
        q.paint(V{.72f, .73f, .74f}, Metal);
        for (int k = 0; k < 2; ++k) {
            truckWheel(out, V{s * .99f, hub, k ? rear : front}, hub, k ? .52f : .26f, s, WheelPart + k * 2 + (s > 0), k == 1);
        }
        float x0 = s * .66f, x1 = s * 1.0f, z = nose - .012f;
        float lo = std::min(x0, x1), hi = std::max(x0, x1);
        bulbs(out, V{hi, .84f, z}, V{lo, .84f, z}, V{lo, 1.0f, z}, V{hi, 1.0f, z}, HeadLamp, 3);
        bulbs(out, V{hi, .74f, z}, V{lo, .74f, z}, V{lo, .82f, z}, V{hi, .82f, z}, s > 0 ? RightFront : LeftFront, 1);
        z = z1 + .06f;
        bulbs(out, V{lo - .1f, .78f, z}, V{hi, .78f, z}, V{hi, .92f, z}, V{lo - .1f, .92f, z}, TailLamp, 1.6f);
        bulbs(out, V{lo - .1f, .68f, z}, V{hi, .68f, z}, V{hi, .77f, z}, V{lo - .1f, .77f, z}, s > 0 ? RightRear : LeftRear, .85f);
    }
    q.paint(black, Satin);
    q.box(0, .62f, z1 + .02f, 2.3f, .34f, .06f);
    q.box(-.95f, .52f, -1.55f, .45f, .5f, .8f);                                                   // tank
    q.box(0, 2.63f, -3.0f, 1.5f, .30f, .9f);                                                       // roof deflector
    plate(out, V{0, .56f, nose - .015f}, -1, .37f, .10f);
    plate(out, V{0, .52f, z1 + .055f}, 1, .37f, .13f);
    return out;
}

// A round bar bent through some points, with round shading along its curves.
inline void bent(Builder &m, const std::vector<V> &way, float r, bool closed = false, int sides = 9) {
    const int n = int(way.size());
    auto at = [&](int i) { return way[size_t(closed ? (i + n) % n : std::clamp(i, 0, n - 1))]; };
    std::vector<V> side(way.size()), up(way.size());
    for (int i = 0; i < n; ++i) {
        const V t = simd_normalize(at(i + 1) - at(i - 1));
        V a = i ? side[size_t(i) - 1] : simd_normalize(simd_cross(t, fabsf(t.y) > .9f ? V{1, 0, 0} : V{0, 1, 0}));
        side[size_t(i)] = a = simd_normalize(a - t * simd_dot(a, t));
        up[size_t(i)] = simd_cross(t, a);
    }
    for (int i = 0; i + (closed ? 0 : 1) < n; ++i)
        for (int j = 0; j < sides; ++j) {
            const size_t p = size_t(i), q = size_t((i + 1) % n);
            auto out = [&](size_t k, int e) { float a = e * 2 * pi / sides; return side[k] * cosf(a) + up[k] * sinf(a); };
            const V na = out(p, j), nb = out(p, j + 1), nc = out(q, j + 1), nd = out(q, j);
            m.vertex(way[p] + na * r, na, 0, 0); m.vertex(way[p] + nb * r, nb, 0, 0); m.vertex(way[q] + nc * r, nc, 0, 0);
            m.vertex(way[p] + na * r, na, 0, 0); m.vertex(way[q] + nc * r, nc, 0, 0); m.vertex(way[q] + nd * r, nd, 0, 0);
        }
    if (closed) return;
    for (bool last : {false, true})
        for (int j = 0; j < sides; ++j) {
            const size_t k = last ? way.size() - 1 : 0;
            const V t = simd_normalize(last ? at(n - 1) - at(n - 2) : at(0) - at(1));
            auto rim = [&](int e) { float a = e * 2 * pi / sides; return way[k] + (side[k] * cosf(a) + up[k] * sinf(a)) * r; };
            m.vertex(way[k], t, 0, 0); m.vertex(rim(last ? j : j + 1), t, 0, 0); m.vertex(rim(last ? j + 1 : j), t, 0, 0);
        }
}
// More points along a smooth curve through the given ones.
inline std::vector<V> smoothed(const std::vector<V> &q, int each = 5) {
    std::vector<V> out;
    auto at = [&](int i) { return q[size_t(std::clamp(i, 0, int(q.size()) - 1))]; };
    for (int i = 0; i + 1 < int(q.size()); ++i)
        for (int k = 0; k < each; ++k) {
            const float t = float(k) / each;
            const V a = at(i - 1), b = at(i), c = at(i + 1), d = at(i + 2);
            out.push_back((b * 2.f + (c - a) * t + (a * 2.f - b * 5.f + c * 4.f - d) * (t * t) + (b * 3.f - a - c * 3.f + d) * (t * t * t)) * .5f);
        }
    out.push_back(q.back());
    return out;
}

// City buses. kind 0: rigid 12.5 m; 1: the front half of an articulated bus; 2: its back half.
// Silver with a coloured waistband, after the fleet in Perth's streets but without its marks.
struct BusPlan { float nose, tail, front, rear; std::vector<std::array<float, 2>> doors; };
inline BusPlan busPlan(int kind) {
    if (kind == 0) return {-6.25f, 6.25f, -3.55f, 2.75f, {{-5.86f, -4.66f}, {-.70f, .56f}}};
    if (kind == 1) return {-5.30f, 5.30f, -2.85f, 2.55f, {{-4.91f, -3.71f}, {.02f, 1.28f}}};
    return {-3.60f, 3.60f, -9, 1.95f, {{-1.95f, -.69f}}};
}
// A point on the bowed front, a little proud of it.
inline V busNose(const BusPlan &plan, float x, float y, float proud) {
    constexpr float half = 1.25f, r = .46f;
    float u = std::min(half - .01f, fabsf(x)), t = std::max(0.f, u - (half - r)) / r, c = sqrtf(std::max(.01f, 1 - t * t));
    float top = y > 2.62f ? .36f - sqrtf(std::max(0.f, .36f * .36f - (y - 2.62f) * (y - 2.62f))) : 0;
    float back = y > 1.15f ? (y - 1.15f) * .085f + top * .55f : y < .62f ? (.62f - y) * .10f : -.012f * sinf((y - .62f) / .53f * pi);
    return V{x, y, plan.nose + r - r * c + (back - .10f * (1 - (u / half) * (u / half))) * c - proud};
}
constexpr float busFloor = .40f;
// Every seat for a passenger: the ground under the cushion, facing forward. Rows over the wheels stand higher.
inline std::vector<V> busSeats(int kind) {
    const BusPlan plan = busPlan(kind);
    std::vector<V> out;
    std::vector<float> axles{plan.rear};
    if (kind < 2) axles.push_back(plan.front);
    for (float z = plan.nose + (kind < 2 ? 2.55f : .75f); z < plan.tail - .85f; z += .80f)
        for (float s : {-1.f, 1.f}) {
            bool blocked = false, raised = false;
            if (s < 0) for (auto &d : plan.doors) blocked |= z > d[0] - .55f && z < d[1] + .40f;
            for (float a : axles) raised |= fabsf(z - a) < .82f;
            if (!blocked) for (float e : {.625f, 1.015f}) out.push_back(V{s * e, busFloor + (raised ? .22f : 0), z});
        }
    return out;
}
inline V busDriver(int kind) { return V{.66f, busFloor + .14f, busPlan(kind).nose + 1.32f}; }
inline Mesh bus(int kind, Mesh &cabin) {
    Mesh out;
    const BusPlan plan = busPlan(kind);
    const float half = 1.25f, hub = .48f, R = .565f, sill = .34f, waist = 1.20f, glassTop = 2.42f, top = 2.98f;
    const bool nosed = kind < 2, tailed = kind != 1;
    std::vector<float> axles;
    if (kind < 2) axles.push_back(plan.front);
    axles.push_back(plan.rear);
    Body b{out, {}, {sill, .46f, .62f, .84f, 1.06f, waist, 1.27f, 1.36f, 1.70f, 2.05f, glassTop, 2.50f, 2.62f, 2.74f, 2.84f, 2.92f, top}};
    std::vector<float> cuts;
    for (float a : axles) { cuts.push_back(a - .74f); cuts.push_back(a + .74f); }
    for (auto &d : plan.doors) { cuts.push_back(d[0]); cuts.push_back(d[1]); }
    // Window posts about every 1.45 m.
    std::vector<float> posts;
    for (float z = plan.nose + 1.62f; z < plan.tail - .5f; z += 1.47f) { posts.push_back(z); cuts.push_back(z - .028f); cuts.push_back(z + .028f); }
    cuts.push_back(plan.nose + .62f);
    cuts.push_back(plan.tail - .34f);
    std::sort(cuts.begin(), cuts.end());
    std::vector<float> clean;
    for (float z : cuts) if (clean.empty() || z - clean.back() > .006f) clean.push_back(z);
    b.outline(half, plan.nose, plan.tail, nosed ? .46f : .06f, tailed ? .20f : .06f, clean);
    auto bend = [&](const ShellPoint &q, float y) {
        float r = y > 2.62f ? .36f - sqrtf(std::max(0.f, .36f * .36f - (y - 2.62f) * (y - 2.62f))) : 0;
        float lean = y > waist ? (y - waist) * .028f : y < .62f ? (.62f - y) * .10f : 0;
        P p = q.at;
        p.x -= copysignf(std::min(fabsf(p.x), (lean + r * .62f) * fabsf(q.n.x)), p.x);
        if (nosed && q.n.y < -.02f) {
            float back = y > 1.15f ? (y - 1.15f) * .085f + r * .55f : y < .62f ? (.62f - y) * .10f : .012f * sinf((y - .62f) / .53f * pi) * -1;
            p.y += back * -q.n.y - .10f * -q.n.y * (1 - (p.x / half) * (p.x / half)); // bowed in plan
        }
        if (tailed && q.n.y > .02f) p.y -= ((y > 2.3f ? (y - 2.3f) * .20f : 0) + r * .3f) * q.n.y;
        return V{p.x, y, p.y};
    };
    V black{.085f, .09f, .095f};
    Look coat{V{1, 1, 1}, 1}, band{V{1, 1, 1}, 2}, trim{black, 0, code(Bare, GlassFinish)}, matt{black, 0, code(Bare, Satin)}, glass{V{plan.nose, plan.tail, 0}, 0, 6, Glazed}, hole{V{}, 0, 0, Solid, Shell, true};
    auto doorAt = [&](V p, V n) {
        if (n.x > -.8f) return -1;
        for (size_t i = 0; i < plan.doors.size(); ++i) if (p.z > plan.doors[i][0] && p.z < plan.doors[i][1]) return int(i);
        return -1;
    };
    b.build(bend, [&](V p, V n, float y) {
        bool side = fabsf(n.x) > .8f;
        if (!nosed && n.z < -.7f) return matt;
        if (!tailed && n.z > .7f) return matt;
        if (side && y < 1.06f) for (float a : axles) if (fabsf(p.z - a) < .74f) return hole;
        if (doorAt(p, n) >= 0 && y < glassTop) return hole;
        if (nosed && n.z < -.12f && p.z < plan.nose + .75f) {
            // Windscreen, the sign above it and the painted panel below.
            if (y > 2.50f && y < 2.84f) return matt;
            if (y > 1.27f && y <= 2.50f) return n.z < -.30f ? glass : trim;
            if (y > 1.20f && y <= 1.27f) return trim;
            if (y > .84f && y < 1.20f && fabsf(p.x) < .80f) return band;
            return coat;
        }
        if (tailed && n.z > .35f) {
            if (y > 1.36f && y < 2.05f && fabsf(p.x) < .95f) return trim;
            if (y > .62f && y < 1.15f && fabsf(p.x) < .85f) return matt;
            return coat;
        }
        if (side) {
            if (y > waist && y < glassTop && p.z < plan.tail - .34f && p.z > plan.nose + (nosed ? .62f : .12f)) {
                for (float z : posts) if (fabsf(p.z - z) < .03f) return trim;
                return y < 1.27f ? trim : glass;
            }
            if (y > 1.06f && y < waist) return band;
        }
        return coat;
    });
    for (float s : {-1.f, 1.f}) for (float a : axles) b.arch(s * half, a, hub, R, a - .74f, a + .74f, sill, 1.06f, coat);
    Builder q(out);
    V silver{.80f, .82f, .84f}, yellow{.96f, .72f, .06f};
    // Roof units.
    q.paint(V{.90f, .91f, .92f}, Satin);
    float zc = kind == 2 ? .2f : plan.nose + 3.6f;
    q.box(0, top - .02f, zc, 1.70f, .24f, 2.6f);
    q.box(0, top + .18f, zc, 1.40f, .08f, 2.1f);
    if (tailed) q.box(0, top - .04f, plan.tail - 1.9f, 1.6f, .20f, 1.9f);
    q.paint(black, Matte);
    q.box(0, .30f, (plan.nose + plan.tail) / 2, 2.2f, .10f, plan.tail - plan.nose - .5f); // floor pan
    for (float s : {-1.f, 1.f}) {
        for (float a : axles) {
            bool rear = a == plan.rear;
            truckWheel(out, V{s * (rear ? 1.13f : 1.14f), hub, a}, hub, rear ? .56f : .28f, s, WheelPart + (rear ? 2 : 0) + (s > 0), rear);
        }
        q.paint(silver * .55f, Satin);
        for (float z : posts) if (z < plan.tail - 1) q.box(s * (half + .001f), .46f, z, .006f, .60f, .008f); // panel gaps
        if (nosed) {
            auto on = [&](float x, float y, float proud) { return busNose(plan, x, y, proud); };
            // From the viewer's left to right the front runs from +x to -x.
            auto strip = [&](float a, float c, float y0, float y1, float proud, int pieces) {
                const float hi = std::max(a, c), lo = std::min(a, c);
                for (int k = 0; k < pieces; ++k) {
                    float u = hi + (lo - hi) * k / pieces, v = hi + (lo - hi) * (k + 1) / pieces;
                    q.quad(on(u, y0, proud), on(v, y0, proud), on(v, y1, proud), on(u, y1, proud));
                }
            };
            auto ring = [&](float x, float y, float r0, float r1, float proud) {
                constexpr int n = 18;
                for (int k = 0; k < n; ++k) {
                    float u = k * 2 * pi / n, v = (k + 1) * 2 * pi / n;
                    q.quad(on(x + cosf(v) * r0, y + sinf(v) * r0, proud), on(x + cosf(u) * r0, y + sinf(u) * r0, proud), on(x + cosf(u) * r1, y + sinf(u) * r1, proud), on(x + cosf(v) * r1, y + sinf(v) * r1, proud));
                }
            };
            // Two round lamps in a dark housing, with a strip for the indicator over them.
            q.paint(black * .8f, GlassFinish); strip(s * .76f, s * 1.17f, .76f, 1.03f, .010f, 5);
            for (float x : {s * .875f, s * 1.045f}) {
                q.paint(V{.42f, .43f, .45f}, Metal); ring(x, .875f, .080f, .070f, .020f);
                q.paint(V{.16f, .165f, .17f}, Metal); ring(x, .875f, .070f, .034f, .015f);
                constexpr int n = 14;
                const V c = on(x, .875f, .017f);
                for (int k = 0; k < n; ++k) {
                    float u = k * 2 * pi / n, v = (k + 1) * 2 * pi / n;
                    V a = on(x + cosf(v) * .036f, .875f + sinf(v) * .036f, .017f), b = on(x + cosf(u) * .036f, .875f + sinf(u) * .036f, .017f);
                    out.push_back({c.x, c.y, c.z, Bulb, 0, 0, -1, float(HeadLamp), 0, 3, float(Shell), 0, .9f, .92f, .95f, 0});
                    for (V p : {a, b}) out.push_back({p.x, p.y, p.z, Bulb, 0, 0, -1, float(HeadLamp), 0, 3, float(Shell), 0, .9f, .92f, .95f, 0});
                }
            }
            for (int k = 0; k < 5; ++k) {
                float a = s > 0 ? 1.14f - .072f * k : -.79f - .072f * k, c = a - .062f;
                bulbs(out, on(a, .978f, .018f), on(c, .978f, .018f), on(c, 1.004f, .018f), on(a, 1.004f, .018f), s > 0 ? RightFront : LeftFront, 1);
            }
            // The bumper is a part of its own, with a dark opening low down.
            q.paint(black, Satin);
            strip(0, s * 1.20f, .700f, .708f, .004f, 7);
            strip(s * .744f, s * .752f, .40f, .84f, .004f, 1);
            strip(0, s * .62f, .400f, .470f, .005f, 4);
            strip(0, s * 1.16f, 1.196f, 1.206f, .006f, 7);
            // Wipers and the long mirror arms.
            q.paint(black, Satin);
            q.tube({s * .25f, 1.22f, plan.nose - .10f}, {s * .72f, 1.90f, plan.nose - .02f}, .012f, .008f, 5);
            q.tube({s * .95f, 2.52f, plan.nose + .12f}, {s * 1.42f, 2.46f, plan.nose - .10f}, .022f, .020f, 6);
            q.tube({s * 1.42f, 2.46f, plan.nose - .10f}, {s * 1.44f, 2.30f, plan.nose - .10f}, .020f, .020f, 6);
            q.box(s * 1.44f, 1.92f, plan.nose - .10f, .20f, .40f, .10f);
            q.paint(V{.8f, .85f, .9f}, GlassFinish);
            q.quad({s * 1.44f - .085f, 1.94f, plan.nose - .045f}, {s * 1.44f + .085f, 1.94f, plan.nose - .045f}, {s * 1.44f + .085f, 2.30f, plan.nose - .045f}, {s * 1.44f - .085f, 2.30f, plan.nose - .045f});
            q.paint(black, Satin);
        }
        if (tailed) {
            float x = s * 1.02f, z = plan.tail + .014f;
            bulbs(out, V{x - .07f, 1.00f, z}, V{x + .07f, 1.00f, z}, V{x + .07f, 1.22f, z}, V{x - .07f, 1.22f, z}, TailLamp, 1.6f);
            bulbs(out, V{x - .07f, .86f, z}, V{x + .07f, .86f, z}, V{x + .07f, .98f, z}, V{x - .07f, .98f, z}, s > 0 ? RightRear : LeftRear, .85f);
            bulbs(out, V{x - .07f, .74f, z}, V{x + .07f, .74f, z}, V{x + .07f, .84f, z}, V{x - .07f, .84f, z}, BackLamp, .48f);
        }
        for (float z = plan.nose + 2; z < plan.tail - .6f; z += 2.6f) // side repeaters
            bulbs(out, V{s * (half + .006f), .98f, z - .04f * s}, V{s * (half + .006f), .98f, z + .04f * s}, V{s * (half + .006f), 1.02f, z + .04f * s}, V{s * (half + .006f), 1.02f, z - .04f * s}, s > 0 ? RightFront : LeftFront, .6f);
    }
    if (tailed) {
        q.paint(black, Satin);
        for (int k = 0; k < 7; ++k) q.box(0, .66f + k * .065f, plan.tail + .006f, 1.5f, .03f, .02f);
        bulbs(out, V{-.35f, 2.52f, plan.tail - .03f}, V{.35f, 2.52f, plan.tail - .03f}, V{.35f, 2.57f, plan.tail - .04f}, V{-.35f, 2.57f, plan.tail - .04f}, StopLamp, 1.6f);
        plate(out, V{0, .52f, plan.tail + .006f}, 1, .37f, .13f);
    } else {
        // Bellows between the halves.
        q.paint(V{.22f, .225f, .23f}, Matte);
        for (int k = 0; k < 7; ++k) { float z = plan.tail + .03f + k * .11f; q.box(0, .55f, z, 2.36f - (k % 2) * .16f, 2.30f, .06f); }
    }
    if (nosed) plate(out, V{0, .60f, plan.nose - .105f}, -1, .37f, .10f);
    // Door leaves: a dark frame with full-height glass. They slide out and along.
    for (size_t i = 0; i < plan.doors.size(); ++i)
        for (int leaf = 0; leaf < 2; ++leaf) {
            float z0 = plan.doors[i][0], z1 = plan.doors[i][1], m = (z0 + z1) / 2, a = leaf ? m + .006f : z0, c = leaf ? z1 : m - .006f;
            float part = float(LeafPart + std::min<size_t>(i, 1) * 2 + size_t(leaf)), x = -half - .004f, xt = -half + (glassTop - waist) * .028f - .004f;
            auto pane = [&](float za, float zb, float ya, float yb, bool clear) {
                auto lean = [&](float y) { return y > waist ? x + (xt - x) * (y - waist) / (glassTop - waist) : x; };
                V p[] = {{lean(ya), ya, zb}, {lean(ya), ya, za}, {lean(yb), yb, za}, {lean(yb), yb, zb}};
                for (int k : {0, 1, 2, 2, 3, 0}) {
                    Look l = clear ? Look{V{plan.nose, plan.tail, 0}, 0, 7, Glazed} : Look{black, 0, code(Bare, Satin)};
                    l.part = int(part);
                    b.put(p[k], V{-1, 0, 0}, l);
                }
            };
            pane(a, a + .05f, .40f, glassTop, false); pane(c - .05f, c, .40f, glassTop, false);
            pane(a + .05f, c - .05f, .40f, .50f, false); pane(a + .05f, c - .05f, 2.34f, glassTop, false);
            pane(a + .05f, c - .05f, .50f, 2.34f, true);
            // Upright grab handle.
            Builder g(out);
            g.paint(yellow, Satin);
            size_t from = out.size();
            float hz = leaf ? a + .10f : c - .10f;
            g.tube({x + .05f, .95f, hz}, {x + .05f, 1.75f, hz}, .014f, .014f, 6);
            for (size_t k = from; k < out.size(); ++k) out[k].vx = part;
        }
    // Inside, for open doors and for passengers: floor, walls, seats, rails, ceiling lights.
    Builder c(cabin);
    const float z0 = plan.nose + (nosed ? .55f : .06f), z1 = plan.tail - (tailed ? .30f : .06f), low = busFloor;
    c.paint(V{.40f, .42f, .45f}, Satin);
    c.quad({-1.2f, low, z1}, {1.2f, low, z1}, {1.2f, low, z0}, {-1.2f, low, z0});
    c.paint(V{.88f, .88f, .86f}, Satin);
    c.quad({-1.15f, 2.46f, z0}, {1.15f, 2.46f, z0}, {1.15f, 2.46f, z1}, {-1.15f, 2.46f, z1});
    V lining{.70f, .72f, .73f}, cloth{.10f, .34f, .27f}, shellColour{.26f, .28f, .30f};
    for (float s : {-1.f, 1.f}) {
        auto wall = [&](float a, float b, float y0, float y1) {
            c.paint(lining, Satin);
            if (s > 0) c.quad({1.19f, y0, a}, {1.19f, y0, b}, {1.19f, y1, b}, {1.19f, y1, a});
            else c.quad({-1.19f, y0, b}, {-1.19f, y0, a}, {-1.19f, y1, a}, {-1.19f, y1, b});
        };
        auto ledge = [&](float a, float b) { // a rubber sill closes the gap to the glass
            c.paint(V{.10f, .105f, .11f}, Satin);
            const V p[] = {{s * 1.188f, waist - .004f, a}, {s * 1.188f, waist - .004f, b}, {s * 1.243f, 1.280f, b}, {s * 1.243f, 1.280f, a}};
            if (s > 0) c.quad(p[0], p[1], p[2], p[3]);
            else c.quad(p[1], p[0], p[3], p[2]);
        };
        float from = z0;
        if (s > 0) ledge(z0, z1);
        else { float at = z0; for (auto &d : plan.doors) { if (d[0] > at) ledge(at, d[0]); at = std::max(at, d[1]); } ledge(at, z1); }
        if (s < 0) for (auto &d : plan.doors) { if (d[0] > from) wall(from, d[0], low, waist); from = std::max(from, d[1]); }
        wall(from, z1, low, waist);
        wall(z0, z1, glassTop - .04f, 2.46f);
        for (float z : posts) if (s > 0 || std::none_of(plan.doors.begin(), plan.doors.end(), [&](auto &d) { return z > d[0] - .05f && z < d[1] + .05f; })) {
            c.paint(lining * .82f, Satin).box(s * 1.195f, waist, z, .03f, glassTop - waist, .09f); // window posts
        }
        // Wheel boxes stand up into the saloon.
        c.paint(shellColour, Matte);
        for (float a : axles) if (a > z0 && a < z1) c.box(s * .93f, low, a, .54f, .42f, 1.30f);
        c.paint(V{.93f, .74f, .10f}, Satin);
        c.box(s * .30f, low - .008f, (z0 + z1) / 2, .012f, .012f, z1 - z0 - 1.2f); // the edge of the aisle
    }
    for (float x : {-.62f, .62f}) bulbs(cabin, V{x - .06f, 2.455f, z0 + .3f}, V{x + .06f, 2.455f, z0 + .3f}, V{x + .06f, 2.455f, z1 - .3f}, V{x - .06f, 2.455f, z1 - .3f}, CabinLamp, 1, RigidPart);
    for (V q : busSeats(kind)) {
        if (q.x * q.x < .7f * .7f) continue; // one bench for each window seat
        float x = copysignf(.82f, q.x), y = q.y, z = q.z;
        c.paint(shellColour, Satin).box(x, y + .28f, z, .80f, .10f, .44f);
        c.box(x, low, z + .05f, .10f, y + .28f - low, .30f);
        c.paint(cloth, Matte).box(x, y + .38f, z, .76f, .07f, .42f);
        // A back with round shoulders that leans a little and is hollowed for whoever sits in it.
        auto back = [&](float cx, float w, float y0, float y1, float zf, float zb, float hollow) { // front at zf, back at zb
            constexpr int across = 14, up = 10;
            auto edge = [&](float u) { float e = std::max(0.f, (fabsf(u) - .52f) / .48f); return y1 - .11f * (1 - sqrtf(std::max(0.f, 1 - e * e))); };
            auto at = [&](int i, int j, bool front) {
                float u = 2.f * i / across - 1, t = float(j) / up, yy = y0 + (edge(u) - y0) * t;
                return V{cx + u * w / 2, yy, (front ? zf + hollow * (1 - u * u) * sinf(t * pi) : zb + hollow * .45f * (1 - u * u) * sinf(t * pi)) + .10f * (yy - y0) * (yy - y0)};
            };
            auto facing = [&](int i, int j, bool front) {
                V du = at(std::min(i + 1, across), j, front) - at(std::max(i - 1, 0), j, front), dv = at(i, std::min(j + 1, up), front) - at(i, std::max(j - 1, 0), front), n = simd_normalize(simd_cross(du, dv));
                // Rounded towards the rim, as moulded plastic is.
                const float u = 2.f * i / across - 1, t = float(j) / up;
                return simd_normalize((front ? -n : n) + V{powf(fabsf(u), 7) * copysignf(.8f, u), powf(t, 9) * .8f, 0});
            };
            auto put = [&](int i, int j, bool front) { c.vertex(at(i, j, front), facing(i, j, front), float(i) / across, float(j) / up); };
            for (int i = 0; i < across; ++i) for (int j = 0; j < up; ++j) {
                for (auto [p, q] : {std::pair{1, 0}, {0, 0}, {0, 1}, {1, 0}, {0, 1}, {1, 1}}) put(i + p, j + q, true);
                for (auto [p, q] : {std::pair{0, 0}, {1, 0}, {1, 1}, {0, 0}, {1, 1}, {0, 1}}) put(i + p, j + q, false);
            }
            for (int i = 0; i < across; ++i) c.quad(at(i, up, false), at(i + 1, up, false), at(i + 1, up, true), at(i, up, true));
            for (int j = 0; j < up; ++j) {
                c.quad(at(0, j, true), at(0, j, false), at(0, j + 1, false), at(0, j + 1, true));
                c.quad(at(across, j, false), at(across, j, true), at(across, j + 1, true), at(across, j + 1, false));
            }
        };
        for (float e : {-.198f, .198f}) {
            c.paint(cloth, Matte); back(x + e, .34f, y + .44f, y + 1.00f, z + .175f, z + .225f, .022f);
            c.paint(V{.42f, .60f, .20f}, Matte); // lines woven into the cloth
            for (float o : {-.085f, .085f}) for (int j = 0; j < 6; ++j) { float a = y + .50f + j * .07f, t = (a - y - .44f) / .56f, zz = z + .173f + .022f * (1 - .25f) * sinf(t * pi) + .10f * (a - y - .44f) * (a - y - .44f); c.quad({x + e + o + .008f, a, zz}, {x + e + o - .008f, a, zz}, {x + e + o - .008f, a + .05f, zz + .002f}, {x + e + o + .008f, a + .05f, zz + .002f}); }
            c.paint(shellColour, Satin); back(x + e, .375f, y + .30f, y + 1.03f, z + .222f, z + .250f, .024f);
        }
        // A handle on the corner by the aisle.
        const float hand = x - copysignf(.36f, x), hz = z + .30f;
        c.paint(V{.93f, .70f, .08f}, Satin);
        std::vector<V> grip;
        for (P q : {P{.155f, .985f}, P{.125f, 1.030f}, P{.070f, 1.072f}, P{.010f, 1.082f}, P{-.030f, 1.050f}, P{-.040f, .985f}, P{-.040f, .900f}}) grip.push_back(V{hand + copysignf(1.f, x) * q.x, y + q.y, hz});
        bent(c, smoothed(grip), .0125f);
    }
    c.paint(yellow, Satin);
    int k = 0;
    for (float z = z0 + 1.5f; z < z1 - .2f; z += 1.6f, ++k)
        for (float x : {-.42f, .42f}) {
            c.paint(yellow, Satin).tube({x, low, z}, {x, 2.46f, z}, .017f, .017f, 7);
            if (k % 2 == (x > 0)) { c.paint(V{.75f, .06f, .05f}, Satin).box(x, 1.42f, z - .02f, .05f, .09f, .04f); }
        }
    for (float x : {-.42f, .42f}) {
        c.paint(yellow, Satin).tube({x, 2.05f, z0 + .9f}, {x, 2.05f, z1 - .1f}, .015f, .015f, 6);
        c.paint(shellColour, Matte);
        for (float z = z0 + 1.9f; z < z1 - .3f; z += .8f) { // straps: webbing over the rail, with a ring to hold
            const float lean = .02f * sinf(z * 7);
            c.paint(V{.13f, .135f, .14f}, Matte).box(x, 1.905f, z, .005f, .16f, .026f);
            c.paint(V{.93f, .70f, .08f}, Satin);
            std::vector<V> ring;
            for (int k = 0; k < 28; ++k) { float a = k * 2 * pi / 28; ring.push_back(V{x + lean * (1 - cosf(a)) * .5f, 1.853f + .056f * cosf(a), z + .052f * sinf(a)}); }
            bent(c, ring, .0080f, true);
        }
    }
    for (auto &d : plan.doors) c.paint(yellow, Satin).box(-1.18f, low - .004f, (d[0] + d[1]) / 2, .06f, .012f, d[1] - d[0]);
    if (nosed) {
        // The driver's corner: seat, desk, wheel, and the half-height partition behind.
        float z = plan.nose + 1.32f, floor_ = low + .14f;
        c.paint(V{.13f, .135f, .14f}, Matte);
        c.box(.66f, low, z - .10f, 1.0f, .14f, 1.5f);
        c.box(.66f, floor_ + .34f, z, .50f, .12f, .48f); c.box(.66f, floor_ + .46f, z + .24f, .50f, .82f, .10f);
        c.paint(V{.17f, .175f, .18f}, Satin);
        c.box(.66f, floor_, z - .82f, 1.04f, .62f, .26f);
        c.box(.66f, floor_ + .60f, z - .74f, 1.04f, .09f, .34f);
        c.box(-.35f, low, plan.nose + .50f, 1.0f, .66f, .14f);
        for (int i = 0; i < 18; ++i) {
            auto at = [&](int j) { float a = j * 2 * pi / 18; return V{.66f + .225f * cosf(a), floor_ + .70f + .10f * sinf(a), z - .50f + .20f * sinf(a)}; };
            c.tube(at(i), at(i + 1), .015f, .015f, 6);
        }
        c.tube({.66f, floor_ + .55f, z - .60f}, {.66f, floor_ + .70f, z - .50f}, .03f, .05f, 7);
        c.paint(lining * .9f, Satin).box(.64f, low, z + .52f, 1.08f, 1.02f, .04f);
        c.paint(V{.80f, .82f, .83f}, Metal).tube({.10f, low, z + .52f}, {.10f, 2.46f, z + .52f}, .018f, .018f, 7);
        // Fare reader beside the door.
        c.paint(V{.08f, .30f, .24f}, Satin).box(-.28f, 1.12f, plan.nose + 1.55f, .16f, .26f, .07f);
        c.paint(V{.30f, .75f, .62f}, Screen).box(-.28f, 1.24f, plan.nose + 1.512f, .10f, .08f, .006f);
        c.paint(V{.80f, .82f, .83f}, Metal).tube({-.28f, low, plan.nose + 1.56f}, {-.28f, 1.14f, plan.nose + 1.56f}, .02f, .02f, 7);
    }
    for (auto &v : cabin) v.vx = RigidPart;
    return out;
}
// The cockpit seen from outside through an open door. Side panels are cut at the door's back edge and
// swing with it, and the front passenger's seat is mirrored for the driver.
inline Mesh openCabin(const std::vector<float> &trim) {
    Mesh out;
    auto add = [&](const Vert *t, int part) { for (int k = 0; k < 3; ++k) { out.push_back(t[k]); out.back().vx = float(part); } };
    for (size_t i = 0; i + 47 < trim.size(); i += 48) {
        const float *p = &trim[i];
        int kind = int(p[3] + .5f), piece = int(p[11] + .5f);
        if (kind == 22 || piece > 1) continue; // live mirrors and gauge needles
        Vert t[3];
        for (int k = 0; k < 3; ++k) {
            const float *q = p + 16 * k;
            V c{powf(std::max(q[12], 0.f), 1.075f), powf(std::max(q[13], 0.f), 1.075f), powf(std::max(q[14], 0.f), 1.075f)};
            // The cockpit is a little larger than the shells, as it was made to be seen from the seat.
            float y = q[1] < .95f ? .03f + q[1] * .87f : .8565f + (q[1] - .95f) * .74f;
            t[k] = {q[0] * .86f, y, q[2], Solid, q[4], q[5], q[6], code(Bare, kind == 19 ? Metal : kind == 21 ? Satin : Matte), q[2], q[1], 0, 0, c.x, c.y, c.z, 0};
            if (piece == 1) { // the column's rake
                float a = -.265f, h = t[k].y - .8935f, z = t[k].z + .116f, ny = t[k].ny, nz = t[k].nz;
                t[k].y = .8935f + h * cosf(a) - z * sinf(a); t[k].z = -.116f + z * cosf(a) + h * sinf(a);
                t[k].ny = ny * cosf(a) - nz * sinf(a); t[k].nz = nz * cosf(a) + ny * sinf(a);
            }
        }
        V m = (V{t[0].x, t[0].y, t[0].z} + V{t[1].x, t[1].y, t[1].z} + V{t[2].x, t[2].y, t[2].z}) / 3;
        if (fabsf(m.x) > .80f || (fabsf(m.x) > .60f && m.y > .93f) || m.y > 1.24f || m.z > 1.15f || m.z < -.62f) continue; // mirrors, pillars and lining: the body has its own
        if (m.z > .32f && fabsf(m.x) > .50f && m.y > .86f) continue; // the glass of the back doors stands further in than the belts
        auto all = [&](auto test) { return test(t[0]) && test(t[1]) && test(t[2]); };
        float s = m.x > 0 ? 1.f : -1.f;
        if (all([&](const Vert &v) { return v.x * s > .615f && v.y < .95f && v.z > -.70f && (v.y > .28f || v.x * s > .70f); })) {
            constexpr float edge = .306f;
            // Cut across the back edge of the front door.
            Vert front[6], rear[6];
            int nf = 0, nr = 0;
            for (int k = 0; k < 3; ++k) {
                const Vert &a = t[k], &b = t[(k + 1) % 3];
                (a.z <= edge ? front[nf++] : rear[nr++]) = a;
                if ((a.z <= edge) != (b.z <= edge)) {
                    float u = (edge - a.z) / (b.z - a.z);
                    Vert c = a;
                    c.x += (b.x - a.x) * u; c.y += (b.y - a.y) * u; c.z = edge;
                    front[nf++] = c; rear[nr++] = c;
                }
            }
            for (int k = 1; k + 1 < nf; ++k) { Vert q[] = {front[0], front[k], front[k + 1]}; add(q, s > 0 ? DoorPart : DoorPart + 1); }
            for (int k = 1; k + 1 < nr; ++k) { Vert q[] = {rear[0], rear[k], rear[k + 1]}; add(q, RigidPart); }
            continue;
        }
        add(t, RigidPart);
        if (piece == 0 && all([](const Vert &v) { return v.x > -.69f && v.x < -.13f && v.y > .34f && v.y < 1.24f && v.z > -.14f && v.z < .72f; })) {
            for (auto &v : t) { v.x = -v.x; v.nx = -v.nx; }
            add(t, RigidPart);
        }
    }
    return out;
}
} // namespace build

// The bodywork comes as a coarse net, and clear coat and glass mirror every corner of it. Curve the surface between the
// points of the net (positions after Vlachos and others, "Curved PN triangles", 2001), then even out how it turns.
struct Skin {
    struct Node { V at, n, sum; bool glass; };
    std::vector<Node> nodes;
    std::vector<int> of;                     // the node of each corner, or -1 off the paint and the glass
    std::unordered_map<uint64_t, int> edges; // how many painted triangles meet at each edge
    static uint64_t edge(int a, int b) { return uint64_t(std::min(a, b)) << 32 | uint32_t(std::max(a, b)); }
    static bool glass(const Vert &v) { return int(v.kind + .5f) == Glazed; }
    static bool coat(const Vert &v) { return glass(v) || (v.aux == 1 && int(v.kind + .5f) == Solid); }

    explicit Skin(const Mesh &m) : of(m.size(), -1) {
        std::unordered_map<uint64_t, std::vector<int>> spots;
        for (size_t i = 0; i < m.size(); ++i) {
            const Vert &v = m[i];
            if (!coat(v)) continue;
            const V at{v.x, v.y, v.z}, n = simd_normalize(V{v.nx, v.ny, v.nz} + V{0, 1e-6f, 0});
            auto cell = [](float x) { return uint64_t(int64_t(lroundf(x * 2000)) + (1 << 20)) & 0x1fffff; };
            auto &here = spots[cell(v.x) << 42 | cell(v.y) << 21 | cell(v.z)];
            for (int k : here) if (nodes[size_t(k)].glass == glass(v) && simd_dot(nodes[size_t(k)].n, n) > .90f) { of[i] = k; break; } // a crease keeps both sides apart
            if (of[i] < 0) { of[i] = int(nodes.size()); here.push_back(of[i]); nodes.push_back({at, n, n, glass(v)}); }
            else nodes[size_t(of[i])].sum += n;
        }
        for (auto &q : nodes) q.n = simd_normalize(q.sum);
        for (size_t t = 0; t + 2 < m.size(); t += 3) if (of[t] >= 0) for (size_t k = 0; k < 3; ++k) ++edges[edge(of[t + k], of[t + (k + 1) % 3])];
    }
    void even(int passes) {
        for (; passes > 0; --passes) {
            for (auto &q : nodes) q.sum = q.n * 2;
            for (auto &e : edges) {
                Node &a = nodes[size_t(e.first >> 32)], &b = nodes[size_t(e.first & 0xffffffff)];
                const float w = std::clamp((simd_dot(a.n, b.n) - .85f) * 10, 0.f, 1.f) / (1 + simd_distance_squared(a.at, b.at) / .0016f);
                const V n = a.n;
                a.sum += b.n * w;
                b.sum += n * w;
            }
            for (auto &q : nodes) q.n = simd_normalize(q.sum);
        }
    }
    void put(Mesh &m) const { for (size_t i = 0; i < m.size(); ++i) if (of[i] >= 0) { const V n = nodes[size_t(of[i])].n; m[i].nx = n.x; m[i].ny = n.y; m[i].nz = n.z; } }
};
inline void polish(Mesh &m) {
    Mesh out;
    out.reserve(m.size() * 5 / 2);
    Skin net(m);
    net.even(2);
    net.put(m);
    for (size_t t = 0; t + 2 < m.size(); t += 3) {
        if (net.of[t] < 0) { out.insert(out.end(), m.begin() + long(t), m.begin() + long(t) + 3); continue; }
        const Vert v[3] = {m[t], m[t + 1], m[t + 2]};
        Vert mid[3];
        for (size_t k = 0; k < 3; ++k) {
            const Vert &a = v[k], &b = v[(k + 1) % 3];
            Vert &c = mid[k] = a;
            const V pa{a.x, a.y, a.z}, pb{b.x, b.y, b.z}, na{a.nx, a.ny, a.nz}, nb{b.nx, b.ny, b.nz}, d = pb - pa, n = simd_normalize(na + nb);
            V p = (pa + pb) / 2;
            if (net.edges[Skin::edge(net.of[t + k], net.of[t + (k + 1) % 3])] == 2) p -= (na * simd_dot(d, na) - nb * simd_dot(d, nb)) / 8;
            c.x = p.x; c.y = p.y; c.z = p.z; c.nx = n.x; c.ny = n.y; c.nz = n.z;
            c.u = (a.u + b.u) / 2; c.v = (a.v + b.v) / 2; c.r = (a.r + b.r) / 2; c.g = (a.g + b.g) / 2; c.b = (a.b + b.b) / 2;
            if (Skin::glass(a)) c.u = p.x, c.v = p.y, c.aux = p.z; // glass knows where it is in the car
        }
        for (const Vert &q : {v[0], mid[0], mid[2], mid[0], v[1], mid[1], mid[2], mid[1], v[2], mid[0], mid[1], mid[2]}) out.push_back(q);
    }
    Skin fine(out);
    fine.even(4);
    fine.put(out);
    m.swap(out);
}

inline Model buildModel(int type) {
    Model m;
    Mesh &full = m.mesh[0];
    switch (type) {
    case Sedan: full = build::shell(0); break;
    case Crossover: full = build::shell(1); break;
    case Wagon: full = build::shell(2); break;
    case Ute: full = build::ute(); break;
    case Van: full = build::van(); break;
    case Truck: full = build::truck(); break;
    case BusClass: full = build::bus(0, m.cabin); break;
    case Bendy: full = build::bus(1, m.cabin); break;
    default: full = build::bus(2, m.cabin); break;
    }
    const Machine &k = fleet()[size_t(type)];
    for (int i = 0; i < 4; ++i) { const Hub &h = k.hubs[size_t(i)]; m.hub[i] = simd_float4{h.at.x, h.at.y, h.at.z, h.radius}; }
    // The hinges have no use for a height. It holds how far out the faces of the spokes stand, or 0 for a steel wheel, and
    // the shade of that steel.
    float face = 0;
    if (type <= Ute) for (auto &v : full) if (int(v.vx + .5f) == WheelPart + 1 && fabsf(hypotf(v.y - m.hub[1].y, v.z - m.hub[1].z) / m.hub[1].w - .18f) < .012f) face = std::max(face, v.x - .003f);
    m.hinge[0] = simd_float4{.90f, face, -.865f, 1};
    m.hinge[1] = simd_float4{-.90f, type == Van ? .21f : .49f, -.865f, -1};
    m.mesh[1] = build::coarse(full, type < Van ? .075f : .11f);
    m.mesh[2] = build::coarse(full, type < Van ? .19f : .26f);
    if (type <= Ute) polish(full);
    return m;
}

// Colours in the proportions seen on Australian roads: mostly white, then greys, blue and red.
inline V carPaint(int seed) {
    static const struct { float share; V colour; } table[] = {
        {.36f, {.93f, .93f, .92f}}, {.13f, {.70f, .72f, .74f}}, {.12f, {.36f, .38f, .40f}}, {.13f, {.14f, .145f, .155f}}, {.08f, {.15f, .21f, .32f}},
        {.07f, {.48f, .11f, .10f}}, {.04f, {.29f, .39f, .49f}}, {.03f, {.52f, .50f, .44f}}, {.02f, {.30f, .36f, .28f}}, {.01f, {.74f, .46f, .16f}}, {.01f, {.74f, .67f, .28f}}};
    Dice d(uint32_t(seed) * 7919u + 3u);
    float u = d(), shade = d.range(.94f, 1.03f);
    for (auto &t : table) if ((u -= t.share) < 0) return t.colour * shade;
    return table[0].colour;
}
} // namespace street
