#pragma once

#import <Foundation/Foundation.h>
#include "drive.hpp"
#include "motor_signals.hpp"
#include "street_scene.hpp"
#include <zlib.h>
#include <cstdint>
#include <memory>
#include <random>
#include <stdexcept>
#include <unordered_map>

// Native counterpart of portable/{world,roads,drive,traffic}.js. X is east, Z is
// south. Use the native renderer's yaw (clockwise from north) throughout.
namespace motor {
using Point = simd_float2;
// City kerb survey, expressed as signed metres from the westbound centre.
// A parking and coach bay opens towards Barrack Square.
inline float riversideKerb(float x) {
    // In the dashcam at 2:00 the parking strip becomes a left-turn
    // pocket. Only the two through lanes continue past the jetty.
    if (x < 408.f)
        return 3.95f + 3.15f * smooth((x - 367.f) / 14.f);
    float parking = std::clamp(.034f * (585.f - x), 0.f, 3.82f);
    return x >= 422.f ? 3.95f + parking : 7.1f + (parking - 3.15f) * smooth((x - 408.f) / 14.f);
}
// One-way shared street in front of the jetty. These OSM service ways
// (795128840, 266334228, 769460921) are absent from the portable road export.
// The ends meet the exact Riverside Drive nodes in that export.
namespace barrack {
constexpr float halfWidth = 3.7f;
constexpr Point path[] = {{375.8f, -126.5f},   {370.29f, -113.36f}, {364.80f, -99.62f}, {361.23f, -89.95f},
                          {354.72f, -73.13f},  {340.36f, -36.17f},  {338.04f, -33.81f}, {335.18f, -31.48f},
                          {331.43f, -30.55f},  {327.06f, -31.23f},  {276.09f, -51.61f}, {262.41f, -56.55f},
                          {259.03f, -60.41f},  {258.31f, -64.92f},  {259.11f, -69.24f}, {287.22f, -136.48f},
                          {291.92f, -141.45f}, {300.93f, -147.14f}, {303.7f, -148.78f}, {320.3f, -158.5f}};
constexpr size_t count = std::size(path);
// The swept turn starts outside the 7.4 m shared street. Match the
// quarter-circle kerb on the east side, tapering to the first road join.
inline bool apron(float x, float d, float margin) {
    if (x < 369.55f - margin || x > 381.f || d < 3.9f - margin)
        return false;
    float h = std::max(0.f, d - margin - 7.1f);
    float curve = sqrtf(std::max(0.f, h * (5.1f - 2.f * margin - h)));
    float edge = 381.f - std::max(1.26f * h, curve);
    return x < edge && d < 13.f + margin;
}
} // namespace barrack
inline Point forward(float yaw) { return {sin(yaw), -cos(yaw)}; }
inline Point left(Point f) { return {f.y, -f.x}; }

// The tachometer and stereo synthesizer use the same automatic gearbox.
inline float engineSpeed(float speed, float gas, int &gear) {
    // Hysteresis keeps the box from hunting when cruising near a shift.
    constexpr float shifts[] = {8, 14, 22, 31};
    constexpr float ratios[] = {356, 221, 151, 107, 83};
    while (gear < 4 && speed > shifts[gear])
        ++gear;
    while (gear > 0 && speed < shifts[gear - 1] - 2)
        --gear;
    return std::max(790.f, speed * ratios[gear]) + gas * 410;
}

struct Car {
    float x = 0, z = 0, yaw = 0, speed = 0, steer = 0, travel = 0;
    float lateral = 0, wheel = 0;
    float rpm = 790;
    int gear = 0;
    // Only used by AI cars. Distance s starts at the entry end of this edge.
    int edge = -1, dir = 1;
    bool rightLane = false, onDeck = false, stationary = false;
    float s = 0, pace = 1, shift = 0, target = 0, wait = 0;
    bool braking = false;
    Point point() const { return {x, z}; }
};

struct World {
    // The general street layer, once loaded. It sets levels outside the foreshore strip.
    const street::Scene *streets = nullptr;
    friend struct Foreshore;
    Car player;
    Signals signals;
    std::vector<Car> traffic, parked, kerbside;
    struct Bay {
        Point centre, direction;
        float length, width;
        int segment;
    };
    std::vector<Bay> markings; // surveyed bays at the kerb

  private:
    struct Grid {
        int cols, rows;
        float x, z, res;
        void read(NSDictionary *h) {
            cols = [h[@"cols"] intValue];
            rows = [h[@"rows"] intValue];
            x = [h[@"x_left"] floatValue];
            z = [h[@"z_top"] floatValue];
            res = [h[@"res"] floatValue];
            if (cols < 2 || rows < 2 || cols > 8192 || rows > 8192 || res <= 0)
                throw std::runtime_error("Invalid drive grid");
        }
    } grid{}, levels{};
    float scale = 1;
    std::vector<uint8_t> walls;
    std::vector<uint16_t> heights;
    struct RoadVertex {
        float x, y, z;
        uint8_t rgba[4];
    };
    static_assert(sizeof(RoadVertex) == 16);
    std::vector<RoadVertex> mesh;
    struct Stop {
        Point p;
        float distance;
    };
    struct Road {
        int a, b, lanes;
        bool oneway, deck;
        float speed, lane, alternate, halfWidth, halfTravel;
        std::vector<Stop> path;
        float length() const { return path.back().distance; }
    };
    struct Exit {
        int road, dir;
    };
    struct Segment {
        Point a, tangent;
        float length, start;
        int road;
        bool playable = true;
        float along(Point p) const { return std::clamp(simd_dot(p - a, tangent), 0.f, length); }
        Point at(float s) const { return a + tangent * s; }
        float distance2(Point p) const { return simd_distance_squared(p, at(along(p))); }
    };
    std::vector<Road> roads;
    std::vector<Segment> segments;
    size_t packedSegments = 0; // native additions do not have portable mesh quads
    // Small, padded spatial bins. Road, kerb and lamp probes usually need
    // one tile, even at a bend or across a tile boundary.
    static constexpr float tile = 16, padding = 8;
    int cols = 0, rows = 0;
    std::vector<std::vector<int>> tiles;
    std::unordered_map<int, std::vector<int>> parkedTiles;
    int tileX(float x) const { return int(floorf((x - grid.x) / tile)); }
    int tileZ(float z) const { return int(floorf((z - grid.z) / tile)); }
    const std::vector<int> &nearby(Point p) const {
        static const std::vector<int> empty;
        int x = tileX(p.x), z = tileZ(p.y);
        if (x < 0 || z < 0 || x >= cols || z >= rows)
            return empty;
        return tiles[z * cols + x];
    }
    void indexRoads() {
        cols = int(ceilf(grid.cols * grid.res / tile));
        rows = int(ceilf(grid.rows * grid.res / tile));
        tiles.assign(cols * rows, {});
        segments.clear();
        for (int index = 0; index < int(roads.size()); ++index) {
            const auto &r = roads[index];
            float reach = r.halfWidth + padding;
            for (size_t i = 1; i < r.path.size(); ++i) {
                Point a = r.path[i - 1].p, b = r.path[i].p;
                Point lo = simd_min(a, b) - reach, hi = simd_max(a, b) + reach;
                int id = int(segments.size());
                segments.push_back(
                    {a, simd_normalize(b - a), simd_length(b - a), r.path[i - 1].distance, index});
                for (int z = std::max(0, tileZ(lo.y)); z <= std::min(rows - 1, tileZ(hi.y)); z++)
                    for (int x = std::max(0, tileX(lo.x)); x <= std::min(cols - 1, tileX(hi.x)); x++)
                        tiles[z * cols + x].push_back(id);
            }
        }
    }
    // The mobile height grid combines terrain and bridges. Index the native
    // terrain separately so lower streets can continue beneath the freeway.
    struct GroundFace {
        Point a, u, v;
        float y, dy, dz;
    };
    std::vector<GroundFace> faces;
    std::vector<std::vector<int>> groundTiles;
    void indexGround() {
        groundTiles.assign(cols * rows, {});
        faces.clear();
        NSData *geo =
            [NSData dataWithContentsOfFile:@"data/geo.bin" options:NSDataReadingMappedAlways error:nil];
        if (!geo)
            return; // portable-only tests still have the sampled height field
        auto raw = static_cast<const float *>(geo.bytes);
        for (size_t i = 0; i + 48 <= geo.length / sizeof(float); i += 48) {
            auto t = raw + i;
            if (t[3] != 5)
                continue;
            Point a{t[0], t[2]}, b{t[16], t[18]}, c{t[32], t[34]};
            Point lo = simd_min(a, simd_min(b, c)), hi = simd_max(a, simd_max(b, c));
            if (hi.x < grid.x || lo.x >= grid.x + cols * tile || hi.y < grid.z ||
                lo.y >= grid.z + rows * tile)
                continue;
            Point u = b - a, v = c - a;
            float det = simd_dot(u, left(v));
            if (fabsf(det) < .00001f)
                continue;
            int id = int(faces.size());
            faces.push_back({a, left(v) / det, -left(u) / det, t[1], t[17] - t[1], t[33] - t[1]});
            for (int z = std::max(0, tileZ(lo.y)); z <= std::min(rows - 1, tileZ(hi.y)); ++z)
                for (int x = std::max(0, tileX(lo.x)); x <= std::min(cols - 1, tileX(hi.x)); ++x)
                    groundTiles[z * cols + x].push_back(id);
        }
    }
    float terrain(float x, float z) const {
        int i = tileX(x), j = tileZ(z);
        if (i >= 0 && j >= 0 && i < cols && j < rows) {
            for (int id : groundTiles[j * cols + i]) {
                const auto &face = faces[id];
                Point d = Point{x, z} - face.a;
                float u = simd_dot(d, face.u), v = simd_dot(d, face.v);
                if (u >= -.0001f && v >= -.0001f && u + v <= 1.0001f)
                    return face.y + u * face.dy + v * face.dz;
            }
        }
        return coarseHeight(x, z);
    }
    // Same two carriageways and 359m parabolic deck as geo/bridges.py.
    static float deckOffset(float x, float z) {
        float west = x + 751 + (z - 189) * (56.f / 354);
        float east = x + 715 + (z - 194) * (55.f / 355);
        return std::min(fabsf(west), fabsf(east)) * .988f;
    }
    static bool narrows(float x, float z) { return z > 165 && z < 574 && x > -836 && x < -683; }
    static float deckHeight(float z) {
        float u = std::clamp((z - 189) / 359, 0.f, 1.f);
        return 3.8f + 18.4f * u * (1 - u);
    }
    // Crossings at the Narrows are separated vertically. Don't let a player
    // on the deck hit vehicles driving underneath.
    static bool sameLevel(const Car &a, const Car &b) {
        return a.onDeck == b.onDeck || !narrows(a.x, a.z) || a.z < 207 || a.z > 539;
    }
    std::unordered_map<int, std::vector<Exit>> exits;
    std::mt19937 rng;
    float recycleClock = 0;
    float random01() { return (rng() >> 8) * 0x1p-24f; }

    void network(NSArray *source) {
        roads.clear();
        exits.clear();
        int cut = -1;
        for (NSDictionary *record in source) {
            Road road{};
            road.a = [record[@"a"] intValue];
            road.b = [record[@"b"] intValue];
            // Separate disconnected ends even if both originally used node -1.
            if (road.a < 0)
                road.a = cut--;
            if (road.b < 0)
                road.b = cut--;
            road.oneway = [record[@"oneway"] boolValue];
            road.speed = [record[@"speed"] floatValue];
            float width = [record[@"w"] floatValue];
            road.halfWidth = width * .5f;
            // The paved span also includes edge space outside the through lanes.
            float travel = record[@"travel"] ? [record[@"travel"] floatValue] : width;
            int lanes =
                record[@"lanes"] ? [record[@"lanes"] intValue] : std::max(1, int(roundf(travel / 3.5f)));
            if (travel <= 0 || travel > width || lanes < 1 || lanes > 16)
                throw std::runtime_error("Invalid road cross-section");
            road.halfTravel = travel * .5f;
            road.lanes = lanes;
            road.lane = road.oneway ? (lanes % 2 ? 0 : travel / (2 * lanes))
                                    : (lanes < 2 ? travel / 4 : .5f * (travel - travel / lanes));
            road.alternate = road.oneway && lanes >= 2 ? road.lane - travel / lanes : road.lane;
            for (NSArray *pt in record[@"p"]) {
                Point p{[pt[0] floatValue], [pt[1] floatValue]};
                if (width >= 17.5f && narrows(p.x, p.y) && deckOffset(p.x, p.y) < 10)
                    road.deck = true;
                float len = road.path.empty() ? 0 : simd_distance(p, road.path.back().p);
                if (road.path.empty() || len > .0001f)
                    road.path.push_back({p, road.path.empty() ? 0 : road.length() + len});
            }
            if (road.path.empty() || road.length() < .5f || road.speed <= 0)
                continue;
            // Howard Street has an inferred 7 m paved width. The second
            // inferred lane intersects Chancery House (OSM 147699179).
            // Keep a single through lane and ease the last 40 m away from
            // the west wall. Preserve both graph nodes and the baked asphalt.
            if (road.oneway && !record[@"lanes"] &&
                simd_distance(road.path.front().p, Point{235.8f, -548.2f}) < .15f &&
                simd_distance(road.path.back().p, Point{184.7f, -417.3f}) < .15f) {
                road.lanes = 1;
                road.lane = road.alternate = 0;
                road.halfTravel = 1.75f;
                road.halfWidth = 2.03f;
                for (size_t i = 1; i < road.path.size(); ++i) {
                    Stop &s = road.path[i];
                    float offset = smooth((s.p.y + 479.f) / 22.f) * smooth((-417.3f - s.p.y) / 9.f);
                    s.p += Point{.87f, .343f} * offset;
                    const Stop &previous = road.path[i - 1];
                    s.distance = previous.distance + simd_distance(s.p, previous.p);
                }
            }
            int id = int(roads.size());
            exits[road.a].push_back({id, 1});
            if (!road.oneway)
                exits[road.b].push_back({id, -1});
            roads.push_back(std::move(road));
        }
        if (roads.empty())
            throw std::runtime_error("Missing drive network");
        // Preserve the ordering of the packed mesh. Link the new road to
        // matching graph endpoints without relying on serialized node IDs.
        Road square{};
        square.a = square.b = -1;
        for (auto &road : roads) {
            if (simd_distance_squared(road.path.front().p, barrack::path[0]) < .04f)
                square.a = road.a;
            if (simd_distance_squared(road.path.back().p, barrack::path[barrack::count - 1]) < .04f)
                square.b = road.b;
        }
        if (square.a < 0 || square.b < 0)
            throw std::runtime_error("Missing Barrack Square junction");
        square.oneway = true;
        square.lanes = 1;
        square.halfWidth = barrack::halfWidth;
        square.halfTravel = 1.75f;
        square.speed = 5.f;
        for (Point p : barrack::path) {
            float d = square.path.empty() ? 0 : square.length() + simd_distance(p, square.path.back().p);
            square.path.push_back({p, d});
        }
        exits[square.a].push_back({int(roads.size()), 1});
        roads.push_back(std::move(square));
    }

    void place(Car &c) const {
        const Road &r = roads[c.edge];
        float d = std::clamp(c.dir > 0 ? c.s : r.length() - c.s, 0.f, r.length());
        auto b = std::lower_bound(r.path.begin() + 1, r.path.end(), d,
                                  [](const Stop &s, float target) { return s.distance < target; });
        const Stop &a = *(b - 1);
        float t = (d - a.distance) / (b->distance - a.distance);
        Point from = a.p, to = b->p;
        float lane = c.rightLane ? r.alternate : r.lane;
        // The mapped eastbound centre drifts ~1.6 m from the asphalt at
        // Barrack Street. Fit path vertices so consecutive segments share
        // the same endpoint, including where an exit peels off the road.
        if (r.oneway && std::max(from.x, to.x) >= 315 && std::min(from.x, to.x) <= 921) {
            auto fit = [](Point &p) {
                float side = fabsf(drive::lateral(p.x, p.y) + 9.9f);
                float weight =
                    smooth((p.x - 315) / 17) * smooth((921 - p.x) / 20) * smooth((2.7f - side) / .9f);
                p.y += weight * (drive::center(p.x) - 10.62f - p.y);
                return weight;
            };
            float start = fit(from), end = fit(to);
            float weight = start + t * (end - start);
            lane += weight * ((c.rightLane ? -1.75f : 1.75f) - lane);
        }
        Point f = simd_normalize(to - from) * float(c.dir);
        Point p = from + (to - from) * t + left(f) * (lane + c.shift);
        c.onDeck = r.deck;
        c.x = p.x;
        c.z = p.y;
        c.yaw = atan2f(f.x, -f.y);
    }

    // Seed local driving activity, the surrounding suburbs and the rest of
    // the map separately. Only the local cars follow the player's area.
    void populate(float minimum, bool arriving = false) {
        struct Candidate {
            int edge;
            float start, length, weight;
        };
        std::vector<Candidate> choices[3];
        std::vector<Candidate> ahead;
        Point gaze = forward(player.yaw);
        for (int i = 0; i < int(roads.size()); ++i) {
            const auto &r = roads[i];
            for (size_t j = 1; j < r.path.size(); ++j) {
                const auto &a = r.path[j - 1], &b = r.path[j];
                Point delta = .5f * (a.p + b.p) - player.point();
                float d = simd_length(delta);
                if (d < minimum)
                    continue;
                float length = b.distance - a.distance;
                auto &pool = choices[d < 390 ? 0 : d < 1150 ? 1 : 2];
                float total = (pool.empty() ? 0 : pool.back().weight) + length * r.speed * r.speed;
                pool.push_back({i, a.distance, length, total});
                // Give the driver a scale cue on a new block. Pick from real
                // legal routes in front, with the same spacing checks as elsewhere.
                if (arriving && d < 108 && simd_dot(delta, gaze) > .95f * d) {
                    float weight = (ahead.empty() ? 0 : ahead.back().weight) + length;
                    ahead.push_back({i, a.distance, length, weight});
                }
            }
        }
        for (size_t i = 0; i < traffic.size(); i++) {
            Car &c = traffic[i];
            int zone = i < 16 ? 0 : i < 60 ? 1 : 2;
            if (c.edge >= 0 && (zone > 0 || simd_distance(c.point(), player.point()) < 800))
                continue;
            for (int trial = 0; trial < 90; ++trial) {
                // Sparse areas may not have enough road for all local cars.
                const auto &pool =
                    i < 2 && trial < 15 && !ahead.empty() ? ahead : choices[std::min(2, zone + trial / 30)];
                if (pool.empty())
                    continue;
                auto pick = std::lower_bound(
                    pool.begin(), pool.end(), random01() * pool.back().weight,
                    [](const Candidate &candidate, float w) { return candidate.weight < w; });
                const auto &r = roads[pick->edge];
                Car next;
                next.pace = c.pace;
                next.edge = pick->edge;
                next.dir = r.oneway || random01() < .5f ? 1 : -1;
                next.rightLane = random01() < .4f;
                next.s = pick->start + random01() * pick->length;
                if (next.dir < 0)
                    next.s = r.length() - next.s;
                next.speed = r.speed * next.pace;
                place(next);
                if (!clearBody(next.point(), forward(next.yaw)) || !onRoad(next.x, next.z, -.6f) ||
                    simd_distance(next.point(), player.point()) < minimum)
                    continue;
                bool vacant = true;
                for (const Car &o : traffic)
                    if (o.edge >= 0 && simd_distance(o.point(), next.point()) < 33) {
                        vacant = false;
                        break;
                    }
                if (vacant) {
                    c = next;
                    break;
                }
            }
        }
    }

    // Start the cruise in moving traffic. Project each starting point onto
    // the matching carriageway and let the normal car-following model take over.
    void riversideTraffic() {
        size_t count = 0;
        auto vehicle = [&](float x, bool eastbound, float speed, bool inner) {
            Point origin{x, drive::center(x) - (eastbound ? 10.62f : 0.f)};
            float best = 9;
            Car next;
            for (int id : nearby(origin)) {
                const auto &s = segments[id];
                float d = s.distance2(origin);
                if (!s.playable || d >= best || (eastbound ? s.tangent.x : -s.tangent.x) < .84f)
                    continue;
                best = d;
                next.edge = s.road;
                next.s = s.start + s.along(origin);
            }
            if (next.edge < 0)
                return;
            next.speed = speed;
            next.pace = speed / roads[next.edge].speed;
            next.rightLane = inner;
            place(next);
            if (clearBody(next.point(), forward(next.yaw)))
                traffic[count++] = next;
        };
        vehicle(798, false, 10.65f, false);
        vehicle(731, false, 12.2f, true);
        vehicle(758, true, 12.4f, false);
        vehicle(650, true, 13.1f, true);
        vehicle(614, true, 12.3f, false);
        vehicle(439, true, 12.8f, true);
        vehicle(342, true, 11.5f, false);
    }
    void seedTraffic(bool arriving = false, bool cruise = false) {
        signals.elapsed = 0;
        rng.seed(204802);
        recycleClock = 0;
        traffic.assign(160, Car{});
        for (int i = 0; i < int(traffic.size()); ++i)
            traffic[i].pace = .85f + .2f * fmodf(i * .6180339f, 1.f);
        if (cruise)
            riversideTraffic();
        populate(33, arriving);
    }

    // Choose another legal turn, weighting by road speed squared. Allow a
    // U-turn only at a dead end. A one-way cut has no exit, so recycle.
    void advance(Car &c) {
        const auto &r = roads[c.edge];
        c.s -= r.length();
        auto it = exits.find(c.dir > 0 ? r.b : r.a);
        if (it == exits.end()) {
            c.edge = -1;
            return;
        }
        const auto &choices = it->second;
        float sum = 0;
        for (auto turn : choices)
            if (turn.road != c.edge)
                sum += roads[turn.road].speed * roads[turn.road].speed;
        float pick = random01() * sum;
        Exit next = choices.front();
        for (auto turn : choices) {
            if (sum > 0 && turn.road == c.edge)
                continue;
            next = turn;
            pick -= roads[turn.road].speed * roads[turn.road].speed;
            if (pick <= 0)
                break;
        }
        c.edge = next.road;
        c.dir = next.dir;
    }
    // Separating axes of two 5.0 by 2.1 metre car bodies. Check the pose
    // proposed by either driver, including a turn into an occupied lane.
    static bool overlap(Point p, Point f, const Car &other) {
        Point delta = other.point() - p;
        if (simd_length_squared(delta) > 30)
            return false;
        Point g = forward(other.yaw);
        float parallel = 1 + fabsf(simd_dot(f, g)), cross = fabsf(simd_dot(left(f), g));
        float length = 2.5f * parallel + 1.05f * cross, width = 1.05f * parallel + 2.5f * cross;
        return fabsf(simd_dot(delta, f)) < length && fabsf(simd_dot(delta, g)) < length &&
               fabsf(simd_dot(delta, left(f))) < width && fabsf(simd_dot(delta, left(g))) < width;
    }
    bool hitsKerbside(Point p, Point f) const {
        auto it = parkedTiles.find(tileZ(p.y) * cols + tileX(p.x));
        if (it == parkedTiles.end())
            return false;
        for (int i : it->second)
            if (overlap(p, f, kerbside[i]))
                return true;
        return false;
    }
    void park(Car car) {
        Point p = car.point();
        for (int z = tileZ(p.y - 6); z <= tileZ(p.y + 6); z++)
            for (int x = tileX(p.x - 6); x <= tileX(p.x + 6); x++)
                parkedTiles[z * cols + x].push_back(int(kerbside.size()));
        kerbside.push_back(car);
    }
    void streetParking() {
        // Surveyed bay positions. The use of each bay at sunset is simulated.
        // On-street cars rest on the asphalt and participate in collisions.
        NSData *raw = [NSData dataWithContentsOfFile:@"geo/parking-bays.json"];
        if (!raw)
            return;
        NSDictionary *table = [NSJSONSerialization JSONObjectWithData:raw options:0 error:nil];
        if (![table[@"bays"] isKindOfClass:NSArray.class])
            throw std::runtime_error("Invalid parking bay data");
        for (NSArray *row in table[@"bays"]) {
            if (row.count != 6)
                throw std::runtime_error("Invalid parking bay record");
            Car car{[row[0] floatValue], [row[1] floatValue], [row[2] floatValue]};
            Point p = car.point(), f = forward(car.yaw);
            int owner = -1;
            float best = 1e6f;
            for (int id : nearby(p)) {
                const auto &s = segments[id];
                float d = s.distance2(p);
                auto &r = roads[s.road];
                if (s.playable && !r.deck && d < best && d < r.halfWidth * r.halfWidth &&
                    r.halfTravel < r.halfWidth) {
                    best = d;
                    owner = id;
                }
            }
            if (owner < 0 || !clearBody(p, f))
                continue;
            float l = [row[3] floatValue], w = [row[4] floatValue];
            if (l > 0 && w > 0)
                markings.push_back({p, f, l, w, owner});
            uint32_t seed = [row[5] unsignedIntValue] * 2654435761u;
            if ((seed >> 24) >= 156)
                continue;
            park(car);
        }
        // City of Perth bay centroids on the taper towards Barrack Square.
        // Leave two bays vacant and keep the longer charter zone clear.
        for (Point bay : {Point{502.17f, 5.66f}, Point{495.61f, 5.82f}, Point{482.49f, 6.19f},
                          Point{475.93f, 6.35f}, Point{463.40f, 6.50f}}) {
            Car car{bay.x, drive::center(bay.x) + 1.073f * bay.y, drive::heading(bay.x) * rad - .028f};
            if (clearBody(car.point(), forward(car.yaw)))
                park(car);
        }
    }
    void trafficStep(float dt) {
        recycleClock += dt;
        signals.elapsed += dt;
        F4 lights = signals.heads();
        bool recycle = false;
        for (Car &c : traffic) {
            if (c.edge < 0) {
                recycle = true;
                continue;
            }
            const Road &r = roads[c.edge];
            Point f = forward(c.yaw), delta = player.point() - c.point();
            float front = simd_dot(delta, f), side = simd_dot(delta, left(f));
            float ahead = 1.e6f;
            for (const auto &o : traffic) {
                Point separation = o.point() - c.point();
                if (&o == &c || simd_length_squared(separation) > 1600 || !sameLevel(c, o))
                    continue;
                float distance = simd_dot(separation, f);
                if (distance > 0 && fabsf(simd_dot(separation, left(f))) < 2.2f &&
                    simd_dot(f, forward(o.yaw)) > .5f)
                    ahead = std::min(ahead, distance);
            }
            bool held =
                sameLevel(c, player) && front > 0 && front < 40 && front < ahead && fabsf(side) < 2.2f;
            if (held)
                ahead = front;
            float gap = ahead - 6.3f;
            float want = std::min(r.speed * c.pace, std::max(0.f, gap) / 1.2f);
            float stop = Signals::gap(lights, c.point(), f, c.speed);
            if (stop < 90)
                want = std::min(want, Signals::limit(stop));
            c.braking = want < c.speed - .2f || gap < .5f || stop < .5f;
            c.speed += std::clamp(want - c.speed, -(gap < 3 ? 12.f : 6.f) * dt, 2.5f * dt);
            if (gap < 0 || stop < .18f)
                c.speed = 0;
            c.wait = held && c.speed < 2 ? c.wait + dt : 0;
            if (c.wait > 3 && c.target == 0)
                c.target = c.shift + (side < 0 ? 1 : -1) * (2.6f - fabsf(side));
            if (front < -4.3f || front > 40)
                c.target = 0;
            Car previous = c;
            c.shift += std::clamp(c.target - c.shift, -2 * dt, 2 * dt);
            c.travel += c.speed * dt;
            c.s += c.speed * dt;
            while (c.edge >= 0 && c.s >= roads[c.edge].length())
                advance(c);
            if (c.edge < 0)
                recycle = true;
            else {
                place(c);
                // A turn can bring cars together across distinct edges. Keep
                // the last clear pose until that crossing has opened up.
                Point direction = forward(c.yaw);
                // Do not let a shifting or turning car cut across the verge.
                if (!clearBody(c.point(), direction) || !onRoad(c.x, c.z, -.35f)) {
                    c.shift = c.target = 0;
                    c.rightLane = !c.rightLane;
                    place(c);
                    if (!clearBody(c.point(), direction) || !onRoad(c.x, c.z, -.35f)) {
                        c.edge = -1;
                        recycle = true;
                        continue;
                    }
                }
                bool conflict = sameLevel(c, player) && overlap(c.point(), direction, player);
                for (const auto &other : traffic) {
                    if (&other != &c && other.edge >= 0 && sameLevel(c, other) &&
                        overlap(c.point(), direction, other)) {
                        conflict = true;
                        break;
                    }
                }
                if (conflict) {
                    c = previous;
                    c.speed = 0;
                    c.braking = true;
                }
            }
        }
        if (recycle || recycleClock >= 1) {
            populate(295);
            recycleClock = 0;
        }
    }

    bool touches(Point p, float radius) const {
        if (blocked(p.x, p.y))
            return true;
        for (int i = 0; i < 8; ++i) {
            Point q = p + radius * forward(i * 45.f * rad);
            if (blocked(q.x, q.y))
                return true;
        }
        return false;
    }
    void integrate(float dt, float throttle, float steer, bool brake) {
        auto &p = player;
        p.steer += std::clamp(steer - p.steer, -5 * dt, 5 * dt);
        p.wheel = p.steer * .55f / (1 + fabsf(p.speed) / (brake ? 25 : 10));
        float turn = p.speed * tanf(p.wheel) / 2.7f * dt;
        float previousYaw = p.yaw;
        p.yaw += turn;
        float speed = p.speed * cos(turn) + p.lateral * sin(turn);
        p.lateral = (-p.speed * sin(turn) + p.lateral * cos(turn)) * expf(-(brake ? 1.5f : 12.f) * dt);
        float engine = std::min(10.f, 300.f / std::max(fabsf(speed), 1.f));
        speed += throttle * dt * (throttle > 0 ? (speed < 0 ? 14 : engine) : (speed > .5f ? 14 : 4));
        speed -= speed * fabsf(speed) * .0033f * dt;
        float drag = ((throttle == 0 ? 1.2f : 0) + (brake ? 7 : 0)) * dt;
        speed -= std::clamp(speed, -drag, drag);
        speed = std::clamp(speed, -7.f, 45.f);
        // Scrubbing the kerb bleeds speed progressively. Both ends must
        // remain over the mapped carriageway, with turning room at joins.
        if (!onRoad(p.x, p.z, -.92f)) {
            speed *= expf(-1.7f * dt);
            p.lateral *= expf(-6.f * dt);
        }
        Point f = forward(p.yaw), right = -left(f), v = f * speed + right * p.lateral;
        Point before = p.point(), to = before + dt * v;
        // Two overlapping discs cover the nose and tail of the longer
        // native model. Slide along the free axis after a glancing impact.
        auto hit = [&](Point q) {
            for (const auto &other : traffic)
                if (sameLevel(p, other) && overlap(q, f, other))
                    return true;
            if (!canDrive(q, f, p.onDeck))
                return true;
            return touches(q + f, 1.14f) || touches(q - f, 1.14f) || blocked(q.x, q.y);
        };
        if (!hit(to)) {
            p.x = to.x;
            p.z = to.y;
        } else if (!hit(Point{to.x, p.z})) {
            p.x = to.x;
            v.y *= -.3f;
        } else if (!hit(Point{p.x, to.y})) {
            p.z = to.y;
            v.x *= -.3f;
        } else {
            p.yaw = previousYaw;
            f = forward(p.yaw);
            right = -left(f);
            v *= -.3f;
        }
        if (!narrows(p.x, p.z))
            p.onDeck = false;
        else if (p.z < 192 || p.z > 545)
            p.onDeck = deckOffset(p.x, p.z) < 10.2f;
        p.speed = simd_dot(v, f);
        p.lateral = simd_dot(v, right);
        p.travel += simd_dot(p.point() - before, f);
        float gas = std::clamp(throttle * (p.speed < -.1f ? -1.f : 1.f), 0.f, 1.f);
        p.rpm += (engineSpeed(fabsf(p.speed), gas, p.gear) - p.rpm) * (1 - expf(-8.16f * dt));
    }

  public:
    void load() {
        @autoreleasepool {
            // portable/collision.py writes little-endian bytes. Read into typed
            // arrays separately, since the JSON length need not be aligned.
            auto file = gzopen("portable/drive.gz", "rb");
            if (!file)
                throw std::runtime_error("Cannot open portable/drive.gz");
            std::unique_ptr<gzFile_s, decltype(&gzclose)> stream(file, gzclose);
            auto read = [&](void *dst, size_t size) {
                if (gzread(file, dst, unsigned(size)) != int(size))
                    throw std::runtime_error("Incomplete drive data");
            };
            uint32_t n;
            read(&n, 4);
            if (!n || n > 8 * 1024 * 1024)
                throw std::runtime_error("Bad drive header");
            NSMutableData *data = [NSMutableData dataWithLength:n];
            read(data.mutableBytes, n);
            NSDictionary *h = [NSJSONSerialization JSONObjectWithData:data options:0 error:nil];
            if (![h isKindOfClass:NSDictionary.class])
                throw std::runtime_error("Bad drive JSON");
            grid.read(h[@"grid"]);
            levels.read(h[@"height"]);
            scale = [h[@"height"][@"scale"] floatValue];
            unsigned count = [h[@"mesh"] unsignedIntValue];
            if (scale <= 0 || count > 3000000 || !count || count % 3)
                throw std::runtime_error("Invalid road mesh");
            walls.resize((grid.cols * grid.rows + 7) / 8);
            read(walls.data(), walls.size());
            heights.resize(levels.cols * levels.rows);
            read(heights.data(), heights.size() * 2);
            mesh.resize(count);
            read(mesh.data(), count * sizeof(RoadVertex));
            // Consume the WebGL-only face mask to verify the whole gzip stream.
            uint8_t tail[4096];
            size_t mask = ([h[@"hidden"] unsignedLongLongValue] + 7) / 8;
            while (mask) {
                size_t chunk = std::min(mask, sizeof(tail));
                read(tail, chunk);
                mask -= chunk;
            }
            int status;
            int extra = gzread(file, tail, 1);
            gzerror(file, &status);
            if (extra != 0 || status != Z_OK)
                throw std::runtime_error("Invalid drive payload");
            // Portable headings use (sin h, +cos h). Preserve that vector
            // when switching the zero heading from south to north.
            parked.clear();
            for (NSArray *p in h[@"parked"]) {
                float h0 = [p[2] floatValue];
                parked.push_back({[p[0] floatValue], [p[1] floatValue], atan2f(sin(h0), -cos(h0))});
            }
            network(h[@"roads"]);
            indexRoads();
            packedSegments = segments.size() - (barrack::count - 1);
            indexGround();
            parkedTiles.clear();
            kerbside.clear();
            markings.clear();
            // Some samples in the portable centre lines span a wall in a
            // tunnel stub or narrow alley. Don't advertise unreachable links.
            for (auto &s : segments) {
                Car at;
                Point p = s.at(.5f * s.length);
                if (!roadSpot(p.x, p.y, atan2f(s.tangent.x, -s.tangent.y), at) ||
                    simd_distance(p, at.point()) > 10)
                    s.playable = false;
            }
            // The portable export infers parked cars from fragments. Reject
            // intrusions into the carriageway, footway, bridge or buildings.
            std::vector<Car> valid;
            for (const auto &car : parked) {
                Point p = car.point(), f = forward(car.yaw);
                if (narrows(p.x, p.y) && deckOffset(p.x, p.y) < 18)
                    continue;
                if (!clearBody(p, f))
                    continue;
                int aligned = 0;
                for (const auto &o : parked) {
                    if (simd_distance_squared(p, o.point()) < 144 &&
                        fabsf(simd_dot(f, forward(o.yaw))) > .95f)
                        aligned++;
                }
                if (aligned < 3)
                    continue;
                bool clear = true;
                for (float t : {-2.2f, 0.f, 2.2f}) {
                    Point q = p + t * f;
                    if (onRoad(q.x, q.y, 2.9f))
                        clear = false;
                }
                float cross = fabsf(terrain(p.x + f.y, p.y - f.x) - terrain(p.x - f.y, p.y + f.x));
                if (!clear || cross > .15f)
                    continue;
                for (const auto &other : valid)
                    if (overlap(p, f, other)) {
                        clear = false;
                        break;
                    }
                if (clear) {
                    valid.push_back(car);
                    valid.back().stationary = true;
                }
            }
            parked.swap(valid);
            streetParking();
            reset();
        }
    }
    // OSM land-cover categories from geo/streets.py, north up. Keep cars
    // entirely on a parking area or its internal access aisle.
    void filterParking(const uint8_t *cover) {
        if (!cover)
            return;
        auto suitable = [&](Point p) {
            int x = int((p.x - grid.x) * 8192 / (grid.cols * grid.res)),
                z = int((p.y - grid.z) * 8192 / (grid.rows * grid.res));
            if (x < 0 || z < 0 || x >= 8192 || z >= 8192)
                return false;
            int kind = cover[z * 8192 + x];
            return kind == 4 || kind == 8;
        };
        std::erase_if(parked, [&](const Car &car) {
            Point p = car.point(), f = forward(car.yaw);
            for (float offset : {-2.f, 0.f, 2.f}) {
                Point centre = p + f * offset;
                if (!suitable(centre) || !suitable(centre + left(f) * .85f) ||
                    !suitable(centre - left(f) * .85f))
                    return true;
            }
            return false;
        });
    }
    template <class Fn> void eachRoadSegment(Fn fn) const {
        for (const auto &s : segments) {
            if (!s.playable)
                continue;
            Point b = s.at(s.length);
            fn(s.a.x, s.a.y, b.x, b.y, 2 * roads[s.road].halfWidth);
        }
    }
    bool onRoad(float x, float z, float margin = 0) const {
        if (x >= 315 - margin && x <= 920 + margin) {
            float d = drive::lateral(x, z);
            if (barrack::apron(x, d, margin))
                return true;
            if ((d > -3.95f - margin && d < riversideKerb(x) + margin) || fabsf(d + 9.9f) < 3.95f + margin)
                return true;
        }
        Point p{x, z};
        auto contains = [&](const Segment &s) {
            float radius = roads[s.road].halfWidth + margin;
            return s.playable && radius > 0 && s.distance2(p) <= radius * radius;
        };
        if (margin > padding)
            return std::any_of(segments.begin(), segments.end(), contains);
        for (int id : nearby(p))
            if (contains(segments[id]))
                return true;
        return false;
    }
    bool canDrive(Point p, Point f, bool deck) const {
        if (!onRoad(p.x, p.y, .35f) || hitsKerbside(p, f))
            return false;
        for (float offset : {-1.15f, 1.15f}) {
            Point q = p + offset * f;
            if (narrows(q.x, q.y) && q.y > 192 && q.y < 545) {
                if (deck) {
                    if (deckOffset(q.x, q.y) > 10.f)
                        return false;
                } else {
                    bool open = false;
                    for (int id : nearby(q)) {
                        const auto &s = segments[id];
                        const auto &r = roads[s.road];
                        float reach = r.halfWidth + .35f;
                        if (s.playable && !r.deck && s.distance2(q) < reach * reach) {
                            open = true;
                            break;
                        }
                    }
                    if (!open)
                        return false;
                }
            } else if (!onRoad(q.x, q.y, .35f))
                return false;
        }
        return true;
    }
    bool onPavement(float x, float z) const {
        if (onRoad(x, z))
            return false;
        Point p{x, z};
        for (int id : nearby(p)) {
            const auto &s = segments[id];
            const auto &r = roads[s.road];
            if (r.speed < 22 && s.distance2(p) < (r.halfWidth + 2.4f) * (r.halfWidth + 2.4f))
                return true;
        }
        return false;
    }
    // Open the bespoke film kerbs where cross streets enter the corridor.
    void openJunctions(std::vector<float> &street) const {
        size_t out = 0;
        for (size_t i = 0; i + 96 <= street.size(); i += 96) {
            auto p = street.data() + i;
            Point centre{(p[0] + p[32]) * .5f, (p[2] + p[34]) * .5f};
            bool crossing = false;
            if (p[3] != 15) {
                for (int id : nearby(centre)) {
                    if (size_t(id) >= packedSegments)
                        continue; // Barrack Square has its own radiused returns.
                    const Segment &s = segments[id];
                    if (fabsf(s.tangent.y) < .6f)
                        continue;
                    float w = roads[s.road].halfWidth + 1.1f;
                    if (s.distance2(centre) < w * w) {
                        crossing = true;
                        break;
                    }
                }
            }
            if (crossing)
                continue;
            if (out != i)
                std::copy_n(p, 96, street.data() + out);
            out += 96;
        }
        street.resize(out);
    }
    bool blocked(float x, float z) const {
        float col = (x - grid.x) / grid.res, row = (z - grid.z) / grid.res;
        if (col < 0 || row < 0 || col >= grid.cols || row >= grid.rows)
            return true;
        int i = int(row) * grid.cols + int(col);
        return (walls[i >> 3] >> (7 - (i & 7))) & 1;
    }
    static bool riverside(float x, float z) {
        float d = drive::lateral(x, z);
        return x >= 315 && x <= 920 && d >= -14 && d <= riversideKerb(x) + .05f;
    }
    static float joinSurface(float x, float z, float height) {
        // Ramp from the level film set to the surveyed grade at its ends.
        if (x < 303 || x > 932)
            return height;
        float d = drive::lateral(x, z);
        float fade = std::max(std::max(315.f - x, x - 920.f) / 12.f,
                              std::max(-14.f - d, d - riversideKerb(x) - .05f) / 6.f);
        return drive::surface + (height - drive::surface) * smooth(fade);
    }
    float coarseHeight(float x, float z) const {
        float u = std::clamp((x - levels.x) / levels.res - .5f, 0.f, float(levels.cols - 1));
        float v = std::clamp((z - levels.z) / levels.res - .5f, 0.f, float(levels.rows - 1));
        int c = std::min(int(u), levels.cols - 2), r = std::min(int(v), levels.rows - 2);
        auto interpolate = [&](int i) { return heights[i] + (u - c) * (heights[i + 1] - heights[i]); };
        float a = interpolate(r * levels.cols + c), b = interpolate((r + 1) * levels.cols + c);
        float h = (a + (v - r) * (b - a)) / scale;
        return h;
    }
    float roadHeight(float x, float z, bool deck) const {
        if (!deck && general(x, z))
            return streets->ground.road(x, z);
        if (riverside(x, z))
            return drive::surface;
        float y = terrain(x, z);
        if (narrows(x, z)) {
            if (deck) {
                float blend = smooth((z - 166) / 22) * smooth((573 - z) / 22);
                y += (deckHeight(z) - y) * blend;
            }
        } else if (x > 2100) {
            // The east end of the grid includes smaller Swan bridge decks.
            y = std::max(y, coarseHeight(x, z));
        }
        return joinSurface(x, z, y + .085f);
    }
    // Outside the foreshore strip the general street layer sets every level.
    bool general(float x, float z) const {
        return streets && streets->ground.inside(x, z, 4) && !streets->corridor(x, z);
    }
    float height(float x, float z) const {
        return roadHeight(x, z, narrows(x, z) && deckOffset(x, z) < 11.5f);
    }
    float carHeight(const Car &car, float x, float z) const {
        if (car.stationary && general(x, z))
            return streets->ground.surface(x, z) + .012f;
        return car.stationary ? terrain(x, z) + .012f : roadHeight(x, z, car.onDeck);
    }

    // The aerial viaduct was built with deep skirts and cross-beams. Move
    // their low ends up where they would obstruct east-west traffic.
    void fitBridge(float *v, size_t vertexCount) const {
        for (size_t i = 0; i < vertexCount; i++, v += 16) {
            float z = v[2];
            if (v[3] != 0 || v[0] < -823 || v[0] > -697 || !((z >= 199 && z < 275) || (z > 494 && z < 542)))
                continue;
            bool trim = v[12] == .38f || v[12] == .56f || v[12] == .52f || v[12] == .70f;
            if (trim)
                v[1] = std::max(v[1], deckHeight(z) - .52f);
        }
    }

    // Reject positions that only fit the centre point: account for the
    // bonnet, tail and both sides when choosing a vehicle position.
    bool clearBody(Point p, Point f) const {
        if (hitsKerbside(p, f))
            return false;
        for (float t : {-2.35f, 0.f, 2.35f}) {
            Point a = p + t * f;
            for (float side : {-1.f, 0.f, 1.f}) {
                Point q = a + side * left(f);
                if (blocked(q.x, q.y))
                    return false;
            }
        }
        return true;
    }
    bool roadSpot(float x, float z, float yaw, Car &candidate) const {
        Point target{x, z};
        float best = 250.f;
        auto consider = [&](const Segment &s) {
            if (!s.playable || s.distance2(target) > (best + 14) * (best + 14))
                return;
            const auto &r = roads[s.road];
            float along = s.along(target);
            Point centre = s.at(along);
            Point f = s.tangent;
            if (!r.oneway && simd_dot(forward(yaw), f) < 0)
                f = -f;
            // Consider the legal lanes on this segment, with a small bias
            // for forward clearance and room to start away from a cut end.
            int lanes = r.lanes;
            for (int i = 0; i <= lanes; i++) {
                float lane = i == lanes ? 0 : r.halfTravel * (1 - (2 * i + 1.f) / lanes);
                if (!r.oneway && lane < 0)
                    continue;
                Point p = centre + left(f) * lane;
                float penalty = lane == 0 && lanes % 2 == 0 ? 3.f : 0.f;
                float score = simd_distance(p, target) + penalty;
                if (score >= best || !canDrive(p, f, r.deck) || !clearBody(p, f) || touches(p + f, 1.14f) ||
                    touches(p - f, 1.14f))
                    continue;
                for (float d : {5.f, 10.f, 16.f}) {
                    Point q = p + d * f;
                    if (blocked(q.x, q.y) || !onRoad(q.x, q.y, .4f))
                        score += 2;
                }
                if (score >= best)
                    continue;
                best = score;
                candidate = {p.x, p.y, atan2f(f.x, -f.y)};
                candidate.onDeck = r.deck;
            }
        };
        for (int id : nearby(target))
            consider(segments[id]);
        if (best > padding)
            for (const auto &s : segments)
                consider(s);
        return best < 250;
    }
    bool teleport(float x, float z, float yaw) {
        Car candidate;
        if (!roadSpot(x, z, yaw, candidate))
            return false;
        player = candidate;
        seedTraffic(true);
        return true;
    }

    void approachJetty() {
        // Park just inside the dedicated pocket, clear of the through traffic.
        constexpr float x = 403.f;
        player = {x, drive::center(x) + 5.5f * 1.073f, drive::heading(x) * rad};
        seedTraffic(true);
    }

    void startRiverside() {
        constexpr float x = 828.f;
        player = {x, drive::center(x) + 1.75f * 1.073f, drive::heading(x) * rad, 12.5f};
        seedTraffic(false, true);
    }

    void reset() {
        player = {800.f, drive::center(800) + 1.75f * 1.073f, drive::heading(800) * rad};
        seedTraffic();
    }
    void step(float dt, float throttle, float steer, bool handbrake) {
        if (dt <= 0)
            return;
        int n = std::max(1, int(ceilf(dt * 120)));
        for (int i = 0; i < n; i++) {
            integrate(dt / n, std::clamp(throttle, -1.f, 1.f), std::clamp(steer, -1.f, 1.f), handbrake);
            if (i % 4 == 3 || i + 1 == n)
                trafficStep(dt / n * (1 + i % 4));
        }
    }

    std::vector<float> roadMesh() const {
        // road_mesh.py stores one asphalt quad per centreline segment, followed
        // by junction fans and lane paint. Reuse the shared mitres exactly and
        // replace the WebGL kerb underlay with raised footways.
        auto asphalt = std::find_if(mesh.begin(), mesh.end(), [](RoadVertex v) { return v.rgba[0] == 54; });
        if (size_t(mesh.end() - asphalt) < packedSegments * 6)
            throw std::runtime_error("Missing drive asphalt");
        std::vector<float> verts;
        verts.reserve(segments.size() * 60 * 16);
        V road{.237f, .246f, .254f}, concrete{.65f, .64f, .60f}, stone{.56f, .535f, .49f},
            edge{.41f, .40f, .39f};
        auto flat = [](RoadVertex v) -> Point { return {v.x, v.z}; };
        auto triangle = [&](V a, V b, V c, int kind, V color, const Segment &s) {
            V n = simd_cross(b - a, c - a);
            if (simd_length_squared(n) < 1e-10f)
                return;
            n = simd_normalize(n);
            if (n.y < 0)
                n = -n;
            const Road &r = roads[s.road];
            float w = r.halfWidth;
            // A negative pitch puts tyre wear on the centre lane of an odd-lane road.
            float lane = (r.lanes % 2 ? -2.f : 2.f) * r.halfTravel / r.lanes;
            for (V p : {a, b, c}) {
                Point d = Point{p.x, p.z} - s.a;
                float u = simd_dot(d, left(s.tangent)), v = s.start + simd_dot(d, s.tangent);
                verts.insert(verts.end(), {p.x, p.y, p.z, float(kind), n.x, n.y, n.z, w, u, v, 0, 0, color.x,
                                           color.y, color.z, lane});
            }
        };
        auto quad = [&](V a, V b, V c, V d, int kind, V color, const Segment &s) {
            triangle(a, b, c, kind, color, s);
            triangle(a, c, d, kind, color, s);
        };
        auto project = [&](Point p, const Segment &s, float lift = 0.f) -> V {
            float y = roadHeight(p.x, p.y, roads[s.road].deck) + lift;
            // A short lap under the film surface avoids cracks at its ends.
            if (riverside(p.x, p.y))
                y = drive::surface - .027f;
            return {p.x, y, p.y};
        };
        auto inside = [](Point p) { return riverside(p.x, p.y); };
        for (size_t i = 0; i < packedSegments; i++) {
            const Segment &s = segments[i];
            if (!s.playable)
                continue;
            const Road &r = roads[s.road];
            auto q = asphalt + i * 6;
            Point a = flat(q[0]), b = flat(q[1]), c = flat(q[2]), d = flat(q[5]);
            if (inside(a) && inside(b) && inside(c) && inside(d))
                continue;
            int pieces = (r.deck || r.halfWidth > 6 || simd_length_squared(c - b) > 144.f) ? 2 : 1;
            int bands = r.halfWidth > 5 ? 4 : 2;
            float mid = (project(a, s).y + project(b, s).y + project(c, s).y + project(d, s).y) * .25f;
            if (fabsf(project((a + b + c + d) * .25f, s).y - mid) > .025f ||
                (a.x > 914 && a.x < 940 && fabsf(drive::lateral(a.x, a.y)) < 25)) {
                pieces = 4;
                bands = 4;
            }
            auto at = [&](float t, float side) {
                return (a + (d - a) * t) * (1 - side) + (b + (c - b) * t) * side;
            };
            for (int k = 0; k < pieces; k++) {
                float lo = float(k) / pieces, hi = float(k + 1) / pieces;
                for (int j = 0; j < bands; j++) {
                    float l = float(j) / bands, h = float(j + 1) / bands;
                    quad(project(at(lo, l), s), project(at(lo, h), s), project(at(hi, h), s),
                         project(at(hi, l), s), 17, road, s);
                }
            }
            // These verges follow the dashcam's grass shoulders and
            // shared paths. A second raised pavement would cut through them.
            bool langley =
                (r.a == 2812 && r.b == 511) || (r.a == 1242 && r.b == 2812) || (r.a == 2495 && r.b == 2759);
            bool birdiya =
                (r.a == 1702 && r.b == 1992) || (r.a == 1992 && r.b == 1993) ||
                (r.a == 1993 && r.b == 2601) || (r.a == 2601 && r.b == 91) || (r.a == 91 && r.b == 92) ||
                (r.a == 92 && r.b == 2803) || (r.a == 2803 && r.b == 2605) || (r.a == 2605 && r.b == 2606) ||
                (r.a == 89 && r.b < 0) || (r.a == 2726 && r.b == 2727) || (r.a == 2727 && r.b == 2803);
            if (r.speed >= 22 || r.deck || narrows(s.a.x, s.a.y) || langley || birdiya)
                continue;
            // Test each side separately. Group clear spans so junction gaps
            // and driveway crossings don't incur one quad per metre.
            for (int sign : {-1, 1}) {
                auto along = [&](float t, float extra) {
                    return at(t, .5f + .5f * sign * (1 + extra / r.halfWidth));
                };
                // The divider in Barrack Street ends in a rounded signal
                // island. A generic path here would cut across its nose.
                if (r.a == 1780 && r.b == 1781 && along(.5f, 0).x < s.at(.5f * s.length).x)
                    continue;
                auto clear = [&](float t) {
                    Point a = along(t, .25f), b = along(t, 2.28f);
                    for (float offset : {0.f, 1.2f, 2.35f}) {
                        Point q = along(t, offset);
                        if (onRoad(q.x, q.y, -.025f))
                            return false;
                    }
                    if (inside(a) || inside(b) || blocked(a.x, a.y) || blocked(b.x, b.y))
                        return false;
                    if (a.x > 315 && a.x < 921 && drive::lateral(a.x, a.y) > -16.3f &&
                        drive::lateral(a.x, a.y) < riversideKerb(a.x) + 2.45f)
                        return false;
                    return !onRoad(a.x, a.y, .05f) && !onRoad(b.x, b.y, .18f);
                };
                auto path = [&](float lo, float hi) {
                    auto v = [&](float t, float offset, float lift) {
                        return project(along(t, offset), s, lift);
                    };
                    auto strip = [&](float e0, float h0, float e1, float h1, int kind, V paint) {
                        quad(v(lo, e0, h0), v(lo, e1, h1), v(hi, e1, h1), v(hi, e0, h0), kind, paint, s);
                    };
                    strip(0, -.075f, .03f, .105f, 16, edge);
                    strip(.03f, .105f, .235f, .126f, 16, concrete);
                    strip(.235f, .126f, 2.32f, .155f, 23, stone);
                    strip(2.32f, .155f, 2.35f, -.16f, 16, edge);
                    for (float t : {lo, hi}) {
                        if (t == 0 || t == 1)
                            continue;
                        quad(v(t, 0, -.1f), v(t, 0, .11f), v(t, 2.32f, .155f), v(t, 2.32f, -.1f), 16, edge,
                             s);
                    }
                };
                int count = std::max(1, int(ceilf(s.length))), start = -1;
                bool first = clear(0);
                for (int j = 0; j <= count; j++) {
                    bool next = j < count && clear(float(j + 1) / count);
                    if (first && next && clear((j + .5f) / count)) {
                        if (start < 0)
                            start = j;
                    } else if (start >= 0) {
                        path(float(start) / count, float(j) / count);
                        start = -1;
                    }
                    first = next;
                }
            }
        }
        // Short white end and corner bars follow the surveyed parking angle.
        for (auto &bay : markings) {
            const auto &s = segments[bay.segment];
            Point f = bay.direction, side = left(f);
            auto mark = [&](Point p, Point a, Point b) {
                auto v = [&](Point q) { return project(q, s, .024f); };
                quad(v(p - a - b), v(p - a + b), v(p + a + b), v(p + a - b), 12, V{.69f, .685f, .63f}, s);
            };
            for (float end : {-1.f, 1.f}) {
                Point edge = bay.centre + f * (end * bay.length * .5f);
                mark(edge, f * .044f, side * (.5f * bay.width));
                for (float sign : {-1.f, 1.f})
                    mark(edge + side * (.5f * bay.width * sign) - f * (.24f * end), f * .24f, side * .044f);
            }
        }
        // Fan triangles share the elevation of the adjoining carriageway.
        // For paint, prefer the local segment aligned with its long side.
        for (auto t = asphalt + packedSegments * 6; t < mesh.end(); t += 3) {
            Point a = flat(t[0]), b = flat(t[1]), c = flat(t[2]), centre = (a + b + c) / 3.f;
            bool paint = t->rgba[0] == 228;
            if ((inside(a) && inside(b) && inside(c)) || (paint && inside(centre)))
                continue;
            Point dir = b - a;
            if (simd_length_squared(c - a) > simd_length_squared(dir))
                dir = c - a;
            if (simd_length_squared(dir) < 1.e-10f)
                continue;
            dir = simd_normalize(dir);
            int owner = -1;
            float best = 1e8f;
            for (int id : nearby(centre)) {
                const auto &s = segments[id];
                float score = s.distance2(centre);
                if (paint)
                    score += 90 * (1 - fabsf(simd_dot(dir, s.tangent)));
                if (score < best) {
                    best = score;
                    owner = id;
                }
            }
            if (owner < 0 || !segments[owner].playable)
                continue;
            const auto &s = segments[owner];
            float lift = paint ? .022f : -.006f;
            triangle(project(a, s, lift), project(b, s, lift), project(c, s, lift), paint ? 12 : 17,
                     paint ? V{.845f, .84f, .78f} : road, s);
        }
        return verts;
    }
};
} // namespace motor
