#pragma once
#include "street_traffic.hpp"
#include <set>
#include <map>

namespace street {
// Transperth's published timetable, run in real time. Buses join the traffic where the timetable says
// they should be, keep to their route and stops, and wait for time when they are early.
// The timetable data is available free of charge from www.transperth.wa.gov.au.
class Transit {
  public:
    enum Mode { Bus, Train, Ferry };
    struct Path { int mode, leg, legs, line, points; };
    struct Pattern { int path, first, count; };
    struct Trip { int pattern, profile, start, service, head, mode; };
    struct Stop { P at; std::string name; int link = -1; float s = 0, side = 0; V kerb{0, 0, 0}; P dir{0, 1}; float over = -1; }; // over: from the lane to the kerb, for a bus
    struct Run { // a bus on the street
        int trip = -1, agent = 0, next = 0;
        size_t leg = 0;
        double day = 0;
        float door = 0, dwell = 0, before = 0;
        bool open = false, done = false, served = false; // served: people have been told the doors are open
        float busy = 0; // people are still getting on or off, for this many seconds at least
    };
    struct Call { std::string number, head; double when; int trip; };

    std::vector<Path> paths;
    std::vector<int> legs;
    std::vector<P> line;
    std::vector<Pattern> patterns;
    std::vector<std::pair<int, float>> calls; // stop, metres along the path
    std::vector<int> times, timesAt, spans;
    std::vector<Trip> trips;
    std::vector<std::string> numbers, heads;
    std::vector<int> colours;
    std::vector<Stop> stops;
    std::map<int, Run> runs;       // by agent id
    int ridden = 0;                // agent id of the bus that carries the player
    int empty = 0;                 // what the boards of a bus without a route say
    double now = 0;                // Unix time on the street clock
    int services = 0, days = 0, day = -1, secondOfDay = 0, longest = 0;
    bool stale = false;            // the date is past the end of the timetable

    Transit(const Pack &p, Traffic &t) : traffic(t), net(t.net) {
        auto a = p.get<int32_t>("path"), b = p.get<int32_t>("pattern"), c = p.get<int32_t>("trip"), g = p.get<int32_t>("leg"), h = p.get<int32_t>("begin");
        auto q = p.get<int32_t>("profile"), r = p.get<int32_t>("profat"), s = p.get<int32_t>("span"), u = p.get<int32_t>("paint");
        auto l = p.get<float>("line"), k = p.get<float>("stop"), w = p.get<float>("stopplace");
        auto m = p.get<uint8_t>("runs");
        for (size_t i = 0; i < a.rows; ++i) paths.push_back({a[i][0], a[i][1], a[i][2], a[i][3], a[i][4]});
        legs.assign(g.data, g.data + g.size());
        for (size_t i = 0; i < l.rows; ++i) line.push_back(P{l[i][0], l[i][1]});
        for (size_t i = 0; i < b.rows; ++i) patterns.push_back({b[i][0], b[i][1], b[i][2]});
        for (size_t i = 0; i < k.rows; ++i) calls.push_back({int(k[i][0]), k[i][1]});
        times.assign(q.data, q.data + q.size());
        timesAt.assign(r.data, r.data + r.size());
        spans.assign(s.data, s.data + s.size());
        for (size_t i = 0; i < c.rows; ++i) { trips.push_back({c[i][0], c[i][1], c[i][2], c[i][3], c[i][4], c[i][5]}); longest = std::max(longest, spans[size_t(c[i][1])]); }
        colours.assign(u.data, u.data + u.size());
        for (size_t i = 0; i + 1 < p.get<int32_t>("numberat").rows; ++i) { numbers.push_back(p.text("number", "numberat", i)); heads.push_back(p.text("head", "headat", i)); }
        empty = int(numbers.size());
        numbers.push_back("Not in service"); heads.push_back("");
        for (size_t i = 0; i < w.rows; ++i) { Stop o; o.at = P{w[i][0], w[i][1]}; o.name = p.text("stopname", "stopnameat", i); stops.push_back(o); }
        active.assign(m.data, m.data + m.size());
        services = int(m.rows); days = int(m.columns);
        // Days since 1970 of the first service day.
        first = civil(h.data[0], h.data[1], h.data[2]);
        locate();
        traffic.choose = [this](Agent &a, int on, int lane) { return choose(a, on, lane); };
        traffic.hold = [this](Agent &a, float dt) { return hold(a, dt); };
        traffic.keepTo = [this](Agent &a) { return lane(a); };
        traffic.drawIn = [this](const Agent &a) { return over(a); };
    }
    // Stay on real days: beyond the published range, use the same weekday in its last full week.
    void setClock(double unix) {
        now = unix;
        double local = unix + 8 * 3600;
        int d = int(floor(local / 86400));
        secondOfDay = int(local - double(d) * 86400);
        day = d - first;
        stale = day >= days || day < 0;
        if (day >= days) day = days - 7 + (day - days) % 7;
        else if (day < 0) day = ((day % 7) + 7) % 7;
    }
    bool runsOn(int service, int d) const { return d >= 0 && d < days && active[size_t(service) * days + d]; }
    // Trips under way at this moment. fn(trip, seconds since it entered the map, start of its service day).
    template <class Fn> void underWay(Fn fn, int margin = 0) const {
        for (int back : {0, 1}) { // trips after midnight belong to the day before
            int t = secondOfDay + back * 86400;
            auto lo = std::lower_bound(trips.begin(), trips.end(), t - longest - margin, [](const Trip &a, int v) { return a.start < v; });
            for (auto it = lo; it != trips.end() && it->start <= t + margin; ++it)
                if (t <= it->start + spans[size_t(it->profile)] && runsOn(it->service, day - back)) fn(int(it - trips.begin()), t - it->start, now - t);
        }
    }
    void update(float dt) {
        // After its last stop a bus drives on with the traffic, out of service. Those far out of view are taken off the road.
        std::set<int> live, gone;
        for (auto &a : traffic.agents) if (a->trip >= 0) {
            auto it = runs.find(a->id);
            float d = simd_distance(P{a->body.p.x, a->body.p.z}, traffic.viewer);
            if (it != runs.end() && it->second.done && !it->second.open && it->second.door <= 0 && a->id != ridden) { finished[it->second.trip] = now; a->trip = a->next = a->later = -1; continue; }
            if (it == runs.end() || d > traffic.reach + 170) gone.insert(a->id);
            else live.insert(a->id);
        }
        if (!gone.empty()) std::erase_if(traffic.agents, [&](const auto &a) { return gone.count(a->id) > 0; });
        std::erase_if(runs, [&](const auto &r) { return !live.count(r.first); });
        for (auto &a : traffic.agents) if (a->trip >= 0) doors(runs[a->id], dt);
        if ((since += dt) < .8f) return;
        since = 0;
        std::set<int> busy;
        for (auto &r : runs) busy.insert(r.second.trip);
        std::erase_if(finished, [&](const auto &f) { return now - f.second > 1800; });
        underWay([&](int trip, int elapsed, double) {
            const Trip &t = trips[size_t(trip)];
            const Path &p = paths[size_t(patterns[size_t(t.pattern)].path)];
            if (p.mode != Bus || busy.count(trip) || finished.count(trip)) return;
            float along = where(trip, float(elapsed));
            size_t leg;
            float s;
            if (!place(p, along, leg, s)) return;
            const auto &l = net.links[size_t(legs[size_t(p.leg) + leg])];
            auto pose = net.lane(l, s, 0);
            P at{pose.at.x, pose.at.z};
            float d = simd_distance(at, traffic.viewer);
            if (d > traffic.reach + 90) return;
            // Slip in behind a corner when possible; at the start everything may appear at once.
            if (!warm && d < traffic.reach * .8f && traffic.sees(at)) return;
            enter(trip, leg, s, along);
        });
        warm = false;
    }
    void restart() { warm = true; finished.clear(); since = 9; }
    // Metres along the path after some seconds on the map.
    float where(int trip, float elapsed) const {
        const Trip &t = trips[size_t(trip)];
        const Pattern &p = patterns[size_t(t.pattern)];
        const int *v = &times[size_t(timesAt[size_t(t.profile)])];
        float total = length(paths[size_t(p.path)]), s0 = 0, t0 = 0;
        for (int i = 0; i < p.count; ++i) {
            float s = calls[size_t(p.first + i)].second, in = float(v[i * 2]), out = float(v[i * 2 + 1]);
            if (elapsed < in) return s0 + (s - s0) * std::clamp((elapsed - t0) / std::max(1.f, in - t0), 0.f, 1.f);
            if (elapsed <= out) return s;
            s0 = s; t0 = out;
        }
        float end = float(spans[size_t(t.profile)]);
        return s0 + (total - s0) * std::clamp((elapsed - t0) / std::max(1.f, end - t0), 0.f, 1.f);
    }
    float length(const Path &p) const {
        if (p.mode == Bus) { float s = 0; for (int i = 0; i < p.legs; ++i) s += net.links[size_t(legs[size_t(p.leg + i)])].length; return s; }
        float s = 0;
        for (int i = 1; i < p.points; ++i) s += simd_distance(line[size_t(p.line + i)], line[size_t(p.line + i - 1)]);
        return s;
    }
    // Where a bus should be on the ground after some seconds.
    bool locate(int trip, float elapsed, V &at) const {
        const Path &p = paths[size_t(patterns[size_t(trips[size_t(trip)].pattern)].path)];
        size_t leg;
        float s;
        if (!place(p, where(trip, elapsed), leg, s)) return false;
        const auto &l = net.links[size_t(legs[size_t(p.leg) + leg])];
        at = net.lane(l, s, 0).at;
        return true;
    }
    // The next departures from a stop, for the sign and the HUD.
    std::vector<Call> departures(int stop, int most, int within = 3600) const {
        std::vector<Call> out;
        auto lo = std::lower_bound(trips.begin(), trips.end(), secondOfDay - longest, [](const Trip &a, int v) { return a.start < v; });
        for (auto it = lo; it != trips.end() && it->start <= secondOfDay + within; ++it) {
            const Pattern &p = patterns[size_t(it->pattern)];
            if (it->mode != Bus) continue;
            for (int i = 0; i < p.count; ++i) {
                if (calls[size_t(p.first + i)].first != stop) continue;
                int t = it->start + times[size_t(timesAt[size_t(it->profile)] + i * 2 + 1)];
                if (t >= secondOfDay && t < secondOfDay + within && runsOn(it->service, day)) out.push_back({numbers[size_t(it->head)], heads[size_t(it->head)], now - secondOfDay + t, int(it - trips.begin())});
                break;
            }
        }
        std::sort(out.begin(), out.end(), [](const Call &a, const Call &b) { return a.when < b.when; });
        if (int(out.size()) > most) out.resize(size_t(most));
        return out;
    }
    Run *runOf(int agent) { auto it = runs.find(agent); return it == runs.end() ? nullptr : &it->second; }
    const Run *runOf(int agent) const { auto it = runs.find(agent); return it == runs.end() ? nullptr : &it->second; }
    int nextStop(const Run &r) const { const Pattern &p = patterns[size_t(trips[size_t(r.trip)].pattern)]; return r.next < p.count ? calls[size_t(p.first + r.next)].first : -1; }
    // At the end of its route, and not just at the last stop on the map.
    bool last(const Run &r) const {
        const Pattern &p = patterns[size_t(trips[size_t(r.trip)].pattern)];
        return r.next + 1 == p.count && length(pathOf(r)) - calls[size_t(p.first + r.next)].second < 60;
    }
    // Seconds behind the timetable at the next stop; negative is early.
    double late(const Run &r) const {
        const Trip &t = trips[size_t(r.trip)];
        const Pattern &p = patterns[size_t(t.pattern)];
        if (r.next >= p.count) return 0;
        return now - (r.day + t.start + times[size_t(timesAt[size_t(t.profile)] + r.next * 2 + 1)]);
    }
    // Pose of a train or ferry on its own line.
    bool onLine(int trip, float along, V &at, P &dir) const {
        const Path &p = paths[size_t(patterns[size_t(trips[size_t(trip)].pattern)].path)];
        for (int i = 1; i < p.points; ++i) {
            P a = line[size_t(p.line + i - 1)], b = line[size_t(p.line + i)];
            float l = simd_distance(a, b);
            if (along <= l || i + 1 == p.points) { float u = std::clamp(along / std::max(l, .01f), 0.f, 1.f); P q = a + (b - a) * u; at = V{q.x, 0, q.y}; dir = simd_normalize(b - a + P{1e-6f, 0}); return true; }
            along -= l;
        }
        return false;
    }

  private:
    Traffic &traffic;
    Network &net;
    std::vector<uint8_t> active;
    std::map<int, double> finished; // trips already driven to their end
    int first = 0;
    float since = 9;
    bool warm = true;

    static int civil(int y, int m, int d) { // days since 1970 (Howard Hinnant's algorithm)
        y -= m <= 2;
        int era = (y >= 0 ? y : y - 399) / 400;
        unsigned yoe = unsigned(y - era * 400), doy = unsigned((153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1), doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
        return era * 146097 + int(doe) - 719468;
    }
    bool place(const Path &p, float along, size_t &leg, float &s) const {
        for (int i = 0; i < p.legs; ++i) {
            float l = net.links[size_t(legs[size_t(p.leg + i)])].length;
            if (along <= l) { leg = size_t(i); s = along; return true; }
            along -= l;
        }
        return false;
    }
    // Put every stop on the kerb of the street its buses use.
    void locate() {
        for (auto &t : patterns) {
            const Path &p = paths[size_t(t.path)];
            if (p.mode != Bus) continue;
            for (int i = 0; i < t.count; ++i) {
                auto &c = calls[size_t(t.first + i)];
                Stop &o = stops[size_t(c.first)];
                size_t leg;
                float s;
                if (o.link >= 0 || !place(p, c.second, leg, s)) continue;
                o.link = legs[size_t(p.leg) + leg];
                o.s = s;
                const auto &l = net.links[size_t(o.link)];
                o.side = net.laneOffset(l, 0) + l.lane / 2 + .35f;
                auto pose = net.on(l, s, o.side);
                o.kerb = pose.at;
                o.dir = pose.dir;
            }
        }
    }
    void enter(int trip, size_t leg, float s, float along) {
        const Trip &t = trips[size_t(trip)];
        const Pattern &p = patterns[size_t(t.pattern)];
        const Path &path = paths[size_t(p.path)];
        int link = legs[size_t(path.leg) + leg];
        const auto &l = net.links[size_t(link)];
        // Longer vehicles run the busiest trunk routes.
        const std::string &no = numbers[size_t(t.head)];
        int type = no == "950" || no == "960" || no == "910" || (no.size() == 3 && no[0] == '9' && trip % 3 == 0) ? Bendy : BusClass;
        s = std::clamp(s, l.from, std::max(l.from, l.stop - 9));
        auto pose = net.lane(l, s, 0);
        if (!traffic.room(P{pose.at.x, pose.at.z}, pose.dir, type == Bendy ? 9.2f : fleet()[size_t(type)].length / 2)) return; // wait for the space
        Agent *a = traffic.add(type, link, 0, s);
        a->trip = trip;
        a->leg = leg;
        a->v = std::min(6.f, l.limit / 3.6f * .5f);
        a->paint = colours[size_t(t.head)];
        traffic.settleIn(*a);
        Run r;
        r.trip = trip; r.agent = a->id; r.leg = leg;
        r.day = now - secondOfDay;
        if (t.start > secondOfDay + 43200) r.day -= 86400;
        while (r.next < p.count && calls[size_t(p.first + r.next)].second < along - 3) ++r.next;
        // Distance of the bus's own link along the path.
        r.before = 0;
        for (size_t i = 0; i < leg; ++i) r.before += net.links[size_t(legs[size_t(path.leg) + i])].length;
        runs[a->id] = r;
    }
    const Path &pathOf(const Run &r) const { return paths[size_t(patterns[size_t(trips[size_t(r.trip)].pattern)].path)]; }
    // Keep the run's place in its list of links up to date.
    void follow(Agent &a, Run &r) {
        const Path &p = pathOf(r);
        while (r.leg < a.leg && r.leg + 1 < size_t(p.legs)) { r.before += net.links[size_t(legs[size_t(p.leg) + r.leg])].length; ++r.leg; }
        a.leg = r.leg;
    }
    // The movement at the end of the street some legs on that keeps a bus on its route.
    int choose(Agent &a, int on, int lane) {
        Run *r = runOf(a.id);
        if (!r) return -1;
        follow(a, *r);
        const Path &p = pathOf(*r);
        const size_t leg = r->leg + size_t(on);
        if (leg + 1 >= size_t(p.legs)) { r->done |= on == 0 && r->next >= patterns[size_t(trips[size_t(r->trip)].pattern)].count; return -1; }
        const auto &l = net.links[size_t(legs[size_t(p.leg) + leg])];
        int to = legs[size_t(p.leg) + leg + 1], best = -1;
        float score = 1e9f, after = r->before + l.length;
        for (size_t i = r->leg; i < leg; ++i) after += net.links[size_t(legs[size_t(p.leg) + i])].length;
        bool stopNext = false;
        int i = r->next;
        const Pattern &q = patterns[size_t(trips[size_t(r->trip)].pattern)];
        if (i < q.count) { float s = calls[size_t(q.first + i)].second; stopNext = s > after - 5 && s < after + net.links[size_t(to)].length + 40; }
        for (int t : l.out) {
            const auto &m = net.turns[size_t(t)];
            if (m.to != to) continue;
            float c = fabsf(float(m.la - lane)) * 1.5f + (stopNext ? m.lb * 2.f : 0);
            if (c < score) { score = c; best = t; }
        }
        if (best < 0) r->done |= on == 0;
        return best;
    }
    // Distance to where the front of the bus should wait, or a large number.
    float hold(Agent &a, float) {
        Run *r = runOf(a.id);
        if (!r) return 1e4f;
        follow(a, *r);
        const Pattern &p = patterns[size_t(trips[size_t(r->trip)].pattern)];
        if (!r->open && r->door > 0) return .02f; // the doors are closing
        if (r->next >= p.count) { // off the map: a passenger who is still on board gets out where the street ends
            if (r->done && r->agent == ridden && a.turn < 0 && a.v < .2f && net.links[size_t(a.link)].end - a.s < a.machine().length) r->open = true;
            return r->open ? .02f : 1e4f;
        }
        const float nose = a.machine().length / 2;
        float s = calls[size_t(p.first + r->next)].second - r->before, from = a.s; // the stop, and the bus, along the same street
        int k = a.turn >= 0 ? a.turn : a.next;
        const auto *l = &net.links[size_t(a.link)];
        if (a.turn >= 0 || (s > l->length && k >= 0)) { // it is round the corner
            const auto &t = net.turns[size_t(k)];
            s -= l->length;
            from = t.into - t.length - (a.turn >= 0 ? -a.s : t.leave - a.s);
            l = &net.links[size_t(t.to)];
        }
        // Every stop is clear of the junctions at either end.
        if (s <= l->length) s = std::clamp(s, std::min(l->from + nose + 2, l->stop - .6f), l->stop - .6f);
        float d = s - from - nose + 1.0f;
        if (d < -9) { ++r->next; return 1e4f; } // missed it
        if (d > 90) return 1e4f;
        if (r->open || (a.v < .25f && d < 3.2f)) { // drivers leave a little space at a standstill
            r->open = true;
            return std::max(.02f, std::min(d, .3f));
        }
        return std::max(.05f, d);
    }
    // Buses pull over until their side is a hand's breadth from the kerb.
    float over(const Agent &a) {
        const Run *r = runOf(a.id);
        const int stop = r ? nextStop(*r) : -1;
        if (stop < 0 || stops[size_t(stop)].link != a.link || a.lane != 0) return 0;
        Stop &o = stops[size_t(stop)];
        const float d = o.s - a.s;
        if (d > 32 || d < -8 || (!r->open && r->door > 0)) return 0;
        if (o.over < 0) {
            const auto &l = net.links[size_t(o.link)];
            const float middle = net.laneOffset(l, 0);
            float kerb = 1e9f;
            for (float back : {0.f, 3.f, 6.f, 9.f, 12.f}) kerb = std::min(kerb, traffic.kerbAt(l, std::max(0.f, o.s - back), middle + 1, 3.2f));
            o.over = kerb > 1e8f ? 0 : std::clamp(kerb - middle - a.machine().width / 2 - .16f, 0.f, 1.5f);
        }
        return o.over;
    }
    int lane(const Agent &a) const {
        auto it = runs.find(a.id);
        if (it == runs.end()) return -1;
        const Run &r = it->second;
        const Pattern &p = patterns[size_t(trips[size_t(r.trip)].pattern)];
        if (r.next >= p.count) return -1;
        float d = calls[size_t(p.first + r.next)].second - r.before - a.s;
        const auto &l = net.links[size_t(a.link)];
        return d > -4 && a.s + d < l.length + 1 && d < 140 ? 0 : -1;
    }
    void doors(Run &r, float dt) {
        const Trip &t = trips[size_t(r.trip)];
        const Pattern &p = patterns[size_t(t.pattern)];
        if (r.open) {
            r.dwell += dt;
            r.door = std::min(1.f, r.door + dt / 1.1f);
            r.busy = std::max(0.f, r.busy - dt);
            // Leave on time, but not before everybody is on board. Nobody holds up a bus for ever.
            double behind = late(r);
            float least = 7 + float(mix32(uint32_t(r.trip * 31 + r.next)) % 8);
            if (r.dwell > least && (r.busy <= 0 || r.dwell > 80) && (behind > -2 || r.dwell > 150)) {
                r.done |= last(r);
                if (r.done && r.agent == ridden) return; // everybody has to get off here
                r.open = r.served = false;
                r.dwell = r.busy = 0;
                ++r.next;
            }
        } else r.door = std::max(0.f, r.door - dt / 1.1f);
    }
};
} // namespace street
