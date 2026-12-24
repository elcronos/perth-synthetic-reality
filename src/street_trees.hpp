#pragma once
#include "street_network.hpp"
#include "street_floor.hpp"
#include "street_ways.hpp"
#include <array>
#include <unordered_map>

namespace street {
// One tree to draw, in the shader's order.
struct Tree {
    simd_float4 at;   // foot, and size over the model's own height
    simd_float4 look; // turn, tone, fade between levels of detail, and model with its season
};

// The trees of the region: the City's survey by species, the map's, and the ones that verges,
// gardens and bushland need where nobody has counted them.
class Grove {
  public:
    enum Kind { Plane, LemonGum, RoughGum, Jacaranda, BrushBox, Fig, Paperbark, Peppermint, Sheoak, Banksia, Shrub, GrassTree, Kinds };
    enum { Leafy = 55, Bark = 63 };
    static constexpr int variants = 2, levels = 4; // every spray, clumps, a few big clumps, a picture
    struct Model { Mesh mesh[levels], shade; float high = 10, half = 6, trunk = .2f; }; // shade: a plain crown for far shadows
    std::vector<Model> models;
    std::vector<Tree> trees;
    int firstPicture = 0, firstClump = 0; // layers of the leaf atlas after the sprays
    size_t counted = 0;

    explicit Grove(const Pack &pack) {
        auto m = pack.get<int32_t>("model");
        auto card = pack.get<int16_t>("card"), far = pack.get<int16_t>("far"), limb = pack.get<int16_t>("limb"), thin = pack.get<int16_t>("farlimb");
        firstPicture = pack.get<int32_t>("atlas")[0][0];
        firstClump = pack.get<int32_t>("atlas")[0][3];
        for (size_t i = 0; i < m.rows; ++i) {
            const int32_t *r = m[i];
            Model q;
            q.high = r[10] / 100.f;
            q.half = r[11] / 100.f;
            cards(q.mesh[0], card, r[2], r[3], r[0], q.high);
            wood(q.mesh[0], limb, r[6], r[7], r[1], false);
            cards(q.mesh[1], far, r[4], r[5], firstClump + r[0], q.high);
            wood(q.mesh[1], thin, r[8], r[9], r[1], true);
            q.trunk = r[7] ? limb[size_t(r[6])][6] / 2000.f : .1f;
            cards(q.mesh[2], far, r[4], r[5], firstClump + r[0], q.high, 4, 1.72f);
            wood(q.mesh[2], thin, r[8], r[9], r[1], true, q.trunk * .42f);
            picture(q.mesh[3], r[0], int(i) % variants, q.high, q.half);
            crown(q.shade, q.mesh[1]);
            models.push_back(std::move(q));
        }
    }
    void add(V foot, float height, int kind, uint32_t seed) {
        Dice d(seed);
        int model = kind * variants + int(seed >> 7) % variants;
        // Jacarandas flower from late October; by Christmas a few still do.
        bool bloom = kind == Jacaranda && d() < bloomShare;
        trees.push_back({simd_float4{foot.x, foot.y, foot.z, height / models[size_t(model)].high}, simd_float4{d() * 2 * pi, .84f + .30f * d(), 1, model + (bloom ? .5f : 0)}});
        ++counted;
    }
    float bloomShare = 0;
    static float bloomOn(int month, int day) { // the share of jacarandas in flower
        float t = month * 31 + day;
        return std::clamp(std::min((t - (10 * 31 + 12)) / 26, ((12 * 31 + 27) - t) / 34), 0.f, .92f);
    }
    static int kindOf(const std::string &name, uint32_t seed) {
        struct Rule { const char *start; int kind; };
        static const Rule rules[] = {
            {"Platanus", Plane}, {"Liquidambar", Plane}, {"Populus", Plane}, {"Quercus", Plane}, {"Acer", Plane}, {"Tipuana", Jacaranda}, {"Gleditsia", Jacaranda}, {"Delonix", Jacaranda},
            {"Jacaranda", Jacaranda}, {"Melia", Jacaranda}, {"Robinia", Jacaranda}, {"Albizia", Jacaranda}, {"Corymbia citriodora", LemonGum}, {"Corymbia maculata", LemonGum},
            {"Eucalyptus sideroxylon", LemonGum}, {"Eucalyptus leucoxylon", LemonGum}, {"Eucalyptus victrix", LemonGum}, {"Angophora", LemonGum}, {"Eucalyptus grandis", LemonGum},
            {"Corymbia ficifolia", BrushBox}, {"Corymbia", RoughGum}, {"Eucalyptus", RoughGum}, {"Lophostemon", BrushBox}, {"Lagunaria", BrushBox}, {"Magnolia", BrushBox}, {"Cinnamomum", BrushBox},
            {"Brachychiton", BrushBox}, {"Olea", Paperbark}, {"Ficus", Fig}, {"Erythrina", Fig}, {"Schinus", Peppermint}, {"Melaleuca", Paperbark}, {"Callistemon", Paperbark}, {"Agonis", Peppermint}, {"Salix", Peppermint},
            {"Casuarina", Sheoak}, {"Allocasuarina", Sheoak}, {"Pinus", Sheoak}, {"Cupressus", Sheoak}, {"Araucaria", Sheoak}, {"Banksia", Banksia}, {"Xanthorrhoea", GrassTree}, {"Ulmus", Plane}, {"Zelkova", Plane}, {"Fraxinus", Plane}, {"Pyrus", BrushBox}, {"Acacia", Peppermint}};
        for (auto &r : rules) if (name.rfind(r.start, 0) == 0) return r.kind;
        static const int any[] = {BrushBox, Plane, RoughGum, Jacaranda, Paperbark, BrushBox, Peppermint, Plane};
        return any[(seed >> 13) & 7];
    }
    // Metres for a mature street tree of each kind when the survey gives none.
    static float usual(int kind, float random) {
        static const float mean[] = {10.5f, 15, 12.5f, 8, 7.6f, 12, 7.4f, 6.8f, 9, 4.8f, 1.7f, 1.7f};
        return mean[kind] * (.78f + .46f * random);
    }

    // Verges, gardens and bush. free(x, z, r) is true where nothing stands within r metres.
    template <class Free> void plant(const Ground &g, const Network &net, Free free) {
        Dice dice(77);
        auto cover = [&](float x, float z) { return g.coverAt(x, z) & 31; };
        auto put = [&](float x, float z, float height, int kind) { add(V{x, g.surface(x, z) - .05f, z}, height, kind, mix32(uint32_t(trees.size()) * 31u + 7u)); };
        // Fraser Avenue is an avenue of lemon-scented gums and nothing else.
        std::vector<std::pair<P, float>> avenue;
        for (auto &l : net.links)
            if (net.names[size_t(l.name)] == "Fraser Avenue")
                for (float s = 0; s < l.length; s += 4) { auto q = net.on(l, s, 0); avenue.push_back({P{q.at.x, q.at.z}, l.width / 2 + 11}); }
        std::erase_if(trees, [&](const Tree &t) {
            for (auto &[p, r] : avenue) if (simd_distance_squared(p, P{t.at.x, t.at.z}) < r * r) return true;
            return false;
        });
        Near close(g);
        for (auto &t : trees) close.add({t.at.x, t.at.z});
        // Streets that the survey does not cover get the avenue that most Perth streets have.
        for (size_t id = 0; id < net.links.size(); ++id) {
            const auto &l = net.links[id];
            if ((l.flags & (Network::Motorway | Network::Tunnel | Network::Bridge | Network::Service)) || l.length < 24 || (l.twin >= 0 && int(id) > l.twin)) continue;
            const std::string &name = net.names[size_t(l.name)];
            uint32_t h = 2166136261u;
            for (char c : name) h = (h ^ uint8_t(c)) * 16777619u;
            static const int common[] = {BrushBox, Jacaranda, BrushBox, Paperbark, Plane, RoughGum, Peppermint, Jacaranda, BrushBox, Paperbark, LemonGum, Plane};
            bool fraser = name == "Fraser Avenue";
            int kind = fraser ? int(LemonGum) : common[h % 12];
            float gap = fraser ? 11 : 13 + (h >> 8) % 5;
            for (float side : {1.f, -1.f})
                for (float s = gap * (.3f + .4f * dice()); s < l.length - 7; s += gap * (.85f + .3f * dice())) {
                    auto q = net.on(l, s, side * (l.width / 2 + (fraser ? 3.4f : 1.7f)));
                    float x = q.at.x, z = q.at.z;
                    if (!fraser && dice() > .72f) continue;
                    int c = cover(x, z);
                    if (c == Ground::Void || c == Ground::Court || (g.coverAt(x, z) & (Ground::OnRoad | Ground::OnPath)) || (c == Ground::Paving && !fraser && l.rank > 2)) continue;
                    if (close.within({x, z}, fraser ? 5 : 8) || !free(x, z, fraser ? 1.2f : 1.9f)) continue;
                    put(x, z, fraser ? 21 + 6 * dice() : usual(kind, dice()) * .86f, kind);
                    close.add({x, z});
                }
        }
        // Gardens and bush, over a jittered grid.
        for (float z = g.z0 + 3; z < g.z1 - 3; z += 5)
            for (float x = g.x0 + 3; x < g.x1 - 3; x += 5) {
                float px = x + 4.6f * dice(), pz = z + 4.6f * dice(), r = dice(), a = dice();
                int c = cover(px, pz);
                if (c != Ground::Bush && c != Ground::Yard && c != Ground::Bed) continue;
                if (g.coverAt(px, pz) & (Ground::OnRoad | Ground::OnPath | 128)) continue;
                if (c == Ground::Bush) {
                    int kind = r < .15f ? Banksia : r < .23f ? Sheoak : r < .36f ? RoughGum : r < .50f ? GrassTree : r < .86f ? Shrub : -1;
                    if (kind < 0) continue;
                    bool tall = kind < Shrub;
                    if (!free(px, pz, tall ? 1.f : .6f) || (tall && close.within({px, pz}, 4))) continue;
                    put(px, pz, usual(kind, a) * (kind == RoughGum ? 1.05f : 1), kind);
                    if (tall) close.add({px, pz});
                } else if (c == Ground::Yard) {
                    if (r > .30f || !free(px, pz, r < .075f ? 2.1f : .8f)) continue;
                    static const int garden[] = {BrushBox, Jacaranda, Peppermint, Paperbark, BrushBox, RoughGum, Plane, Fig};
                    if (r < .075f) {
                        if (close.within({px, pz}, 6)) continue;
                        int kind = garden[int(a * 7.99f)];
                        put(px, pz, usual(kind, dice()) * (kind == Fig ? .5f : .70f), kind);
                        close.add({px, pz});
                    } else put(px, pz, usual(Shrub, a) * .8f, Shrub);
                } else if (r < .75f && free(px, pz, .5f)) put(px, pz, .6f + .8f * a, Shrub);
            }
    }

    // Below a lookout trees stay under the line of sight. Those that would have to be mere stumps make room for low heath
    // in the bush, and for grass on a lawn.
    void keepView(const Ground &g, V eye, float from, float to) {
        std::erase_if(trees, [&](Tree &t) {
            const float x = t.at.x - eye.x, z = t.at.z - eye.z, far = hypotf(x, z);
            if (far > 170) return false;
            float way = atan2f(x, -z) * 180 / pi;
            if (way < 0) way += 360;
            // A crown at the edge of the opening may reach into it.
            const Model &m = models[size_t(t.look.w)];
            const float wide = far > 1 ? atanf(m.half * t.at.w / far) * 180 / pi * .6f : 180;
            if (way < from - wide || way > to + wide) return false;
            const float room = eye.y - .09f * far - t.at.y, high = m.high * t.at.w;
            if (high <= room) return false;
            if (room < 1.1f || room < .3f * high) {
                if ((g.coverAt(t.at.x, t.at.z) & 31) != Ground::Bush || room < .2f) return true;
                t.look.w = float(Shrub * variants + int(t.look.w) % variants);
                t.at.w = std::min(room, .7f + .5f * t.look.x / (2 * pi)) / models[size_t(t.look.w)].high;
                return false;
            }
            t.at.w *= room / high;
            return false;
        });
    }
    // Take out whatever the finished city shows to grow through the deck of a bridge, a ramp or a jetty, or in a lane.
    size_t clearWays(const Ground &g, const Floor &floor, const Ways &ways, Obstacles &things) {
        return std::erase_if(trees, [&](const Tree &t) {
            const auto &m = models[size_t(t.look.w)];
            const bool little = int(t.look.w) / variants >= Shrub;
            const float top = t.at.y + m.high * t.at.w, reach = little ? 0 : m.half * t.at.w * .5f;
            const float room = little ? .9f : 1.f + m.trunk * t.at.w;
            bool through = ways.beside(P{t.at.x, t.at.z}, t.at.y - 1, t.at.y + 1.2f, room) < room;
            for (P d : {P{0, 0}, P{reach, 0}, P{-reach, 0}, P{0, reach}, P{0, -reach}}) {
                float x = t.at.x + d.x, z = t.at.z + d.y;
                auto h = floor.under(x, z, top, 0);
                through |= h.found && h.y > std::max(t.at.y, g.surface(x, z)) + 1.f;
                if (through || little) break;
            }
            // Its trunk goes with it, or it would stand on the deck unseen.
            if (through && !little) things.near(P{t.at.x, t.at.z}, .05f, [](const Obstacles::Wall &, int) {}, [&](const Obstacles::Post &p, int k) { if (simd_distance(p.at, P{t.at.x, t.at.z}) < .01f) things.posts[size_t(k)].high = p.low; });
            return through;
        });
    }

    // Sort into squares for the camera. Call after the last tree.
    static constexpr float square = 64;
    void finish(const Ground &g) {
        x0 = g.x0 - 600; z0 = g.z0 - 600;
        columns = int((g.x1 - g.x0 + 1200) / square) + 1; rows = int((g.z1 - g.z0 + 1200) / square) + 1;
        auto cell = [&](const Tree &t) { return std::clamp(int((t.at.z - z0) / square), 0, rows - 1) * columns + std::clamp(int((t.at.x - x0) / square), 0, columns - 1); };
        auto small = [](const Tree &t) { return int(t.look.w) / variants >= Shrub; };
        std::vector<std::pair<int, uint32_t>> order(trees.size());
        for (size_t i = 0; i < trees.size(); ++i) order[i] = {cell(trees[i]) * 2 + small(trees[i]), uint32_t(i)};
        std::sort(order.begin(), order.end());
        std::vector<Tree> sorted(trees.size());
        starts.assign(size_t(columns) * rows * 2 + 1, 0);
        for (size_t i = 0; i < order.size(); ++i) { sorted[i] = trees[order[i].second]; ++starts[size_t(order[i].first) + 1]; }
        for (size_t i = 1; i < starts.size(); ++i) starts[i] += starts[i - 1];
        trees = std::move(sorted);
    }
    // Instances for one camera or one shadow map, grouped by model and level of detail.
    struct Draw { int model, level; size_t first, count; };
    struct Batch { std::vector<Tree> trees; std::vector<Draw> draws; };
    // Four planes through or around a point: normal and offset, positive inside.
    struct Sight {
        V from{0, 0, 0};
        simd_float4 planes[4];
        bool holds(V centre, V half) const { // a box
            for (auto &p : planes) {
                V n = p.xyz;
                if (simd_dot(centre - from, n) + simd_dot(half, simd_abs(n)) + p.w < 0) return false;
            }
            return true;
        }
    };
    // Detail falls with distance from the eye. Shadows use the same levels, so crowns shade themselves rightly.
    void choose(Batch &out, V eye, float widest, const Sight &sight, bool light, bool close) {
        static thread_local std::vector<std::vector<Tree>> bins;
        bins.resize(models.size() * levels);
        for (auto &b : bins) b.clear();
        int i0 = std::max(0, int((eye.x - widest - x0) / square)), i1 = std::min(columns - 1, int((eye.x + widest - x0) / square));
        int j0 = std::max(0, int((eye.z - widest - z0) / square)), j1 = std::min(rows - 1, int((eye.z + widest - z0) / square));
        for (int j = j0; j <= j1; ++j)
            for (int i = i0; i <= i1; ++i) {
                float dx = std::max({x0 + i * square - eye.x, eye.x - x0 - (i + 1) * square, 0.f}), dz = std::max({z0 + j * square - eye.z, eye.z - z0 - (j + 1) * square, 0.f});
                float d = hypotf(dx, dz);
                if (d > widest || !sight.holds(V{x0 + (i + .5f) * square, 50, z0 + (j + .5f) * square}, V{square / 2 + 12, 90, square / 2 + 12})) continue;
                size_t c = (size_t(j) * columns + i) * 2;
                bool bushes = d < 170 && (!light || close);
                for (size_t k = starts[c]; k < starts[bushes ? c + 2 : c + 1]; ++k) {
                    Tree t = trees[k];
                    size_t m = size_t(t.look.w);
                    const Model &shape = models[m];
                    float high = t.at.w * shape.high, wide = t.at.w * shape.half;
                    V centre{t.at.x, t.at.y + high * .5f, t.at.z};
                    float far = simd_distance(centre, eye) / high;
                    bool little = int(m) / variants >= Shrub;
                    float limit = little ? 95 : 1e6f; // bushes fade out before they turn to specks
                    if (far > limit || !sight.holds(centre, V{wide, high * .6f, wide})) continue;
                    // Levels meet in a short dissolve: the leaving one keeps what the next one lacks.
                    static constexpr float edge[levels - 1] = {6.2f, 17, 62};
                    int level = 0;
                    while (level < levels - 1 && far > edge[level]) ++level;
                    float fade = 1;
                    if (level < levels - 1) fade = std::clamp((edge[level] - far) / (edge[level] * .10f), 0.f, 1.f);
                    else if (little) fade = std::clamp((limit - far) / 14, 0.f, 1.f);
                    if (light) { bins[m * levels + size_t(level)].push_back(t); continue; }
                    t.look.z = fade;
                    bins[m * levels + size_t(level)].push_back(t);
                    if (fade < 1 && level < levels - 1) { t.look.z = fade - 1; bins[m * levels + size_t(level) + 1].push_back(t); }
                }
            }
        out.trees.clear();
        out.draws.clear();
        for (size_t b = 0; b < bins.size(); ++b) {
            if (bins[b].empty()) continue;
            out.draws.push_back({int(b / levels), int(b % levels), out.trees.size(), bins[b].size()});
            out.trees.insert(out.trees.end(), bins[b].begin(), bins[b].end());
        }
    }

  private:
    float x0 = 0, z0 = 0;
    int columns = 0, rows = 0;
    std::vector<uint32_t> starts;
    struct Near { // recent trees by 8 m cells
        float x0, z0; int columns;
        std::unordered_map<int, std::vector<P>> cells;
        explicit Near(const Ground &g) : x0(g.x0 - 800), z0(g.z0 - 800), columns(int((g.x1 - g.x0 + 1600) / 8) + 2) {}
        int key(P p) const { return int((p.y - z0) / 8) * columns + int((p.x - x0) / 8); }
        void add(P p) { cells[key(p)].push_back(p); }
        bool within(P p, float r) const {
            int reach = int(ceilf(r / 8));
            for (int j = -reach; j <= reach; ++j)
                for (int i = -reach; i <= reach; ++i) {
                    auto it = cells.find(key(p) + j * columns + i);
                    if (it != cells.end()) for (P q : it->second) if (simd_distance_squared(p, q) < r * r) return true;
                }
            return false;
        }
    };
    template <class Rows> static void cards(Mesh &out, const Rows &rows, int first, int count, int kind, float high, int every = 1, float grow = 1) {
        for (int i = first; i < first + count; i += every) {
            const int16_t *r = rows[size_t(i)];
            V c = V{float(r[0]), float(r[1]), float(r[2])} / 200, u = V{float(r[3]), float(r[4]), float(r[5])} / 200 * grow, v = V{float(r[6]), float(r[7]), float(r[8])} / 200 * grow;
            V n = simd_normalize(V{float(r[9]), float(r[10]), float(r[11])});
            float ao = r[12] / 255.f, tone = r[13] / 255.f;
            bool flip = r[13] & 1; // mirrored sprays hide the repeats
            for (auto [a, b] : {std::pair{-1, -1}, {1, -1}, {1, 1}, {-1, -1}, {1, 1}, {-1, 1}}) {
                V off = u * float(a) + v * float(b), p = c + off;
                out.push_back({p.x, p.y, p.z, Leafy, n.x, n.y, n.z, float(kind), (a * (flip ? -1 : 1) + 1) * .5f, (1 - b) * .5f, ao, std::min(1.f, p.y / high) * .5f + (b > 0 ? .5f : 0), off.x, off.y, off.z, tone});
            }
        }
    }
    template <class Rows> static void wood(Mesh &out, const Rows &rows, int first, int count, int bark, bool coarse, float least = 0) {
        for (int i = first; i < first + count; ++i) {
            const int16_t *r = rows[size_t(i)];
            if (r[6] < least * 2000) continue;
            V a = V{float(r[0]), float(r[1]), float(r[2])} / 200, b = V{float(r[3]), float(r[4]), float(r[5])} / 200;
            float ra = r[6] / 2000.f, rb = r[7] / 2000.f;
            int sides = coarse ? 4 : ra > .16f ? 10 : ra > .06f ? 6 : ra > .025f ? 4 : 3;
            V d = simd_normalize(b - a), x = simd_normalize(simd_cross(d, fabsf(d.y) > .9f ? V{1, 0, 0} : V{0, 1, 0})), y = simd_cross(d, x);
            b += d * std::min(rb, .03f); // joints overlap
            for (int k = 0; k < sides; ++k) {
                float t0 = 2 * pi * k / sides, t1 = 2 * pi * (k + 1) / sides;
                V n0 = x * cosf(t0) + y * sinf(t0), n1 = x * cosf(t1) + y * sinf(t1);
                auto put = [&](V o, V n, float rad, float u) { V p = o + n * rad; out.push_back({p.x, p.y, p.z, Bark, n.x, n.y, n.z, float(bark), u * ra, p.y, 1, 0, 0, 0, 0, ra}); };
                float u0 = t0, u1 = t1;
                put(a, n0, ra, u0); put(a, n1, ra, u1); put(b, n1, rb, u1);
                put(a, n0, ra, u0); put(b, n1, rb, u1); put(b, n0, rb, u0);
            }
        }
    }
    // The spread of the leaves as an octahedron split once, 32 triangles.
    static void crown(Mesh &out, const Mesh &tree) {
        V sum{0, 0, 0}, square_{0, 0, 0};
        float n = 0;
        for (auto &v : tree) if (v.kind == float(Leafy)) { V p{v.x, v.y, v.z}; sum += p; square_ += p * p; ++n; }
        if (n < 1) return;
        V c = sum / n, r = square_ / n - c * c;
        r = V{sqrtf(std::max(.01f, r.x)), sqrtf(std::max(.01f, r.y)), sqrtf(std::max(.01f, r.z))} * 1.62f;
        auto put = [&](V p) { p = simd_normalize(p); V q = c + p * r; out.push_back({q.x, q.y, q.z, Bark, p.x, p.y, p.z, 0, 0, 0, 1, 0, 0, 0, 0, 0}); };
        for (float x : {-1.f, 1.f}) for (float y : {-1.f, 1.f}) for (float z : {-1.f, 1.f}) {
            V a{x, 0, 0}, b{0, y, 0}, d{0, 0, z}, ab = (a + b) / 2, bd = (b + d) / 2, da = (d + a) / 2;
            for (V p : {a, ab, da, ab, b, bd, da, bd, d, ab, bd, da}) put(p);
        }
    }
    void picture(Mesh &out, int kind, int variant, float high, float half) const {
        float u0 = variant * .5f + .002f, u1 = variant * .5f + .498f;
        auto put = [&](V p, V n, float u, float v) { out.push_back({p.x, p.y, p.z, Leafy, n.x, n.y, n.z, float(firstPicture + kind), u, v, 1, 2, 0, 0, 0, .5f}); };
        for (int k = 0; k < 3; ++k) {
            float a = k * pi / 3;
            V x{cosf(a) * half, 0, sinf(a) * half}, n{-sinf(a), 0, cosf(a)}, lo{0, high / 2 - half, 0}, hi{0, high / 2 + half, 0};
            put(lo - x, n, u0, .498f); put(lo + x, n, u1, .498f); put(hi + x, n, u1, .002f);
            put(lo - x, n, u0, .498f); put(hi + x, n, u1, .002f); put(hi - x, n, u0, .002f);
        }
        V c{0, high * .66f, 0}, x{half, 0, 0}, z{0, 0, half}, n{0, 1, 0};
        put(c - x - z, n, u0, .502f); put(c + x - z, n, u1, .502f); put(c + x + z, n, u1, .998f);
        put(c - x - z, n, u0, .502f); put(c + x + z, n, u1, .998f); put(c - x + z, n, u0, .998f);
    }
};
} // namespace street
