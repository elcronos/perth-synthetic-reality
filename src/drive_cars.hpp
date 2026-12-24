#pragma once
#include "camera.hpp"
#include <unordered_map>
#include <vector>

// Coachwork stations run from the nose (-Z) to the tail (+Z). A sedan,
// high-riding crossover and long-roof wagon share the same wheelbase.
// doors: tag the front doors (their side, in the last UV channel) and the block under the cabin (2),
// so the street fleet can swing them open. Off for the baked and filmed cars.
static void driveCar(std::vector<float> &vertices, float x, float y, float z, float yawDegrees, V paint,
                     int model, bool doors = false) {
    float tag = 0;
    const bool suv = model == 1, wagon = model == 2, hatch = suv || wagon;
    const float w = suv ? .971f : .938f, tyre = suv ? .372f : .344f;
    const float sill = suv ? .21f : .155f, lift = suv ? .098f : 0.f;
    const float windowEnd = wagon ? 1.69f : suv ? 1.53f : 1.31f;
    const V black{.043f, .048f, .058f}, rubber{.088f, .091f, .098f}, chrome{.61f, .63f, .65f};
    const V glass{.072f, .106f, .15f}, red{1, .075f, .025f}, white{.89f, .95f, 1};
    const V origin{x, y, z};
    float ca = cos(yawDegrees * rad), sa = sin(yawDegrees * rad);
    auto rotate = [&](V p) -> V { return {ca * p.x - sa * p.z, p.y, sa * p.x + ca * p.z}; };
    // Shape the planform and rake of the body independently of the tyres.
    // Apply the same transform to every detail attached to the coachwork.
    float axleZ = 0;
    auto curve = [&](V p) {
        if (axleZ != 0)
            return p;
        float u = std::abs(p.x), q = std::abs(p.z);
        const float waist = smooth((p.y - .76f - lift) / .68f);
        const float corner = smooth((q - 1.90f) / .45f);
        float end = p.z < 0 ? -1.f : 1.f;
        float camber = u * u;
        // Glass rakes back at the A pillars and forward at the D pillars.
        float window = smooth((q - .39f) / .56f) * (1.f - smooth((q - 1.76f) / .45f));
        p.z -= end * camber * window * smooth((p.y - .84f - lift) / .18f) * .205f;
        p.x *= 1.f - .076f * waist - .039f * corner - .04f * corner * smooth((.43f - p.y) / .25f);
        p.y -= camber * (.060f * waist + .019f * corner);
        // The corner of the bonnet drops into the lamp, the sills turn up at both bumpers.
        p.y += smooth((q - 1.8f) / .43f) * smooth((.41f - p.y) / .24f) * .048f;
        p.z -= end * .082f * smooth((q - 2.04f) / .30f) * smooth((.54f - p.y) / .38f) *
               smooth((u - .49f) / .36f);
        float dh = p.y - lift - (end > 0 ? .55f : .48f);
        p.z -= end * corner * (.091f * camber + .295f * dh * dh);
        return p;
    };
    // Smooth the loft where adjacent panels meet but retain sharp creases.
    // The source buffer is unindexed. Group coincident vertices in local space.
    std::unordered_map<unsigned long long, std::vector<size_t>> weld;
    auto quad = [&](V a, V b, V c, V d, V outward, V color, int material = 0, float energy = 0.f) {
        a = curve(a);
        b = curve(b);
        c = curve(c);
        d = curve(d);
        V n = simd_cross(c - a, d - b);
        if (simd_length_squared(n) < 1e-16f)
            return;
        n = rotate(simd_normalize(simd_dot(n, outward) < 0 ? -n : n));
        for (V local : {a, b, c, c, d, a}) {
            V p = origin + rotate(local);
            if (material == 13 || material == 3 || axleZ != 0) {
                auto cell = [](float x) { return (unsigned long long)std::lround((x + 3.f) * 10000); };
                auto key = (cell(local.x) << 32) | (cell(local.y) << 16) | cell(local.z);
                weld[key].push_back(vertices.size());
            }
            // Glazing passes its car-local position to the cabin shader.
            // Keep U negative to avoid the positive hub-height wheel tag.
            bool glazing = material == 3 && energy >= 40.f;
            vertices.insert(vertices.end(),
                            {p.x, p.y, p.z, float(material), n.x, n.y, n.z, energy,
                             glazing ? local.x - 2.f : axleZ == 0 ? 0.f : y + tyre,
                             glazing ? local.y - lift : axleZ, 0, doors ? tag : 0.f, color.x, color.y, color.z,
                             glazing ? local.z : 0.f});
        }
    };
    auto box = [&](V p, V dim, V col, int m = 0) {
        for (int i = 0; i < 3; i++)
            for (float s : {-1.f, 1.f}) {
                V dir{}, u{}, v{};
                dir[i] = s;
                u[(i + 1) % 3] = .5f;
                v[(i + 2) % 3] = .5f;
                V mid = p + dir * dim * .5f;
                quad(mid - dim * (u + v), mid + dim * (u - v), mid + dim * (u + v), mid + dim * (v - u), dir,
                     col, m);
            }
    };
    // Curve the corners of both bumpers in plan view.
    auto skin = [](float lateral, float height, float length) -> V {
        float a = std::max(0.f, std::abs(lateral) - .58f);
        return {lateral, height,
                length - std::copysign(1.66f * a * a * smooth((std::abs(length) - 1.92f) / .47f), length)};
    };
    struct Section {
        float station, belt, roof, cabin;
    };
    // Belt height, crown height, and half-width of the roof at each station.
    const Section profiles[] = {{-2.39f, .663f, .707f, .635f},
                                {-2.32f, .725f, .751f, .642f},
                                {-2.18f, .763f, .787f, .655f},
                                {-1.96f, .789f, .809f, .662f},
                                {-1.62f, .822f, .838f, .695f},
                                {-1.41f, .829f, .867f, .711f},
                                {-1.17f, .827f, .902f, .731f},
                                {-1.f, .823f, .961f, .751f},
                                {-.8f, .82f, suv ? 1.131f : 1.073f, .747f},
                                {-.57f, .817f, suv ? 1.331f : 1.2f, .717f},
                                {-.35f, .821f, suv ? 1.478f : 1.313f, .689f},
                                {-.24f, .825f, suv ? 1.518f : 1.356f, .665f},
                                {-.08f, .836f, suv ? 1.55f : 1.393f, .644f},
                                {.16f, .849f, suv ? 1.571f : 1.425f, .644f},
                                {.38f, .857f, suv ? 1.578f : 1.427f, .65f},
                                {.59f, .868f, suv ? 1.576f : 1.412f, .665f},
                                {.88f, .897f, suv ? 1.557f : 1.369f, .673f},
                                {1.16f, .926f, suv ? 1.521f : 1.289f, .676f},
                                {1.44f, .95f, suv ? 1.462f : 1.185f, .688f},
                                {1.69f, .96f, suv ? 1.344f : 1.083f, .723f},
                                {1.82f, .959f, suv ? 1.248f : 1.035f, .748f},
                                {1.94f, .954f, suv ? 1.127f : 1.001f, .772f},
                                {2.085f, .945f, 1.001f, .767f},
                                {2.25f, .914f, .977f, .742f},
                                {2.34f, .88f, .955f, .716f},
                                {2.39f, .843f, .915f, .706f}};
    auto section = [&](float t) {
        size_t i = 1;
        while (i + 1 < sizeof(profiles) / sizeof(*profiles) && profiles[i].station < t)
            ++i;
        Section a = profiles[i - 1], b = profiles[i];
        float u = (t - a.station) / (b.station - a.station);
        float belt = a.belt + u * (b.belt - a.belt) + lift;
        belt += .041f * expf(-powf((t + 1.42f) / .37f, 2)) + .028f * expf(-powf((t - 1.48f) / .35f, 2));
        float roof = a.roof + u * (b.roof - a.roof) + lift;
        roof += .014f * smooth((1.5f - std::abs(t - .2f)) / .8f);
        float cab = a.cabin + u * (b.cabin - a.cabin) + (suv ? .03f : 0.f);
        if (wagon) {
            // Carry the roof over the back seat and down a near-upright
            // tailgate. The quarter glass, rails and rear screen follow it.
            float longRoof = smooth((t + .64f) / .96f) * (1.f - smooth((t - 1.59f) / .62f));
            roof += (1.481f - .043f * (t - .57f) * (t - .57f) - roof) * longRoof;
            cab += .025f * longRoof;
        }
        return Section{t, belt, roof, cab};
    };
    tag = 2;
    box(V{0, sill + .25f, 0}, V{1.372f, .5f, 4.46f}, black);
    tag = 0;
    for (float axle : {-1.44f, 1.44f})
        box(V{0, .51f, axle}, V{1.368f, .54f, .86f}, rubber);
    // Densely sample both arcs at the four wheel openings. Also place
    // stations exactly at door pillars and transitions into the glass.
    std::vector<float> stations{-1,   -.893f, -.837f, -.72f, -.63f, -.49f,  -.15f, .22f,  .306f, .47f,
                                .74f, 1.f,    1.055f, 1.22f, 1.31f, 1.346f, 1.42f, 1.53f, 1.61f};
    const float top = wagon ? 1.61f : suv ? 1.44f : .88f, base = hatch ? 2.085f : 1.82f;
    for (float f : {.045f, .16f, .42f, .68f, .89f, .95f})
        stations.push_back(top + (base - top) * f);
    for (auto p : profiles)
        stations.push_back(p.station);
    float radius = tyre + .032f;
    for (float axle : {-1.44f, 1.44f}) {
        for (int i = 0; i <= 16; i++)
            stations.push_back(axle + radius * cos(i * 11.25f * rad));
        for (float s : {-1.f, 1.f})
            stations.push_back(axle + s * (radius + .017f));
    }
    std::sort(stations.begin(), stations.end());
    stations.erase(
        std::unique(stations.begin(), stations.end(), [](float a, float b) { return b - a < .001f; }),
        stations.end());
    // The curve of the door skin varies with physical height rather than
    // stretching over the wheel opening. This keeps reflections continuous.
    auto width = [&](float t, float y) {
        float a = std::abs(t) - 1.44f;
        float flare = expf(-a * a / .23f);
        float rear = smooth((t - .43f) / .72f);
        float h = section(t).belt;
        float c = std::clamp((y - sill) / (h - sill), 0.f, 1.f);
        float belly = .041f * (1 - c) * (1 - c) - .009f * sinf(c * 3.14159f);
        float crease = .014f * expf(-powf((c - .875f) / .073f, 2));
        float scoop = .025f * expf(-powf((c - .27f - .095f * t) / .16f, 2));
        float form = w - .017f + .025f * flare + .012f * rear;
        float recess = belly + (.91f - .76f * flare) * (crease + scoop);
        return form - recess * (1.f - smooth((std::abs(t) - 1.87f) / .45f));
    };
    auto bottom = [&](float t) {
        float a = std::abs(std::abs(t) - 1.44f);
        return a < radius + .001f ? tyre + std::sqrt(std::max(0.f, radius * radius - a * a)) : sill;
    };
    for (float s : {-1.f, 1.f}) {
        auto panelNormal = [&](float t, float y) {
            auto at = [&](float z, float h) { return curve(skin(s * width(z, h), h, z)); };
            V dY = at(t, y + .005f) - at(t, y - .005f), dZ = at(t + .018f, y) - at(t - .018f, y);
            return rotate(s * simd_normalize(simd_cross(dY, dZ)));
        };
        V side{s, 0, 0}, up{0, 1, 0};
        auto flank = [&](Section p, int k) {
            float h = p.belt, r = p.roof, g = p.cabin, t = p.station, edge = bottom(t);
            float flare = width(t, h);
            float border = smooth((t - .81f) / .55f);
            float sillLine = h + .042f + .032f * border;
            float opening = std::max(0.f, r - .063f - sillLine);
            float glassBase = sillLine + opening * .064f * smooth((t - .82f) / .56f);
            float glassTop = r - .067f - .024f * smooth((t - .96f) / .36f);
            if (suv)
                glassTop += .018f;
            const float points[][2] = {{.685f, edge},
                                       {0, edge},
                                       {0, edge + .20f * (h - .018f - edge)},
                                       {0, edge + .50f * (h - .018f - edge)},
                                       {0, edge + .83f * (h - .018f - edge)},
                                       {0, h - .018f},
                                       {flare - .011f, h + .006f},
                                       {flare - .05f, h + .027f},
                                       {w - .114f, glassBase - .012f},
                                       {w - .127f, glassBase},
                                       {g + .036f, glassTop},
                                       {g + .012f, r - .032f},
                                       {g, r - .011f},
                                       {g * .74f, r + .014f},
                                       {g * .4f, r + .025f},
                                       {0, r + .029f}};
            float b = points[k][0], l = points[k][1];
            if (k >= 1 && k <= 5)
                b = width(t, l);
            if (k >= 7 && k <= 11 && r - h < .18f) {
                float blend = smooth((r - h - .072f) / .108f);
                // Rounded haunches flow into the bonnet and luggage lid.
                float shoulder = h + .009f + .024f * smooth((k - 6) / 3.f);
                float arch = shoulder + (r - .016f - shoulder) * smooth((k - 8) / 4.f);
                if (k >= 10)
                    arch = std::max(h + .014f, r - .017f);
                l = arch + (l - arch) * blend;
            }
            if (k == 8 || k == 9 || k == 10) {
                // Pinch the glass into the painted sail panel at the C pillar.
                float taper = smooth((t - windowEnd + .23f) / .23f);
                float center = glassBase + .47f * (glassTop - glassBase);
                if (t <= windowEnd) {
                    float pinch = taper * (wagon ? .13f : suv ? .30f : .67f);
                    l += (center - l) * pinch;
                    b += (.753f - b) * pinch * .60f;
                }
            }
            if (k >= 8 && k <= 11 && (t > windowEnd || t < -.838f)) {
                // Blend the painted uprights continuously into the rails instead
                // of carrying the profile of the window into the rear quarter.
                float u = (k - 7.f) / 5.f;
                float t0 = flare - .05f;
                b = t0 + (g - t0) * u;
                l = h + .027f + (r - .011f - h - .027f) * u;
            }
            return skin(s * b, l, t);
        };
        auto pane = [&](int k, float u, float proud) {
            Section p = section(top + (base - top) * u);
            return flank(p, k) + V{0, proud, proud};
        };
        // The bonded border follows the cambered rear glass.
        for (int k = 12; k < 15; k++) {
            auto stripe = [&](float u, float v, V color, int mat) {
                quad(pane(k, u, .003f), pane(k, v, .003f), pane(k + 1, v, .003f), pane(k + 1, u, .003f), up,
                     color, mat);
            };
            stripe(0, .046f, black, 13);
            stripe(.908f, 1.f, black, 13);
        }
        for (size_t i = 1; i < stations.size(); i++) {
            Section a = section(stations[i - 1]), b = section(stations[i]);
            float t = (a.station + b.station) * .5f;
            bool windows = t > -.837f && t < windowEnd;
            bool pillar = t < -.72f || (t > .22f && t < .306f) || (t > 1.f && t < 1.055f);
            bool screen = (t > -1.f && t < -.24f) || (t > top && t < base);
            for (int k = 0; k < 15; k++) {
                V col = paint;
                int mat = 13;
                tag = k >= 1 && k <= 10 && a.station > -.894f && b.station < .3075f ? s : 0.f;
                if (k == 0) {
                    col = black;
                    mat = 0;
                }
                if (k == 8 && windows) {
                    col = chrome * .71f;
                    mat = 9;
                }
                if (k == 9 && windows) {
                    col = pillar ? black : glass;
                    mat = pillar ? 0 : 3;
                }
                if (k == 10 && windows) {
                    V v0 = flank(a, 10), v1 = flank(b, 10), u0 = flank(a, 11), u1 = flank(b, 11);
                    auto seal = [](V a, V b) {
                        return a + (b - a) * std::min(.38f, .011f / std::max(.001f, simd_distance(a, b)));
                    };
                    V e0 = seal(v0, u0), e1 = seal(v1, u1);
                    quad(v0, v1, e1, e0, side, black);
                    quad(e0, e1, u1, u0, side, paint, 13);
                    continue;
                }
                if (k == 11 && t > top && t < base && windows) {
                    col = black;
                    mat = 0;
                }
                if (k >= 12 && screen) {
                    col = glass;
                    mat = 3;
                }
                if (k >= 1 && k < 5) {
                    // Subdivide the door section; sample normals at the true
                    // panel height so the reflected horizon follows the crease.
                    auto sidePoint = [&](Section sec, float u) {
                        V q = flank(sec, k), r = flank(sec, k + 1);
                        float y = q.y + (r.y - q.y) * u;
                        return skin(s * width(sec.station, y), y, sec.station);
                    };
                    auto segment = [&](float lo, float hi) {
                        V l0 = sidePoint(a, lo), l1 = sidePoint(b, lo), h0 = sidePoint(a, hi),
                          h1 = sidePoint(b, hi);
                        size_t first = vertices.size();
                        quad(l0, l1, h1, h0, side, paint, 13);
                        if (first == vertices.size())
                            return;
                        size_t id = first;
                        for (int index : {0, 1, 2, 2, 3, 0}) {
                            float y = index == 0 ? l0.y : index == 1 ? l1.y : index == 2 ? h1.y : h0.y;
                            float t = index == 0 || index == 3 ? a.station : b.station;
                            V n = panelNormal(t, y);
                            // The underside receives much less sky than the shoulder.
                            float light = .62f + .38f * smooth((y - sill) / .46f);
                            for (int c = 0; c < 3; ++c) {
                                vertices[id + 4 + c] = n[c];
                                vertices[id + 12 + c] *= light;
                            }
                            id += 16;
                        }
                    };
                    segment(0, .5f);
                    segment(.5f, 1);
                } else {
                    // Rear glass has the same cabin projection as the
                    // side windows plus a grid of demister wires.
                    float paneTag = k >= 12 && t > 0 ? 43.f : 40.f;
                    quad(flank(a, k), flank(b, k), flank(b, k + 1), flank(a, k + 1),
                         k >= 7 && k != 9 ? up : side, col, mat,
                         mat == 3 && yawDegrees == 0 ? paneTag + model : 0.f);
                }
            }
        }
        tag = 0;
        // Shut lines run up to the lower window seal, with a sweep into
        // the rear wheel arch. Form the edge directly on the painted panel.
        for (float station : {-.893f, .306f, 1.16f}) {
            Section sec = section(station);
            auto seam = [&](int i) {
                float f = i / 12.f, t = station;
                if (t > 1)
                    t -= .08f * smooth(1.f - f);
                float low = bottom(t), h = low + (section(t).belt - .018f - low) * f;
                return V{s * (width(t, h) + .009f), h, t};
            };
            V dz{0, 0, .006f};
            auto join = [&](V a, V b) { quad(a, b, b + dz, a + dz, side, black); };
            for (int j = 0; j < 12; j++)
                join(seam(j), seam(j + 1));
            for (int j = 5; j < 8; j++)
                join(flank(sec, j) + side * .003f, flank(sec, j + 1) + side * .003f);
        }
        // Sloping D-pillar trim and a small spoiler at the top of the hatch.
        V edge = V{0, .005f, .005f};
        auto seal = [&](float u, float inset) {
            V q = pane(12, u, 0), r = pane(13, u, 0);
            return q + (r - q) * inset + edge;
        };
        for (int i = 0; i < 8; i++) {
            float a = i * .125f, b = a + .125f;
            quad(seal(a, 0), seal(b, 0), seal(b, .12f), seal(a, .12f), up, black, 13);
        }
        if (hatch) {
            // Two low roof rails follow the roof crown, widening at
            // their mounting feet. The wagon gets a satin-metal finish.
            auto rail = [&](float f, float offset, float rise) {
                float t = -.205f + (top + .105f) * f;
                float end = smooth(std::min(f, 1.f - f) * 9.f);
                return V{s * (.543f + offset * (.036f - .011f * end)),
                         section(t).roof + .012f + .056f * rise * end, t};
            };
            for (int j = 0; j < 20; ++j) {
                float a = j / 20.f, b = (j + 1) / 20.f;
                for (float face : {-1.f, 1.f})
                    quad(rail(a, face, 0), rail(b, face, 0), rail(b, face, 1), rail(a, face, 1),
                         face * side, wagon ? chrome * .8f : black, 9);
                quad(rail(a, -1, 1), rail(b, -1, 1), rail(b, 1, 1), rail(a, 1, 1), up, chrome * .78f, 9);
            }
            V a = pane(12, 0, 0), b = pane(15, 0, 0);
            V lip{0, .012f, .144f}, h{0, .031f, 0};
            quad(a + h, b + h, b + lip + h, a + lip + h, up, paint, 13);
            quad(a + lip, b + lip, b + lip + h, a + lip + h, lip, black, 13);
            quad(a, b, b + lip, a + lip, -up, black);
            quad(a, a + h, a + lip + h, a + lip, side, paint, 13);
            V c{.32f * s, 0, 0}, dz{0, 0, .002f};
            quad(b + lip + dz, b + lip + dz + c, b + lip + dz + c + h * .54f, b + lip + dz + h * .54f, lip,
                 red, 14, .4f);
        } else {
            // A narrow integrated ducktail on the fastback follows the deck.
            auto wing = [&](int j, int k) {
                float f = j / 10.f, x = s * f * .743f;
                float y = lift + .981f - .042f * f * f + .034f * k;
                return V{x, y, 2.242f + .146f * k - .051f * f * f};
            };
            for (int j = 0; j < 10; j++) {
                V a = wing(j, 0), b = wing(j + 1, 0), c = wing(j + 1, 1), d = wing(j, 1),
                  thickness{0, .021f, 0};
                quad(a, b, c, d, up, paint, 13);
                quad(c, d, d - thickness, c - thickness, V{0, 0, 1}, black, 13);
                quad(a, b, c - thickness, d - thickness, -up, black);
                if (j == 9)
                    quad(b, c, c - thickness, b, side, paint, 13);
            }
        }
        // Roof-mounted aerial fairing and flush side handles.
        float mast = suv ? 1.087f : .72f;
        auto fin = [&](float t, float sign, float height) {
            return V{sign * .035f, section(mast + t).roof + .019f + height, mast + t};
        };
        V a = fin(-.13f, s, 0), b = fin(.068f, s, 0), c = fin(.052f, s * .35f, .094f);
        quad(a, b, c, c, side, paint, 13);
        quad(a, fin(-.13f, 0, 0), fin(.052f, 0, .094f), c, up, paint, 13);
        quad(b, fin(.068f, 0, 0), fin(.052f, 0, .094f), c, V{0, 0, 1}, rubber);
        for (float t : {.117f, .964f}) {
            tag = t < .5f ? s : 0.f;
            float h = section(t).belt - .091f;
            auto grip = [&](float f, float v, float depth) {
                float z = t + .096f * f;
                float y = h + v * (.021f - .011f * powf(f, 6)) + .003f * f;
                return V{s * (width(z, y) + depth), y, z};
            };
            for (int j = -5; j < 5; ++j) {
                float a = j / 5.f, b = (j + 1) / 5.f;
                auto pull = [&](float f, float v) {
                    float depth = suv ? .026f * (1 - powf(f, 6)) : .006f;
                    return grip(f * .94f, v, .012f + depth);
                };
                quad(grip(a, -1, .009f), grip(b, -1, .009f), grip(b, 1, .009f), grip(a, 1, .009f), side,
                     black);
                quad(pull(a, -.42f), pull(b, -.42f), pull(b, .48f), pull(a, .48f), side, paint, 13);
                quad(pull(a, .48f), pull(b, .48f), grip(b * .94f, .78f, .011f),
                     grip(a * .94f, .78f, .011f), up, chrome, 9);
            }
        }
        tag = 0;
        // The sill connects the flared lips of both wheel housings.
        for (int k = 0; k < 3; k++) {
            auto rocker = [&](int j, float t) {
                float v = t / 1.04f;
                const float dh[] = {-.023f, .010f, .043f, .054f};
                float h = sill + dh[j] + v * v * .019f;
                return V{s * (width(t, h) + (j == 0 ? .005f : .032f)), h, t};
            };
            for (int j = -12; j < 12; j++) {
                float a = j * .089f, b = (j + 1) * .089f;
                quad(rocker(k, a), rocker(k, b), rocker(k + 1, b), rocker(k + 1, a), side,
                     k == 2 ? chrome * .46f : black, k == 2 ? 9 : 0);
            }
        }
        // The pedestal grows out of the painted shoulder below the
        // quarter-light, with a tapered rubber foot under the mirror cap.
        tag = s;
        V foot{s * (w - .078f), .858f + lift, -.664f}, neck{s * .997f, .976f + lift, -.596f};
        auto collar = [&](int i, float f) {
            float a = i * 30.f * rad;
            float width = .035f - .015f * f;
            return foot + (neck - foot) * f + V{s * width * cosf(a), -width * cosf(a), .059f * sinf(a)};
        };
        for (int i = 0; i < 12; ++i)
            quad(collar(i, 0), collar(i + 1, 0), collar(i + 1, 1), collar(i, 1), collar(i, 0) - foot, rubber);
        V mirror{s * 1.029f, 1.f + lift, -.535f};
        for (int k = 0; k < 12; k++) {
            auto rim = [&](int i) -> V {
                float a = i * 30.f * rad;
                return {.111f * cos(a), .062f * sin(a), -.031f * s * cos(a)};
            };
            V a = rim(k), b = rim(k + 1), dz{0, 0, .073f};
            quad(mirror + a, mirror + b, mirror + b - dz, mirror + a - dz, a + b, k >= 6 ? rubber : paint,
                 13);
            quad(mirror + a - dz, mirror + b - dz, mirror + b * .61f - dz * 2, mirror + a * .61f - dz * 2,
                 a + b, k >= 6 ? rubber : paint, 13);
            quad(mirror + a * .61f - dz * 2, mirror + b * .61f - dz * 2, mirror - dz * 2, mirror - dz * 2,
                 -dz, paint, 13);
            quad(mirror + a, mirror + b, mirror, mirror, dz, glass, 3);
        }
        tag = 0;
        for (float axle : {-1.44f, 1.44f}) {
            // Rolled arch surrounds the tyre opening and returns into a
            // dark wheel well. Continue the two ends down to the sill.
            auto arch = [&](int i, int k) {
                float a = std::clamp(i, 0, 24) * 7.5f * rad;
                const float offset[] = {-.007f, .003f, .031f, .046f};
                float r = radius + offset[k];
                float h = i < 0 || i > 24 ? sill : tyre + r * sinf(a);
                float t = axle + r * cosf(a);
                float dx = k == 0 ? .005f : k == 1 ? .021f : k == 2 ? .016f : .003f;
                return V{s * (width(t, h) + dx), h, t};
            };
            for (int i = -1; i <= 24; i++)
                for (int k = 0; k < 3; k++) {
                    quad(arch(i, k), arch(i + 1, k), arch(i + 1, k + 1), arch(i, k + 1), side,
                         k == 0 || suv ? rubber : paint * .81f, k == 0 || suv ? 0 : 13);
                }
            axleZ = axle;
            // Revolve tread, tyre wall, machined rim, brake disc and centre cap.
            const float rings[][2] = {{-.24f, .01f},   {-.24f, .94f},   {-.22f, 1},      {-.049f, 1},
                                      {-.025f, .951f}, {-.014f, .809f}, {-.021f, .732f}, {-.011f, .722f},
                                      {-.011f, .674f}, {-.048f, .661f}, {-.048f, .52f},  {-.048f, .22f},
                                      {-.009f, .2f},   {-.009f, 0}};
            auto wheel = [&](float angle, float dx, float scale) -> V {
                return {s * (w + dx + .011f), tyre * (1.f + scale * cos(angle)),
                        axle + tyre * scale * sin(angle)};
            };
            for (int i = 0; i < 32; i++) {
                float a = i * 11.25f * rad, b = (i + 1) * 11.25f * rad;
                for (int k = 0; k < 13; k++) {
                    bool metal = k == 7 || k == 10 || k == 12;
                    auto pt = [&](float angle, int j) { return wheel(angle, rings[j][0], rings[j][1]); };
                    V normal = k == 0 ? -side : (k <= 3 ? V{0, cos(a), sin(a)} : side);
                    quad(pt(a, k), pt(b, k), pt(b, k + 1), pt(a, k + 1), normal,
                         metal ? chrome * (k == 10 ? .41f : .85f) : rubber * 1.18f, metal ? 9 : 0);
                }
                for (int j = 0; j < 3; j++) {
                    float r = j == 0 ? .162f : (j == 1 ? .129f : .103f),
                          inner = j == 0 ? .129f : (j == 1 ? .103f : 0);
                    quad(wheel(a, -.008f, r), wheel(b, -.008f, r), wheel(b, -.008f, inner),
                         wheel(a, -.008f, inner), side, j == 1 ? chrome : rubber, 9);
                }
            }
            // Split five-spokes for the crossover, swept turbines on the
            // wagon and a finer mesh face on the sedan. Each facet rolls
            // with the hub while the caliper stays on the upright.
            int spokes = suv ? 5 : wagon ? 10 : 8;
            for (int i = 0; i < spokes; ++i)
                for (float direction : {-1.f, 1.f}) {
                    auto arm = [&](float t, float u, float depth) {
                        float spread = wagon ? .065f : suv ? .24f : .16f;
                        float half = (suv ? .225f : .152f) * (1.f - .6f * t);
                        float twist = wagon ? .296f : suv ? 0.f : .083f;
                        float angle = i * (2.f * float(M_PI) / spokes) + twist * t +
                                      direction * (spread * t + u * half);
                        return wheel(angle, depth, .18f + .516f * t);
                    };
                    quad(arm(0, -1, -.011f), arm(0, 1, -.011f), arm(1, 1, -.018f), arm(1, -1, -.018f),
                         side, chrome * (wagon ? .64f : .87f), 9);
                    quad(arm(0, 1, -.011f), arm(0, 1, -.032f), arm(1, 1, -.032f), arm(1, 1, -.018f),
                         side, chrome * .42f, 9);
                    quad(arm(0, -1, -.011f), arm(0, -.54f, -.009f), arm(1, -.54f, -.016f),
                         arm(1, -1, -.018f), side, chrome * 1.19f, 9);
                }
            for (int i = 0; i < 5; ++i) {
                V centre = wheel(i * 72.f * rad, -.006f, .163f);
                auto lug = [&](int j) {
                    float a = j * 60.f * rad;
                    return centre + V{0, .009f * sinf(a), .009f * cosf(a)};
                };
                quad(lug(0), lug(1), lug(2), lug(3), side, chrome * .47f, 9);
                quad(lug(3), lug(4), lug(5), lug(0), side, chrome, 9);
            }
            axleZ = 0;
            // The front brake caliper is fixed to the upright behind the rim.
            if (axle < 0.f)
                box(V{s * (w - .029f), tyre, axle + .154f}, V{.011f, .156f, .043f}, V{.49f, .068f, .041f});
        }
        // Transverse strips follow the rounded cross-section at each end.
        bool rear = s > 0;
        Section end = section(s * 2.39f);
        V face{0, 0, s};
        auto fascia = [&](float left, float right, float bottom, float top, float offset, V color, int m = 0,
                          float e = 0.f) {
            int count = 1 + int(std::abs(right - left) * 18);
            for (int i = 0; i < count; i++) {
                auto corner = [&](int j, float h) {
                    float u = left + (right - left) * (float(j) / count);
                    return skin(u, h, s * 2.39f) + face * offset;
                };
                quad(corner(i, bottom), corner(i, top), corner(i + 1, top), corner(i + 1, bottom), face,
                     color, m, e);
            }
        };

        // Surface of the nose and tail. The outer and upper rings are shared
        // with the side panels to keep the wraparound bumpers watertight.
        for (float sign : {-1.f, 1.f})
            for (int k = 5; k < 15; k++) {
                auto point = [&](int i, int j) {
                    V a = flank(end, i);
                    if (j == 6) {
                        a.x *= sign;
                        return a;
                    }
                    return skin(a.x * sign, flank(end, j).y, end.station);
                };
                for (int j = 1; j <= 5; j++)
                    quad(point(k, j), point(k + 1, j), point(k + 1, j + 1), point(k, j + 1), face, paint, 13);
            }
        float h = end.belt - .061f;
        float lip = rear ? h - .262f : sill + .095f;
        // Swept lower valance with a shadow gap, graphite diffuser and a
        // polished trim lip. Blend the ends back into the painted corners.
        for (int i = -15; i < 15; i++) {
            auto point = [&](int j, float height, float depth) {
                float a = j / 15.f;
                return skin(a * (w - .036f), height + .04f * a * a, s * 2.39f) +
                       face * (depth * (1 - a * a) + .008f);
            };
            auto band = [&](float lo, float hi, float d1, float d2, V col, int mat) {
                quad(point(i, lo, d1), point(i + 1, lo, d1), point(i + 1, hi, d2), point(i, hi, d2), face,
                     col, mat);
            };
            band(sill - .018f, sill + .034f, .003f, .057f, rubber, 0);
            band(sill + .034f, sill + .046f, .057f, .059f, chrome * .54f, 9);
            band(sill + .046f, sill + .093f, .059f, .061f, black, 13);
            if (rear) {
                band(sill + .093f, lip - .072f, .061f, .098f, paint, 13);
                band(lip - .072f, lip - .027f, .098f, .079f, paint, 13);
                band(lip - .027f, lip - .009f, .079f, .004f, paint, 13);
                band(lip - .009f, lip, .004f, .004f, black, 0);
            }
        }
        if (rear) {
            if (hatch) {
                V root{.10f, end.belt + .221f, base + .008f}, tip{-.48f, end.belt + .24f, base - .004f};
                V edge{0, .016f, 0};
                quad(root, tip, tip + edge, root + edge, face, black);
                box(root, V{.065f, .034f, .045f}, rubber);
            }
            // The high lip of the deck shades the recessed centre light strip.
            fascia(-.428f, .428f, h + .003f, h + .05f, .013f, black, 13);
            if (!suv)
                fascia(-.428f, .428f, h + .027f, h + .043f, .022f, red, 14, .91f);
            fascia(-.29f, .29f, h - .246f, h - .057f, .009f, paint * .66f, 13);
            fascia(-.29f, .29f, h - .072f, h - .057f, .017f, chrome * .68f, 9);
            for (float e : {-1.f, 1.f}) {
                fascia(.56f * e, .568f * e, lip + .022f, h - .042f, .012f, paint * .22f);
                fascia(.397f * e, .488f * e, h - .068f, h - .055f, .016f, chrome, 9);
            }
        } else {
            fascia(-.525f, .525f, sill + .085f, h - .04f, .016f, black);
            if (suv) {
                for (int i = -12; i <= 12; ++i)
                    fascia(.041f * i - .005f, .041f * i + .005f, sill + .102f, h - .048f, .023f,
                           chrome * .54f, 9);
            } else
                for (int i = 0; i < 6; i++)
                    fascia(-.514f, .514f, h - .045f * i - .055f, h - .045f * i - .049f, .024f,
                           chrome * .47f, 9);
        }
        for (float sign : {-1.f, 1.f}) {
            // Arcing LED blades and reflector lenses taper into the quarters.
            auto blade = [&](float x0, float x1, float top, float bottom, float depth, V color, int mat,
                             float energy = 0.f) {
                auto corner = [&](float a, float v) {
                    float f = std::min(a, 1.f);
                    float turn = (a - f) * 2.5f;
                    float lens = .041f + smooth(f * 3.f) * (suv ? .10f : .076f);
                    float y = h + .026f + v * lens * (1.f - .88f * turn) +
                              .011f * f * f - .024f * sin(3.141593f * f) + .068f * turn;
                    // Fold the lens around the corner and taper the light
                    // bar back into the flank instead of ending in mid-air.
                    float t = end.station - s * turn * (suv ? .46f : .39f);
                    float edge = width(t, y) + depth * 1.36f;
                    float x = .418f + (edge - .418f) * f;
                    return skin(sign * x, y, t) + face * depth * (1.f - turn);
                };
                int n = int((x1 - x0) * 16) + 1;
                for (int k = 0; k < n; k++) {
                    float a = x0 + (x1 - x0) * k / n, b = x0 + (x1 - x0) * (k + 1) / n;
                    quad(corner(a, top), corner(b, top), corner(b, bottom), corner(a, bottom), face, color,
                         mat, energy);
                }
            };
            blade(0, 1.4f, .56f, -.57f, .014f, rear ? V{.34f, .027f, .03f} : black, 9);
            blade(0, 1.375f, .42f, .25f, .022f, rear ? red : white, 14, rear ? 2.2f : 3.f);
            blade(.33f, 1.26f, -.29f, -.395f, .022f, rear ? red : white, 14, rear ? .85f : 1.f);
            int lenses = suv ? 3 : wagon ? 5 : 6;
            for (int i = 0; i < lenses; i++) {
                float t = .427f + i * .475f / lenses;
                blade(t, t + .266f / lenses, .12f, -.185f, .022f, rear ? red : white, 14,
                      rear ? .72f : 4.8f);
            }
            float lo = sill + (rear ? .125f : .106f);
            fascia(sign * .591f, sign * .81f, lo, lo + (rear ? .068f : .138f), rear ? .069f : .023f, black,
                   13);
            fascia(sign * .613f, sign * .793f, lo + .039f, lo + .055f, rear ? .075f : .028f,
                   rear ? red : chrome, rear ? 14 : 9, .48f);
            if (rear) {
                for (int k = 0; k < 3; k++) {
                    float u = .21f + k * .085f;
                    fascia(sign * u, sign * (u + .012f), sill + .036f, sill + .084f, .072f, chrome * .35f, 9);
                }
            } else
                fascia(sign * .613f, sign * .793f, lo + .079f, lo + .093f, .029f, chrome * .74f, 9);
        }
        // Inset emblem with a bright metal rim.
        for (int j = 0; j < 16; j++) {
            auto badge = [&](int i, float r) -> V {
                float a = i * 22.5f * rad;
                return V{r * cos(a), h + .017f + r * sin(a) * .78f, s * 2.426f};
            };
            quad(badge(j, .054f), badge(j + 1, .054f), badge(j + 1, .041f), badge(j, .041f), face, chrome, 9);
            quad(badge(j, .041f), badge(j + 1, .041f), badge(0, 0), badge(0, 0), face, black, 13);
        }
        fascia(-.036f, .036f, h + .010f, h + .024f, .039f, chrome, 9);
        fascia(-.205f, .205f, h - .221f, h - .084f, .031f, black);
        fascia(-.197f, .197f, h - .214f, h - .093f, .034f, white);
        // Embossed registration characters, 3 by 5 cells, with a top band.
        const int digits[] = {075557, 026227, 071747, 071717, 055711, 074717, 074757, 071222, 075757, 075717};
        int number = int(1000 * simd_dot(paint, V{.75f, .43f, .17f}));
        const int glyphs[] = {digits[1],
                              suv ? 074717 : 074747,
                              075746,
                              075644,
                              digits[(number / 100) % 10],
                              digits[(number / 10) % 10],
                              digits[number % 10]};
        fascia(-.185f, .185f, h - .114f, h - .104f, .037f, glass);
        for (int i = 0; i < 7; i++) {
            int bits = glyphs[i];
            for (int j = 0; j < 15; j++)
                if (bits & (1 << j)) {
                    float u = s * ((i - 3) * .051f + .012f * (1 - j % 3));
                    float b = h - .201f + .015f * (j / 3);
                    fascia(u - .006f, u + .006f, b, b + .015f, .038f, glass);
                }
        }
    }

    for (auto &entry : weld) {
        const auto &ids = entry.second;
        auto normal = [&](size_t i) -> V { return {vertices[i + 4], vertices[i + 5], vertices[i + 6]}; };
        std::vector<V> corrected;
        corrected.reserve(ids.size());
        for (size_t i : ids) {
            V n = normal(i), sum{};
            for (size_t j : ids)
                if (vertices[i + 3] == vertices[j + 3] && simd_dot(n, normal(j)) > .63f)
                    sum += normal(j);
            corrected.push_back(simd_normalize(sum));
        }
        for (size_t i = 0; i < ids.size(); i++)
            for (int component = 0; component < 3; component++)
                vertices[ids[i] + 4 + component] = corrected[i][component];
    }
}

// Distant parked cars occupy only a few dozen pixels. Cluster coincident
// parts of the detailed shell, retaining each surviving face's materials,
// wheel pivots and shading normals. Moving vehicles keep full detail.
static std::vector<float> parkedCarMesh(const std::vector<float> &car) {
    std::unordered_map<int, F4> bins;
    auto cell = [](const float *p) {
        int x = lroundf(p[0] * 9), y = lroundf(p[1] * 10), z = lroundf(p[2] * 8);
        return x + 64 * y + 4096 * z + (p[8] > 0 ? 1 << 20 : 0);
    };
    for (size_t i = 0; i < car.size(); i += 16) {
        const float *p = car.data() + i;
        bins[cell(p)] += F4{p[0], p[1], p[2], 1};
    }
    std::vector<float> out;
    for (size_t i = 0; i < car.size(); i += 48) {
        const float *p = car.data() + i;
        V q[3];
        for (int j = 0; j < 3; ++j) {
            F4 b = bins.at(cell(p + 16 * j));
            q[j] = b.xyz / b.w;
        }
        if (simd_length_squared(simd_cross(q[1] - q[0], q[2] - q[0])) < 1.e-10f)
            continue;
        for (V x : q) {
            out.insert(out.end(), {x.x, x.y, x.z});
            out.insert(out.end(), p + 3, p + 16);
            p += 16;
        }
    }
    return out;
}
