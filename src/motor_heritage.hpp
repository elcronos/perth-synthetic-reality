#pragma once
#include "motor_world.hpp"
#include "motor_riverside.hpp"
#include "drive_signs.hpp"

namespace motor {
// A local drawing plane, measured in metres along each OSM wall. Positive
// depth faces the street. Ornament and colours are estimated from the photos
// credited in references/ATTRIBUTION.md.
struct Masonry {
    std::vector<float> &out;
    V origin, front, up{0, 1, 0}, right = simd_cross(up, front);
    V cream{.88f, .821f, .691f}, ink{.067f, .081f, .083f}, stone{.683f, .588f, .475f};
    V bronze{.70f, .487f, .205f}, pane{.12f, .158f, .189f}, tiles{.43f, .185f, .115f};
    int glazing = 3;
    V at(float x, float y, float z) { return origin + right * x + up * y + front * z; }
    void quad(V a, V b, V c, V d, V facing, V color, int mat = 0) {
        V n = simd_cross(c - a, d - b);
        if (simd_length_squared(n) < 1.e-14f)
            return;
        n = simd_normalize(simd_dot(n, facing) < 0 ? -n : n);
        auto vertex = [&](V p) {
            V q = p - origin;
            float u = simd_dot(q, std::abs(simd_dot(n, right)) > .7f ? front : right);
            out.insert(out.end(), {p.x, p.y, p.z, float(mat), n.x, n.y, n.z, 0, u, q.y, 0, 0, color.x,
                                   color.y, color.z, 0});
        };
        vertex(a);
        vertex(b);
        vertex(c);
        if (simd_any(a != d)) {
            vertex(c);
            vertex(d);
            vertex(a);
        }
    }
    void panel(float x, float y, float z, float w, float h, V c, int m = 0) {
        V a = at(x - w * .5f, y, z), u = w * right, v = h * up;
        quad(a, a + u, a + u + v, a + v, front, c, m);
    }
    void box(float x, float y, float z, float w, float h, float depth, V c, int m = 0) {
        V p = at(x, y + h * .5f, z - depth * .5f);
        V axes[] = {right * w * .5f, up * h * .5f, front * depth * .5f};
        for (int k = 0; k < 3; k++)
            for (float s : {-1.f, 1.f}) {
                V n = axes[k] * s, l = axes[(k + 1) % 3], t = axes[(k + 2) % 3];
                quad(p + n - l - t, p + n + l - t, p + n + l + t, p + n - l + t, n, c, m);
            }
    }
    void shaft(float x, float y, float z, float h, float r, float cap, V c, int n = 8, int m = 0) {
        auto ray = [&](int i) {
            float a = i * 2 * M_PI / n;
            return right * cos(a) + front * sin(a);
        };
        V p = at(x, y, z), q = p + up * h;
        for (int i = 0; i < n; i++) {
            V a = ray(i), b = ray(i + 1);
            quad(p + r * a, p + r * b, q + cap * b, q + cap * a, a + b, c, m);
        }
    }
    void globe(float x, float y, float z, float radius) {
        size_t first = out.size();
        for (int i = -3; i < 3; i++) {
            float a = i * M_PI / 6, b = (i + 1) * M_PI / 6;
            shaft(x, y + radius * sinf(a), z, radius * (sinf(b) - sinf(a)),
                  radius * cosf(a), radius * cosf(b), {1.f, .951f, .822f}, 10, 14);
        }
        for (size_t i = first + 7; i < out.size(); i += 16)
            out[i] = .72f;
    }
    void inscription(NSString *text, float x, float y, float z, float width, float cap, V c) {
        drive::lettering(text, x, y, width, cap, [&](V a, V b, V d, V e) {
            auto to = [&](V v) { return at(v.x, v.y, z); };
            // Letter contours include triangular end caps.
            if (simd_all(a == b)) {
                a = e;
                e = b;
            }
            if (simd_all(d == e))
                e = a;
            quad(to(a), to(b), to(d), to(e), front, c);
        });
    }
    // A semicircular fanlight and deep, individually shaded stone voussoirs.
    void arch(float x, float spring, float z, float r, float thickness, float depth, V c, bool glass = true) {
        auto point = [&](int i, float radius, float d) {
            float a = i * M_PI / 12;
            return at(x + radius * cos(a), spring + radius * sin(a), d);
        };
        for (int i = 0; i < 12; i++) {
            V a = point(i, r, z), b = point(i + 1, r, z), p = point(i, r, z - depth),
              q = point(i + 1, r, z - depth);
            quad(a, b, point(i + 1, r + thickness, z), point(i, r + thickness, z), front,
                 c * (.94f + .014f * (i * 7 % 6)));
            quad(p, q, b, a, at(x, spring, z) - a, c * .68f);
            if (glass)
                quad(at(x, spring, z - depth), p, q, at(x, spring, z - depth), front, pane, glazing);
        }
    }
    void window(float x, float y, float r, float h, float z, V surround, bool arched = true) {
        panel(x, y, z, r * 2, h, pane, glazing);
        if (arched)
            arch(x, y + h, z + .125f, r, .15f, .125f, surround);
        else
            box(x, y + h, z + .15f, r * 2 + .4f, .15f, .21f, surround);
        box(x, y - .102f, z + .17f, r * 2 + .46f, .135f, .22f, surround);
        for (float s : {-1.f, 1.f})
            box(x + s * (r + .068f), y, z + .125f, .136f, h, .21f, surround);
        panel(x, y, z + .024f, .045f, h, surround * .86f);
        panel(x, y + h * .74f, z + .026f, r * 2, .056f, surround * .86f);
    }
    void column(float x, float y, float z, float h, float r, V c) {
        shaft(x, y, z, .21f, r * 1.43f, r, c);
        shaft(x, y + .21f, z, h - .43f, r, r * .85f, c);
        shaft(x, y + h - .22f, z, .22f, r * .86f, r * 1.47f, c);
        box(x, y + h - .08f, z + r * 1.42f, r * 2.84f, .11f, r * 2.84f, c);
    }
    void pediment(float x, float y, float w, float h, V c) {
        V a = at(x - w * .5f, y, .51f), b = a + right * w, p = at(x, y + h, .51f);
        quad(a, b, p, a, front, c * .86f, 25);
        for (V end : {a, b}) {
            V u = end + front * .11f, v = p + front * .11f;
            quad(u, v, v + up * .17f, u + up * .17f, front, c);
            quad(u + up * .17f, v + up * .17f, v + up * .17f - front * 1.6f, u + up * .17f - front * 1.6f, up,
                 c);
        }
        box(x, y - .18f, .67f, w + .45f, .23f, .8f, c);
    }
    void eaves(float width, float height, float depth, V col) {
        V a = at(-.14f, height, .47f), b = a + right * (width + .28f);
        V slope = up * (depth * .49f) - front * depth;
        quad(a, b, b + slope, a + slope, up, col, 10);
        for (float x : {0.f, width}) {
            V p = at(x, height, .47f);
            quad(p, p + slope, p - depth * front, p, right * (x > 0 ? 1.f : -1.f), stone, 25);
        }
        box(width * .5f, height - .23f, .48f, width + .34f, .23f, .67f, cream);
    }
};

inline void heritage(std::vector<float> &mesh, const World &world, int style, V a, V b, V normal) {
    normal = simd_normalize(normal);
    V right = simd_cross(V{0, 1, 0}, normal);
    if (simd_dot(b - a, right) < 0)
        std::swap(a, b);
    // Restore the 1.83 m return on William Street, omitted by the minimum
    // length filter between the entrance and the long wall of way 147958698.
    if (style == 5 && normal.x > .7f && std::abs(a.x - 407.6825f) < .1f) {
        a.x = 406.8319f;
        a.z = -1228.5725f;
        right = simd_normalize(V{b.x - a.x, 0, b.z - a.z});
        normal = simd_cross(right, V{0, 1, 0});
    }
    float w = simd_dot(b - a, right), mid = w * .5f;
    if (w < 2 || style < 2 || style > 5)
        return;
    // Independent ground samples keep each mapped segment level on sloping streets.
    V foot = a;
    foot.y = .5f * (world.height(a.x, a.z) + world.height(b.x, b.z));
    // Parliament House keeps one floor level along its whole front, and one storey in the middle of it.
    // street_landmarks.hpp has the upper floor, which stands back, and the rest of the building.
    const bool loggia = style == 3 && w > 40;
    if (style == 3)
        foot.y = world.height(-776.6f, -937.6f);
    Masonry m{mesh, foot, normal};
    V pale = m.cream, red{.555f, .224f, .145f}, iron{.082f, .103f, .103f};
    float H = style == 2 ? 9.25f : loggia ? 6.9f : style == 3 ? 11.55f : style == 4 ? 11.95f : 11.45f;
    V facade = style == 2   ? red
               : style == 3 ? V{.75f, .708f, .63f}
               : style == 4 ? V{.787f, .66f, .493f}
                            : red * 1.03f;
    m.box(mid, -1.34f, .094f, w, H + 1.34f, .16f, facade, 25);
    m.box(mid, style == 3 ? -4.2f : -1.6f, .176f, w, style == 3 ? 4.6f : 2.f, .221f, facade * .68f, 25);
    m.box(mid, H - .35f, .45f, w + .08f, .35f, .63f, pale);
    auto bays = [&](float pitch) { return std::max(1, int(std::round(w / pitch))); };
    auto ground = [&](float x, float z) {
        V p = m.at(x, 0, z);
        return world.height(p.x, p.z) - foot.y;
    };
    riverside::Planting garden{{mesh}};
    auto hedge = [&](float x, float z, float width, float h) {
        int count = std::max(2, int(width * 2.13f));
        for (int j = 0; j < count; j++) {
            float u = x + width * ((j + .5f) / count - .5f), y = ground(u, z);
            float v = z + .067f * sinf(7.5f * j);
            V green = V{.39f, .485f, .192f} * (.91f + .16f * sinf(8.25f * u));
            garden.shrub(m.at(u, y - .045f, v), .58f, h, green, 26);
        }
    };
    if (style == 2) {
        // Wellington Street: double arcade in red brick, striped piers, a
        // projecting pediment on the main pavilion and a corrugated canopy.
        bool street = normal.z > .72f && normal.x < -.23f;
        int n = bays(street ? 2.63f : 4.4f);
        float step = w / n;
        m.box(mid, 4.19f, .31f, w, .39f, .34f, pale);
        m.panel(mid, 6.54f, .111f, w, .15f, pale);
        for (int j = 0; j < n; j++) {
            float x = (j + .5f) * step;
            m.window(x, .83f, .655f, 2.24f, .17f, pale);
            m.window(x, 5.11f, .548f, 2.28f, .17f, pale);
            if (street) {
                for (int k = 0; k < 4; k++)
                    m.panel((j + (k + .5f) * .25f) * step, H, .138f, .26f, .43f, m.ink);
            }
        }
        if (!street)
            return;
        m.box(mid, H, .116f, w, .60f, .31f, pale);
        m.box(mid, H + .52f, .24f, w, .19f, .45f, pale);
        for (int i = 0; i <= n; i++)
            if (i % 4 == 0 || i == n) {
                float x = std::clamp(i * step, .25f, w - .25f);
                m.box(x, .41f, .36f, .42f, H - .42f, .35f, pale);
                for (int k = 1; k < 16; k++)
                    m.panel(x, .42f + k * .51f, .365f, .43f, .028f, m.stone * .7f);
                if (w > 20 && (i == 0 || i == n)) {
                    m.box(x, H, .25f, .62f, 1.45f, .74f, pale);
                    m.box(x, H + 1.36f, .39f, .91f, .22f, .93f, pale);
                }
            }
        if (w > 25 && a.x > 465 && a.x < 471) {
            // The rounded bay of way 8026162 is a series of short segments
            // that were filtered out of the main street wall list.
            V edge{495.265f, foot.y, -930.5002f};
            const Point bay[] = {{495.6336f, -930.3117f}, {495.2178f, -929.0808f}, {495.3785f, -927.8277f},
                                 {495.6809f, -927.2622f}, {495.9077f, -926.8519f}, {496.7393f, -926.2087f},
                                 {497.9394f, -925.9426f}, {499.2624f, -926.0978f}, {500.0279f, -926.6856f},
                                 {500.9162f, -927.8166f}, {502.0691f, -927.5838f}, {501.7383f, -926.4638f},
                                 {502.8439f, -925.8761f}};
            for (Point p : bay) {
                V end{p.x, foot.y, p.y}, delta = end - edge;
                float len = simd_length(delta);
                Masonry segment{mesh, edge, simd_cross(delta / len, m.up)};
                segment.box(len * .5f, -1, .11f, len + .11f, H + 1, .19f, red, 25);
                for (float h : {4.19f, H - .19f})
                    segment.box(len * .5f, h, .29f, len + .21f, .28f, .32f, pale);
                if (len > 1)
                    for (float h : {.72f, 5.19f})
                        segment.window(len * .5f, h, .283f, 2.45f, .17f, pale);
                edge = end;
            }
            m.pediment(mid, H + .21f, 10.2f, 2.3f, pale);
            // Gold-edged roundel and the cast scrolls on either side.
            V centre = m.at(mid, H + 1.10f, .556f);
            for (int j = 0; j < 24; j++) {
                auto spoke = [&](int i) {
                    float a = i * M_PI / 12;
                    return right * cosf(a) + m.up * sinf(a);
                };
                V u = spoke(j), v = spoke(j + 1);
                m.quad(centre, centre + .49f * u, centre + .49f * v, centre, normal, iron);
                m.quad(centre + .49f * u, centre + .59f * u, centre + .59f * v, centre + .49f * v, normal,
                       m.bronze);
            }
            m.inscription(@"W", mid, H + 1.13f, .591f, .67f, .41f, pale);
            for (float s : {-1.f, 1.f}) {
                m.arch(mid + s * 1.22f, H + .66f, .582f, .36f, .114f, .04f, iron, false);
                m.arch(mid + s * 2.03f, H + .58f, .582f, .20f, .108f, .04f, iron, false);
            }
        } else if (w > 8 && a.x > 495 && a.x < 549) {
            V p = m.at(0, 4.48f, .24f), q = m.at(0, 3.92f, 3.48f);
            m.quad(p, p + w * right, q + w * right, q, m.up, pale, 9);
            m.box(mid, 3.77f, 3.49f, w, .17f, .16f, pale);
            for (int j = 0; j <= n; j += 2)
                m.column(j * step, 0, 3.21f, 3.88f, .064f, iron);
        }
    } else if (style == 3) {
        // Harvest Terrace arcade. The recessed eastern and western wings
        // follow the distinct breaks in the mapped stone frontage.
        m.glazing = 0;
        m.pane = {.091f, .143f, .169f};
        int n = bays(w > 40 ? 4.1f : 3.52f);
        m.box(mid, 5.48f, .49f, w, .44f, .56f, pale);
        if (!loggia)
            m.box(mid, H - .77f, .30f, w, .17f, .34f, pale);
        for (int j = 0; j < n; j++) {
            float x = (j + .5f) * w / n;
            m.window(x, .51f, w > 40 ? 1.32f : .89f, 3.05f, .17f, pale);
            if (loggia)
                continue;
            m.window(x, 6.48f, .658f, 3.05f, .18f, pale, false);
            m.box(x, 9.72f, .462f, 2.11f, .22f, .37f, pale);
            for (float f : {-.32f, .32f})
                m.box(x + f * w / n, H - .81f, .45f, .34f, .47f, .42f, pale);
        }
        if (w > 40) {
            // Low limestone bollards along the garden, interrupted at the porticoes.
            hedge(mid, 1.38f, w - 9.8f, 1.17f);
            int posts = int((w - 9.8f) / 2.32f);
            float pitch = (w - 9.8f) / posts;
            for (int i = 0; i <= posts; i++) {
                float x = 4.9f + i * pitch, z = 3.82f, y = ground(x, z);
                if (i) {
                    garden.rush(m.at(x - .67f, ground(x - .67f, 2.72f), 2.72f), 1.32f);
                    garden.shrub(m.at(x - 1.56f, ground(x - 1.56f, 2.35f), 2.35f), .43f, .47f,
                                 {.485f, .505f, .287f}, 18);
                }
                m.box(x, y - .12f, z + .158f, .316f, .89f, .316f, pale);
                m.box(x, y + .76f, z + .19f, .38f, .08f, .38f, pale);
                m.shaft(x, y + .84f, z, .154f, .192f, .005f, pale, 8);
                if (!i)
                    continue;
                auto link = [&](float t) {
                    float u = x - pitch * t;
                    return m.at(u, ground(u, z) + .71f - 1.20f * t * (1.f - t), z);
                };
                for (int j = 0; j < 8; j++) {
                    V a = link(j / 8.f), b = link((j + 1) / 8.f), rise = m.up * .055f;
                    m.quad(a, b, b + rise, a + rise, normal, m.bronze);
                }
            }
            for (float x : {w * .5f / n, w - w * .5f / n}) {
                m.pediment(x, 5.95f, 4.82f, 1.24f, m.stone);
                for (float s : {-1.f, 1.f})
                    m.column(x + 1.67f * s, -.35f, .60f, 5.85f, .243f, pale);
            }
            for (int i = 0; i <= n; i++)
                m.box(i * w / n, 5.92f, .29f, .41f, H - 6.25f, .29f, pale);
        }
        if (w > 13 && !loggia) {
            m.eaves(w, H + .07f, 5.5f, m.tiles * .9f);
            m.box(mid, H + .048f, .12f, w, .92f, .32f, m.stone, 25);
            for (float x : {1.1f, w - 1.1f})
                m.box(x, H, -2.f, 1.13f, 3.15f, 1.2f, m.stone, 25);
        }
    } else if (style == 4) {
        bool south = normal.z > .82f;
        bool entry = south && a.x > 1337 && a.x < 1339;
        if (entry) {
            // The street selection omits these two western bays across the
            // forecourt. Use the remaining edges from OSM relation 18990831.
            auto wing = [&](float x, float z, float X, float Z) {
                heritage(mesh, world, 4, V{x, 0, z}, V{X, 0, Z}, simd_normalize(V{z - Z, 0, X - x}));
            };
            wing(1320.7225f, -321.4479f, 1328.9819f, -318.3208f);
            wing(1329.4827f, -319.6515f, 1338.4791f, -316.2472f);
            m.box(mid, H, .11f, w, 2.67f, .34f, facade, 25);
            m.pane = facade * .82f;
            m.glazing = 0;
            m.arch(mid, 3.23f, .98f, 2.03f, .562f, .81f, pale);
            m.arch(mid, 3.23f, .82f, 1.86f, .17f, .63f, pale * .87f, false);
            m.pane = m.ink * .66f;
            m.arch(mid, 3.32f, .37f, .65f, .109f, .146f, pale);
            m.column(mid, .39f, .54f, 2.07f, .153f, pale);
            m.shaft(mid, 9.91f, .77f, 7.5f, .056f, .032f, pale);
            for (int i = 0; i < 3; i++)
                m.box(mid, -.48f, 2.12f - .38f * i, 5.42f, .601f + .134f * i, 2.08f - .38f * i, pale);
            m.panel(mid, .37f, .17f, 4.06f, 2.88f, m.ink);
            for (float s : {-1.f, 1.f}) {
                hedge(mid + s * 4.64f, 3.48f, 5.82f, .83f);
                m.box(mid + s * 3.37f, 4.37f, .56f, .16f, .14f, .5f, m.bronze);
                m.globe(mid + s * 3.37f, 4.46f, .61f, .215f);
                m.column(mid + s * 2.32f, .39f, .641f, 2.84f, .31f, pale);
                // Open twin entrances and clipped standards in the forecourt.
                float door = mid + s * .965f, tree = mid + s * 3.38f;
                m.arch(door, 2.40f, .44f, .769f, .174f, .212f, pale);
                m.box(door + .847f * s, .39f, .44f, .175f, 2.01f, .213f, pale);
                m.panel(door, .395f, .223f, 1.54f, 2.01f, m.pane);
                m.shaft(tree, -.15f, 1.69f, .61f, .341f, .484f, pale, 12);
                m.shaft(tree, .46f, 1.69f, .09f, .50f, .50f, pale, 12);
                m.shaft(tree, .46f, 1.69f, 1.61f, .068f, .043f, iron);
                garden.shrub(m.at(tree, 1.54f, 1.69f), .85f, 1.07f, {.419f, .513f, .271f}, 82);
                garden.shrub(m.at(tree, .48f, 1.69f), .51f, .48f, {.29f, .37f, .15f}, 32);
                float urn = mid + s * 2.18f;
                m.shaft(urn, .39f, 1.12f, .43f, .23f, .32f, m.stone);
                garden.shrub(m.at(urn, .78f, 1.12f), .48f, .57f, {.39f, .51f, .19f}, 32);
            }
            for (float h : {6.14f, 9.8f}) {
                m.box(mid, h, .52f, w, .24f, .52f, pale);
                m.panel(mid, h + .25f, .156f, 8.81f, 2.41f, facade * .38f);
                for (int j = -3; j <= 3; j++) {
                    float x = mid + 1.26f * j;
                    m.panel(x, h + .25f, .176f, .75f, 2.41f, {.189f, .159f, .124f});
                    if (h < 9) {
                        m.panel(x, h + .25f, .206f, 1.25f, .46f, facade, 25);
                        m.box(x, h + .704f, .51f, 1.26f, .09f, .404f, pale);
                    }
                    m.column(x - .63f, h + .2f, .43f, 2.61f, .156f, pale);
                    if (h > 9)
                        m.arch(x, h + 2.67f, .58f, .48f, .164f, .36f, pale);
                }
                m.column(mid + 4.41f, h + .20f, .43f, 2.61f, .156f, pale);
            }
            m.eaves(w, H + 2.68f, 3.4f, m.tiles);
        } else if (south) {
            bool wing = a.x < 1324 || a.x > 1356;
            int n = 3;
            if (!wing) {
                m.glazing = 0;
                m.panel(mid, .41f, .147f, w, 4.f, facade * .43f, 25);
                m.panel(mid, 5.11f, .147f, w, 4.f, facade * .31f, 25);
                m.box(mid, 8.88f, 1.63f, w, .249f, 1.58f, pale);
            }
            for (int j = 0; j < n; j++) {
                float x = (j + .5f) * w / n;
                m.window(x, .83f, .52f, 2.15f, .19f, pale);
                m.window(x, 6.07f, .60f, 2.29f, .19f, pale, false);
                if (!wing) {
                    float radius = w / (2 * n) - .172f;
                    m.arch(x, 2.81f, 1.47f, radius, .21f, .62f, pale, false);
                    m.box(x - radius - .17f, 2.81f, 1.447f, .34f, 1.61f, .55f, facade, 25);
                    auto arc = [&](int i) {
                        float a = i * M_PI / 12;
                        return m.at(x + radius * cosf(a), 2.81f + radius * sinf(a), 1.45f);
                    };
                    for (int i = 0; i < 12; i++) {
                        V a = arc(i), b = arc(i + 1);
                        V cap = m.up * (m.origin.y + 4.42f);
                        m.quad(a, b, b + cap - m.up * b.y, a + cap - m.up * a.y, normal, facade, 25);
                    }
                    m.column(j * w / n, .30f, 1.17f, 2.56f, .203f, pale);
                    m.column(j * w / n, 5.21f, 1.06f, 3.8f, .085f, pale);
                }
            }
            if (!wing) {
                m.box(w, 2.81f, 1.447f, .34f, 1.61f, .55f, facade, 25);
                m.column(w, 5.21f, 1.06f, 3.8f, .085f, pale);
                m.column(w, .30f, 1.17f, 2.56f, .203f, pale);
                m.box(mid, 4.41f, 1.48f, w, .70f, 1.47f, facade, 25);
                for (int j = 0; j < int(w * 4); j++)
                    m.box((j + .5f) * .25f, 5.12f, 1.26f, .077f, 1.04f, .089f, pale);
                m.box(mid, 6.11f, 1.29f, w, .119f, .14f, pale);
                V p = m.at(0, 9.11f, 1.56f), q = m.at(0, H + .15f, .114f);
                m.quad(p, p + right * w, q + right * w, q, m.up, m.tiles, 10);
            } else {
                m.eaves(w, H + .03f, 3.9f, m.tiles);
                m.box(mid, H, -1.84f, 1.1f, 3.65f, 1.17f, m.tiles, 25);
            }
        } else {
            int n = bays(3.94f);
            for (int i = 0; i < n; i++)
                for (int j = 0; j < 3; j++)
                    m.window((i + .5f) * w / n, 1.06f + 3.65f * j, .52f, 1.97f, .17f, pale, false);
        }
    } else {
        // Great Western Hotel, now the Brass Monkey. Mitred verandahs turn
        // around the short diagonal entrance on the street corner.
        bool corner = w < 5, east = normal.x > .7f;
        if (w < 10 && !corner)
            return;
        int n = bays(3.17f);
        float left = corner ? -.77f
                     : east ? -.88f
                            : 0,
              span = w - left +
                     (corner  ? .97f
                      : !east ? .77f
                              : 0.f);
        for (int j = 0; j < n; j++) {
            float x = (j + .5f) * w / n;
            m.window(x, corner ? .08f : .84f, corner ? .91f : .62f, corner ? 2.46f : 1.74f, .15f, iron);
            m.window(x, 4.07f, .65f, 2.16f, .15f, pale, false);
            m.window(x, 8.19f, .58f, 1.98f, .15f, pale, false);
        }
        if (!corner) {
            m.eaves(w, H + .08f, 3.1f, m.tiles * .56f);
            m.box(mid, .69f, .206f, w, .092f, .12f, red * .67f);
            m.box(mid, H - 1.07f, .18f, w, .087f, .095f, pale);
            for (float x : {1.5f, w - 1.5f}) {
                m.box(x, H, -1.4f, .84f, 2.13f, .84f, red, 25);
                m.box(x, H + 2.12f, -1.31f, 1.02f, .156f, 1.02f, red * .75f);
            }
            if (east) {
                m.box(mid, H - .98f, .55f, 5.9f, 1.99f, 1.14f, red, 25);
                m.box(mid, H + 1.01f, .86f, 6.24f, .14f, 1.51f, iron);
                m.box(mid, H + .1f, .62f, 5.67f, .68f, .1f, iron);
                m.inscription(@"GREAT WESTERN HOTEL", mid, H + .46f, .65f, 5.35f, .40f, pale);
            }
        }
        for (int tier = 0; tier < 2; tier++) {
            float h = 3.77f + 3.89f * tier;
            m.box(left + span * .5f, h - .16f, 2.1f, span, .22f, 2.16f, pale);
            m.box(left + span * .5f, h - .37f, 2.11f, span, .20f, .175f, iron);
            m.box(left + span * .5f, h - .39f, 2.125f, span, .057f, .13f, m.bronze);
            for (float dh : {.15f, .92f})
                m.box(left + span * .5f, h + dh, 2.02f, span, .077f, .103f, iron);
            int rails = int(span / .243f);
            for (int j = 0; j < rails; j++) {
                float x = left + (j + .5f) * span / rails;
                m.panel(x, h + .12f, 2, .042f, .82f, iron);
                for (float s : {-1.f, 1.f}) {
                    V p = m.at(x, h + .31f, 2.006f), q = m.at(x + .131f * s, h + .61f, 2.006f);
                    m.quad(p, q, q + m.up * .084f, p + m.up * .084f, normal, iron);
                }
            }
            int columns = corner ? 1 : n;
            for (int j = 0; j <= columns; j++) {
                float x = left + j * span / columns;
                m.shaft(x, h - 3.93f, 1.956f, 3.68f, .058f, .048f, iron);
                m.shaft(x, h - .62f, 1.956f, .28f, .066f, .18f, m.bronze);
                if (!tier && !corner && j > 0 && j < columns && j % 2 == 1) {
                    size_t first = mesh.size();
                    m.box(x, h + .21f, 2.23f, .91f, 2.66f, .037f, {.887f, .079f, .068f}, 14);
                    for (size_t i = first + 7; i < mesh.size(); i += 16)
                        mesh[i] = .24f;
                    m.inscription(@"BRASS", x, h + 1.53f, 2.246f, .588f, .173f, pale);
                    m.inscription(@"MONKEY", x, h + 1.25f, 2.246f, .588f, .173f, pale);
                }
            }
        }
        if (corner) {
            m.shaft(mid, H - .36f, -1.34f, 2.47f, 1.87f, 1.87f, red, 16, 25);
            m.shaft(mid, H + 1.93f, -1.34f, .172f, 1.94f, 1.98f, pale, 16);
            m.window(mid, H + .08f, .407f, .985f, .54f, pale);
            for (int i = 0; i < 6; i++)
                m.panel(mid, H + .16f + .149f * i, .583f, .81f, .069f, iron);
            m.panel(mid, 0, .205f, 1.82f, 2.47f, iron * .48f);
            m.panel(mid, 2.47f, .212f, 1.82f, .074f, m.bronze);
            m.panel(mid, 2.48f, .215f, .065f, .94f, pale);
            for (int j = 0; j < 4; j++) {
                float a = j * M_PI / 8, b = (j + 1) * M_PI / 8;
                m.shaft(mid, H + 2.1f + 1.8f * sinf(a), -1.34f, 1.8f * (sinf(b) - sinf(a)), 1.96f * cosf(a),
                        std::max(.008f, 1.96f * cosf(b)), iron, 16, 9);
            }
            m.shaft(mid, H + 3.89f, -1.34f, .86f, .091f, .012f, m.bronze);
            // Clear drop screens across the corner balcony.
            m.panel(mid, 4.86f, 1.921f, span, 2.38f, {.251f, .279f, .31f}, 3);
            for (int i = -1; i <= 1; i++)
                m.box(mid + i * (span * .5f - .056f), 4.86f, 1.962f, .052f, 2.38f, .068f, m.bronze);
            for (float side : {-1.f, 1.f}) {
                float x = mid + side * (span * .5f - .14f);
                m.shaft(x, -.41f, 2.37f, 4.05f, .073f, .045f, iron);
                m.box(x, 3.32f, 2.43f, .83f, .073f, .12f, m.bronze);
                for (int j = -1; j <= 1; j++) {
                    float u = x + .386f * j, h = j ? .21f : .53f;
                    m.shaft(u, 3.35f, 2.37f, h, .036f, .087f, iron);
                    m.globe(u, 3.52f + h, 2.37f, .187f);
                }
            }
            m.box(mid, 4.25f, 2.21f, 3.72f, .71f, .13f, iron);
            m.inscription(@"BRASS MONKEY", mid, 4.63f, 2.226f, 3.4f, .31f, pale);
        }
    }
}

// State War Memorial, OSM way 51138412. The long axis points towards the
// approach through Kings Park. Keep the stepped precinct level on the bluff.
inline void memorial(std::vector<float> &mesh, const World &world) {
    V origin{-977.523f, 0, 93.355f}, front = simd_normalize(V{-15.016f, 0, -4.7793f});
    V approach = origin + front * 7.66f;
    origin.y = world.general(approach.x, approach.z) ? world.streets->ground.surface(approach.x, approach.z) - .02f
                                                     : world.height(approach.x, approach.z);
    Masonry m{mesh, origin, front};
    const V granite{.655f, .643f, .607f}, dressed{.600f, .594f, .567f}, white{.700f, .705f, .690f};
    m.box(0, -7.5f, 4.75f, 14.2f, 8.96f, 12.46f, granite, 25);
    for (int i = 0; i < 7; i++) {
        float top = .26f + .2f * i;
        m.box(0, -1.31f, 7.73f - .40f * i, 12.06f, top + 1.31f, .48f, dressed);
    }
    for (float s : {-1.f, 1.f}) {
        m.box(s * 6.59f, -2.f, 6.82f, 1.12f, 4.54f, 2.19f, granite, 25);
        m.box(s * 6.59f, 2.52f, 6.89f, 1.19f, .14f, 2.27f, dressed);
        // Bronze wreaths centred on the two side blocks: two branches of laurel that rise from a bow and meet at the top.
        V centre = m.at(s * 6.59f, 1.85f, 6.834f);
        const V dark{.235f, .205f, .115f};
        auto leaf = [&](V root, V way, float length, float broad, float shade) {
            V side = simd_cross(front, way), tip = root + way * length + front * .010f, spine = root + way * length * .45f + front * .034f;
            m.quad(root, spine + side * broad - front * .022f, tip, spine, front, dark * shade);
            m.quad(root, spine, tip, spine - side * broad - front * .022f, front, dark * shade * .86f);
        };
        for (float half : {-1.f, 1.f})
            for (int i = 0; i < 13; i++) {
                float angle = -1.5708f + half * (.17f + i * .222f);
                V radial = m.right * cosf(angle) + m.up * sinf(angle);
                V along = (m.up * cosf(angle) - m.right * sinf(angle)) * half;
                V stem = centre + radial * .295f + front * .012f;
                for (int k = 0; k < 3; k++) { // the inner leaf, the outer one, and the one on top of them
                    float out = k == 0 ? -.80f : k == 1 ? .80f : .10f;
                    leaf(stem + front * (.006f * k) + along * (.018f * k), simd_normalize(along + radial * out), k == 2 ? .098f : .110f, .023f, .86f + .07f * float((i * 5 + k * 3) % 5));
                }
            }
        for (float half : {-1.f, 1.f}) { // the bow with its two ends
            V foot = centre - m.up * .300f + front * .030f;
            leaf(foot, simd_normalize(m.right * half + m.up * .35f), .120f, .036f, 1.15f);
            leaf(foot, simd_normalize(m.right * half * .55f - m.up), .150f, .024f, 1.05f);
        }
        m.shaft(s * 5.98f, 1.43f, .85f, 13.56f, .077f, .055f, white, 12);
        m.shaft(s * 5.98f, 14.94f, .85f, .142f, .107f, .082f, m.bronze, 8, 9);
        // A draped return of cloth between the hoist and the free edge.
        auto cloth = [&](float u, float v) {
            float drop = s > 0 ? 1.13f : 1.93f, wind = s > 0 ? 2.21f : .88f;
            return m.at(5.98f * s + u * (wind + .14f * v),
                        14.92f - drop * u - 1.32f * v - .23f * sinf(3.14f * u),
                        .88f + .121f * sinf(13 * u + v));
        };
        for (int i = 0; i < 24; i++)
            for (int j = 0; j < 12; j++) {
                float u = i / 24.f, v = j / 12.f;
                V c{.069f, .105f, .209f};
                if (i < 12 && j < 6) {
                    if (i == 5 || i == 6 || j == 2 || j == 3)
                        c = {.72f, .154f, .163f};
                    else if (i / 2 == j || i / 2 == 5 - j)
                        c = white;
                } else if (s > 0 && std::hypot(i - 17.5, j - 5.5) < 3.5)
                    c = m.bronze;
                m.quad(cloth(u, v), cloth(u + 1 / 24.f, v), cloth(u + 1 / 24.f, v + 1 / 12.f),
                       cloth(u, v + 1 / 12.f), front, c);
            }
    }
    // Broad stone plinth and a thirteen-course, gently tapered obelisk.
    float height = 1.46f;
    for (int j = 0; j < 4; j++) {
        float w = 5.18f - .60f * j;
        m.box(0, height, w * .5f, w, .42f, w, dressed);
        height += .42f;
    }
    m.box(0, height, 1.44f, 2.88f, 1.93f, 2.88f, granite, 25);
    m.box(0, height + 1.9f, 1.49f, 2.98f, .41f, 2.98f, dressed);
    m.box(0, height + .092f, 1.49f, 1.77f, 1.47f, .072f, m.ink);
    m.inscription(@"IN REMEMBRANCE OF", 0, height + 1.26f, 1.505f, 1.57f, .139f, m.bronze);
    m.inscription(@"MEN OF THIS STATE", 0, height + 1.04f, 1.505f, 1.57f, .139f, m.bronze);
    m.inscription(@"THE GREAT WAR", 0, height + .653f, 1.505f, 1.44f, .162f, m.bronze);
    m.inscription(@"1914 – 1918", 0, height + .399f, 1.505f, 1.22f, .128f, m.bronze);
    auto course = [&](float y, float h, float low, float high, V c) {
        for (int i = 0; i < 4; i++) {
            V n = i % 2 ? m.right : front;
            if (i >= 2)
                n = -n;
            V tangent = simd_cross(m.up, n);
            V p = origin + y * m.up, q = p + h * m.up;
            m.quad(p + (n - tangent) * low, p + (n + tangent) * low, q + (n + tangent) * high,
                   q + (n - tangent) * high, n, c, 25);
        }
    };
    for (int j = 0; j < 13; j++) {
        float h = 5.45f + .9f * j, lo = 1.28f - .054f * j, hi = lo - .054f;
        course(h, .873f, lo, hi, granite * (.85f + .018f * (j * 7 % 9)));
        course(h + .873f, .027f, hi, hi, m.ink);
    }
    course(17.15f, .38f, .581f, .001f, dressed);
    auto cross = [&](float l, float r, float b, float t, float z, V color) {
        auto p = [&](float x, float y) { return m.at(x, y, z - (y - 5.45f) * .06f); };
        m.quad(p(l, b), p(r, b), p(r, t), p(l, t), front, color);
    };
    cross(-.205f, .205f, 5.55f, 11.02f, 1.361f, dressed);
    cross(-.748f, .748f, 9.23f, 9.79f, 1.374f, dressed);
    cross(-.068f, .068f, 6.03f, 10.8f, 1.462f, m.ink);
    cross(-.624f, .624f, 9.44f, 9.58f, 1.474f, m.ink);
    for (float s : {-1.f, 1.f}) {
        auto point = [&](float t) {
            return m.at(s * (5.21f + .63f * t), 1.46f - 1.21f * t, 4.46f + 3.25f * t);
        };
        for (int i = 0; i <= 20; i++) {
            float t = i / 20.f;
            V p = point(t), delta = p - origin;
            m.shaft(simd_dot(delta, m.right), delta.y - .18f, simd_dot(delta, front), 1.32f,
                    i % 20 ? .031f : .061f, .031f, white, 6);
            if (i == 20)
                continue;
            for (float h : {.16f, 1.05f}) {
                V a = p + h * m.up, b = point(t + .05f) + h * m.up;
                m.quad(a, b, b + m.up * .083f, a + m.up * .083f, m.right * s, white);
            }
        }
    }
    // The centre of the flight bows out towards the approach.
    for (int i = 0; i < 7; i++) {
        float top = .26f + .2f * i, z = 7.73f - .40f * i;
        auto nose = [&](int k) {
            float t = k / 12.f;
            return m.at(t * (2.69f - .097f * i), top + .004f, z + .61f * (1.f - t * t));
        };
        for (int j = -12; j < 12; j++) {
            V a = nose(j), b = nose(j + 1), rise = m.up * .202f;
            m.quad(a - rise, b - rise, b, a, front, dressed);
            m.quad(a, b, b - front * .46f, a - front * .46f, m.up, dressed * 1.05f);
        }
    }
    // White palisade on the front terrace, with a bowed central inscription.
    auto edge = [&](float x) { return 4.45f + .64f * smooth((2.77f - std::abs(x)) / 2.25f); };
    for (int i = 0; i < 85; i++) {
        float x = (i - 42) * .143f, z = edge(x);
        m.shaft(x, 1.46f, z, 1.215f, i % 14 ? .03f : .059f, .03f, white, 6);
        m.shaft(x, 2.675f, z, .118f, .047f, .003f, white, 6);
        if (i % 14 == 0) {
            m.shaft(x, 1.46f, z, 1.31f, .069f, .064f, white);
            m.shaft(x, 2.77f, z, .128f, .097f, .005f, white);
        }
        if (i == 84)
            continue;
        for (float y : {1.64f, 2.29f, 2.54f}) {
            V p = m.at(x, y, z), q = m.at(x + .143f, y, edge(x + .143f));
            m.quad(p, q, q + m.up * .085f, p + m.up * .085f, front, white);
        }
    }
    m.box(0, 1.247f, 6.02f, 5.53f, .513f, 1.02f, granite);
    m.inscription(@"LEST WE FORGET", 0, 1.512f, 6.042f, 4.57f, .297f, m.cream);
}
} // namespace motor

#include "motor_wellington.hpp"
