#pragma once
#include "street_pack.hpp"

// One bitmap alphabet for every sign in the city: shop names, street plates and bus destinations.
// street_app.hpp draws the atlas once at launch. Text itself is two triangles per letter.
namespace street {
struct Font {
    struct Glyph { float u0 = 0, v0 = 0, u1 = 0, v1 = 0, advance = 0, left = 0, width = 0; };
    static constexpr int size = 1024, cell = 64;
    static constexpr float cap = 34, base = 47; // pixels: capital height, and baseline from the cell's top
    Glyph glyphs[256]{};                       // Latin-1
    std::vector<uint8_t> pixels;

    static std::vector<unsigned char> latin(const std::string &s) {
        std::vector<unsigned char> out;
        for (size_t i = 0; i < s.size(); ++i) {
            unsigned char c = (unsigned char)s[i];
            if (c < 0x80) out.push_back(c);
            else if (c < 0xe0 && i + 1 < s.size()) out.push_back((unsigned char)(((c & 31) << 6) | (s[++i] & 63)));
            else if (c < 0xf0 && i + 2 < s.size()) {
                int k = ((c & 15) << 12) | ((s[i + 1] & 63) << 6) | (s[i + 2] & 63);
                out.push_back(k == 0x2019 || k == 0x2018 ? '\'' : k == 0x2013 || k == 0x2014 ? '-' : k < 256 ? (unsigned char)k : '?');
                i += 2;
            }
        }
        return out;
    }
    // The blackletter alphabet of London Court goes into the last rows of the sheet. Its letters stand at codes that
    // Latin-1 leaves to control characters: gothic() turns ordinary text into them.
    void addGothic(const Pack &pack) {
        auto codes = pack.get<uint8_t>("codes"), cells = pack.get<uint8_t>("cells");
        auto advance = pack.get<float>("advance");
        for (size_t k = 0; k < codes.rows; ++k) {
            size_t slot = 256 - codes.rows + k, x = slot % 16 * cell, y = slot / 16 * cell;
            for (size_t j = 0; j < cell; ++j) memcpy(&pixels[(y + j) * size + x], cells[k] + j * cell, cell);
            float a = advance[k][0], w = std::min(a + 6.f, cell - 6.f);
            glyphs[codes[k][0]] = {(x + 1.f) / size, float(y) / size, (x + 1.f + w) / size, float(y + cell) / size, a, -3, w};
        }
    }
    static std::string gothic(const std::string &s) {
        static const char marks[] = "&'.-";
        std::string out;
        for (char c : s) {
            if (c >= 'A' && c <= 'Z') out += char(c - 'A' + 1);
            else if (c >= 'a' && c <= 'z') { out += char(0xc2); out += char(0x80 + c - 'a'); }
            else if (const char *k = strchr(marks, c)) out += char(27 + (k - marks));
            else out += c;
        }
        return out;
    }
    // Width at a capital height of one.
    float measure(const std::string &s) const {
        float w = 0;
        for (auto c : latin(s)) w += glyphs[c].advance / cap;
        return w;
    }
    // anchor 0 starts at p, .5 centres on it, 1 ends at it. The text faces right x up.
    void write(Mesh &out, const std::string &s, V p, V right, V up, float height, V colour, float glow = 0,
               float anchor = .5f, float most = 1e9f, float kind = Text) const {
        float w = measure(s) * height, squeeze = std::min(1.f, most / std::max(w, 1e-3f)), k = height / cap;
        V n = simd_cross(right, up), at = p - right * (w * squeeze * anchor);
        for (auto c : latin(s)) {
            const Glyph &g = glyphs[c];
            if (g.width > 0) {
                V a = at + right * (g.left * k * squeeze) - up * ((cell - base) * k), r = right * (g.width * k * squeeze), h = up * (cell * k);
                auto put = [&](V q, float u, float v) {
                    out.push_back({q.x, q.y, q.z, kind, n.x, n.y, n.z, glow, u, v, 0, 0, colour.x, colour.y, colour.z, 0});
                };
                put(a, g.u0, g.v1); put(a + r, g.u1, g.v1); put(a + r + h, g.u1, g.v0);
                put(a, g.u0, g.v1); put(a + r + h, g.u1, g.v0); put(a + h, g.u0, g.v0);
            }
            at += right * (g.advance * k * squeeze);
        }
    }
    // The hands of a street clock, which tell the time in the simulation. Here both stand at twelve and uv holds each
    // point's place from the middle of the dial, seen from the front: the vertex shader turns them to the hour.
    static constexpr float HourHand = -91, MinuteHand = -92; // written in place of a letter's glow
    static void hands(Mesh &out, V centre, V n, float r, V colour) {
        const V right{n.z, 0, -n.x}, up{0, 1, 0};
        auto hand = [&](float code, std::initializer_list<P> shape, float proud) { // heights and half widths, from the tail to the tip
            for (auto a = shape.begin(), b = a + 1; b != shape.end(); ++a, ++b) {
                const P q[] = {{-a->y, a->x}, {a->y, a->x}, {b->y, b->x}, {-b->y, b->x}};
                for (int k : {0, 1, 2, 0, 2, 3}) {
                    P o = q[k] * r;
                    V p = centre + right * o.x + up * o.y + n * proud;
                    out.push_back({p.x, p.y, p.z, Text, n.x, n.y, n.z, code, o.x, o.y, 0, 0, colour.x, colour.y, colour.z, 0});
                }
            }
        };
        hand(HourHand, {P{-.14f, .034f}, P{.32f, .026f}, P{.38f, .066f}, P{.55f, .001f}}, 0);
        hand(MinuteHand, {P{-.18f, .024f}, P{.62f, .016f}, P{.67f, .036f}, P{.86f, .001f}}, .006f);
    }
};
} // namespace street
