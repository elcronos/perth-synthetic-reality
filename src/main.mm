// Perth | native Metal renderer and interactive flight viewer
#import <AppKit/AppKit.h>
#import <Metal/Metal.h>
#import <QuartzCore/CAMetalLayer.h>
#include <SDL.h>
#include <turbojpeg.h>
#include <atomic>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <vector>
#include <string>
#include <iostream>
#include <iomanip>
#include <future>
#include <mutex>
#include <sstream>
#include <thread>
#include "camera.hpp"
#include "drive.hpp"
#include "drive_signs.hpp"
#include "motor_interior.hpp"
#include "motor_world.hpp"
#include "motor_streets.hpp"
#include "motor_palms.hpp"
#include "street_scene.hpp"
#include "street_life.hpp"
#include "street_effects.hpp"
#include "street_squeeze.hpp"
#include "street_trees.hpp"
#include <CommonCrypto/CommonDigest.h>
namespace fs = std::filesystem;
using namespace std;
using Clock = chrono::steady_clock;
using Tex = id<MTLTexture>;
using Buffer = id<MTLBuffer>;
using Cmd = id<MTLCommandBuffer>;
using Pipeline = id<MTLRenderPipelineState>;
struct Uniforms {
    F4 eye, right, up, forward, sun, lightX, lightY, viewport, settings;
    F4 wake[64];
    F4 driveInfo, cars[24];
    F4 driver, controls, instruments, lamps[12], roots[24];
    F4 signals;
    F4 live, beam, bounce, glow, azimuth, moon, region, nearX, nearY, nearC, sh[9], pose, bulk[24];
    F4 puffs[8], wasEye, wasRight, wasUp, wasForward, wasDriver, bore, boreLight, portX, portY, portC;
    static_assert(drive::count <= 24);
};
struct Mesh {
    Buffer vertices, instances;
    int count, copies;
    float visibility = 0;
};
static auto startTime = Clock::now();
static double seconds() { return chrono::duration<double>(Clock::now() - startTime).count(); }
static F4 vec(V v, float w = 0) { return {v.x, v.y, v.z, w}; }
static void fail(const string &msg) {
    cerr << msg << "\n";
    exit(1);
}
static void check(NSError *err) {
    if (err)
        fail(err.localizedDescription.UTF8String);
}
// The shader source is one file for the compiler. Lines of the form #include "x" pull in src/x.
static string shaderSource(const string &file) {
    ifstream in("src/" + file);
    if (!in)
        fail("Can't read src/" + file);
    string line, out;
    while (getline(in, line)) {
        if (line.rfind("#include \"", 0) == 0)
            out += shaderSource(line.substr(10, line.find('"', 10) - 10));
        else
            out += line;
        out += "\n";
    }
    return out;
}
// Draw the sign alphabet once. Each letter sits in a 64 px cell with room for its descender.
static void drawLetters(street::Font &font) {
    constexpr int N = street::Font::size, cell = street::Font::cell;
    vector<unsigned char> bytes(N * N * 4);
    auto space = CGColorSpaceCreateWithName(kCGColorSpaceSRGB);
    auto ctx = CGBitmapContextCreate(bytes.data(), N, N, 8, N * 4, space,
                                     uint32_t(kCGBitmapByteOrder32Little) | uint32_t(kCGImageAlphaPremultipliedFirst));
    CGColorSpaceRelease(space);
    if (!ctx)
        fail("Could not draw the sign letters");
    CGContextTranslateCTM(ctx, 0, N);
    CGContextScaleCTM(ctx, 1, -1);
    [NSGraphicsContext saveGraphicsState];
    NSGraphicsContext.currentContext = [NSGraphicsContext graphicsContextWithCGContext:ctx flipped:YES];
    NSFont *face = [NSFont fontWithName:@"HelveticaNeue-Bold" size:100] ?: [NSFont boldSystemFontOfSize:100];
    CGFloat size = 100 * street::Font::cap / face.capHeight;
    face = [NSFont fontWithName:@"HelveticaNeue-Bold" size:size] ?: [NSFont boldSystemFontOfSize:size];
    auto attrs = @{NSFontAttributeName : face, NSForegroundColorAttributeName : NSColor.whiteColor};
    // Find the baseline that drawAtPoint: uses from a capital H.
    int slot = 0;
    CGFloat lineTop = 0;
    for (int pass = 0; pass < 2; ++pass) {
        for (int c = 32; c < 256; ++c) {
            if (c > 126 && c < 161)
                continue;
            if (pass == 0 && c != 'H')
                continue;
            unichar u = unichar(c);
            NSString *text = [NSString stringWithCharacters:&u length:1];
            float advance = [text sizeWithAttributes:attrs].width;
            int col = slot % (N / cell), row = slot / (N / cell);
            float x = col * cell + 4, y = row * cell;
            [text drawAtPoint:NSMakePoint(x, y + (pass ? street::Font::base - lineTop : 0)) withAttributes:attrs];
            if (pass == 0) {
                [NSGraphicsContext.currentContext flushGraphics];
                for (int j = 0; j < cell; ++j)
                    for (int i = 0; i < cell; ++i)
                        if (bytes[(size_t(j) * N + i) * 4 + 3] > 127)
                            lineTop = j + 1;
                CGContextClearRect(ctx, CGRectMake(0, 0, N, N));
                break;
            }
            auto &g = font.glyphs[c];
            float w = min(advance + 6.f, cell - 6.f);
            g = {(x - 3) / N, float(y) / N, (x - 3 + w) / N, float(y + cell) / N, advance, -3, w};
            if (c == 32 || c == 160)
                g.width = 0;
            ++slot;
        }
    }
    [NSGraphicsContext restoreGraphicsState];
    CGContextRelease(ctx);
    font.pixels.resize(N * N);
    for (size_t i = 0; i < font.pixels.size(); ++i)
        font.pixels[i] = bytes[i * 4 + 3];
    font.addGothic(street::Pack("streets/blackletter.gz"));
}
static NSData *readFile(string file) {
    auto data = [NSData dataWithContentsOfFile:@(file.c_str()) options:NSDataReadingMappedIfSafe error:nil];
    if (!data)
        fail("Can't read " + file);
    return data;
}
// Older releases have visitor models interleaved with the landmark triangles.
// Only apply the removal manifest to the exact v1 geometry that produced it.
static size_t cleanLandmarks(char *bytes, size_t size, bool &replaceQuay) {
    auto digest = [&](size_t n) {
        unsigned char sha[CC_SHA256_DIGEST_LENGTH];
        CC_SHA256(bytes, CC_LONG(n), sha);
        ostringstream out;
        out << hex << setfill('0');
        for (unsigned x : sha)
            out << setw(2) << x;
        return out.str();
    };
    auto remove = [&](istream &ranges) {
        constexpr size_t stride = 3 * 16 * sizeof(float);
        size_t start, end, src = 0, dst = 0;
        while (ranges >> start >> end) {
            if (start < src || end <= start || end > size / stride)
                fail("Invalid landmark manifest");
            memmove(bytes + dst * stride, bytes + src * stride, (start - src) * stride);
            dst += start - src;
            src = end;
        }
        memmove(bytes + dst * stride, bytes + src * stride, size - src * stride);
        size -= (src - dst) * stride;
    };
    constexpr auto clean = "faa747a4cee4869a60fb86f0ecbe6df9aabc94ac78da25dd29bfb797a929f167";
    if (size == 185467968 && digest(size) == "5e34b6cb949b00a07cc9b0ca63cd17afbfd542a433ebbfc477c2de7210a12bff") {
        ifstream ranges("landmarks/v1-visitors.txt");
        remove(ranges);
        if (digest(size) != clean)
            fail("Missing or invalid landmarks/v1-visitors.txt");
    } else if (!replaceQuay || size != 181869120 || digest(size) != clean) {
        replaceQuay = false; // A custom bake has different triangle offsets.
    }
    if (replaceQuay) {
        // Half-open triangle ranges in the visitor-free release, in draw order.
        // Keep the original landmark file intact for the aerial camera.
        istringstream ranges(
            "13321 13341 13349 13429 16513 16761 " // Ritz podium walls, bands and columns. Retain roof.
            "48833 49498 50461 55637 "    // DoubleTree, roof terrace and Bell Tower
            "266045 270221 "             // island planting through the south bridge arch
            "481295 481527 "              // jetty cafe furniture on the bend
            "484327 484755 485611 486039 " // palms on the loop and Riverside
            "489463 490033 "              // old pool, steps and plaza lamps
            "891009 934727");             // DoubleTree facade
        remove(ranges);
        motor::ritzRoofline(reinterpret_cast<float *>(bytes), size);
    }
    return size;
}
struct Engine {
    int width, height, shadowSize;
    bool fast, driving;
    motor::World *world;
    Tex rear, leftMirror, rightMirror, rearBase, rearDepth, rearNormal;
    Mesh trim;
    vector<Mesh> fleet, parkedFleet;
    vector<F4> lights, palmBases;
    vector<Mesh> vegetation;
    struct Bounds {
        V centre, radius;
        float reach = 0; // small details are skipped beyond this distance
        bool holes = false; // leaves or letters among its triangles
    };
    unique_ptr<street::Scene> streets;
    street::Atmosphere air;
    double skyTime = 0; // Unix time on the street clock, or 0 for the filmed dusk
    float cloud = .35f;
    Tex extra, rearExtra, sunNear, skyTable, layerColour, layerDetail, landCover, noises, openMap, levelMap, letters;
    Tex lampMap; // street lighting after dark
    Tex boreMap; // where the Northbridge Tunnel runs, and how deep
    float openExposure = 1; // for the street outside
    Buffer styles, lamps; // facade table, and the state of every signal head
    Pipeline nearPipe;
    static constexpr size_t batchVertices = 3 * 512;
    vector<Bounds> cityBatches;
    int treeBegin = 0;
    const int mirrorWidth, mirrorHeight;
    id<MTLDevice> dev;
    id<MTLCommandQueue> queue;
    id<MTLLibrary> library;
    id<MTLDepthStencilState> depthState;
    id<MTLAccelerationStructure> city;
    Pipeline surface, solidSurface, shadowPipe;
    id<MTLComputePipelineState> shade, finish, bloom;
    Tex base, normal, depth, sunDepth, sky, ground, cover, hdr, glow, out, cabin;
    Tex aggregate, relief, cracks, grass, grassNormal;
    vector<Mesh> meshes;
    Uniforms globals = {};
    size_t staticVertexCount = 0, totalTriangles = 0;
    int numWakes = 0;
    Tex texture(int w, int h, MTLPixelFormat format, MTLTextureUsage usage, bool mips = false,
                bool shared = false) {
        auto desc = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:format
                                                                       width:w
                                                                      height:h
                                                                   mipmapped:mips];
        desc.usage = usage;
        desc.storageMode = shared ? MTLStorageModeShared : MTLStorageModePrivate;
        Tex t = [dev newTextureWithDescriptor:desc];
        if (!t)
            fail("Texture allocation failed");
        return t;
    }
    id<MTLComputePipelineState> compute(NSString *name) {
        NSError *err = nil;
        auto p = [dev newComputePipelineStateWithFunction:[library newFunctionWithName:name] error:&err];
        check(err);
        return p;
    }
    // The material shader comes in two builds: with holes for leaves and letters, and solid.
    id<MTLFunction> materials(bool holes) {
        auto values = [MTLFunctionConstantValues new];
        [values setConstantValue:&holes type:MTLDataTypeBool atIndex:0];
        NSError *err = nil;
        id<MTLFunction> f = [library newFunctionWithName:@"materials" constantValues:values error:&err];
        check(err);
        return f;
    }
    Pipeline raster(bool shadow, bool close = false, bool holes = true) {
        auto p = [MTLRenderPipelineDescriptor new];
        p.vertexFunction = [library newFunctionWithName:close ? @"nearLightVertex" : shadow ? @"lightVertex" : @"mainVertex"];
        p.depthAttachmentPixelFormat = MTLPixelFormatDepth32Float;
        if (!shadow) {
            p.fragmentFunction = materials(holes);
            p.colorAttachments[0].pixelFormat = MTLPixelFormatRGBA16Float;
            p.colorAttachments[1].pixelFormat = MTLPixelFormatRGBA16Float;
            p.colorAttachments[2].pixelFormat = MTLPixelFormatRGBA16Float;
            p.colorAttachments[3].pixelFormat = MTLPixelFormatRG16Float;
        }
        NSError *err = nil;
        Pipeline result = [dev newRenderPipelineStateWithDescriptor:p error:&err];
        check(err);
        return result;
    }
    Tex jpeg(string path, MTLPixelFormat format = MTLPixelFormatRGBA8Unorm_sRGB) {
        int w = 1, h = 1, sub, color;
        vector<unsigned char> pixels(4, 255);
        if (!path.empty()) {
            auto jpg = readFile(path);
            tjhandle decoder = tjInitDecompress();
            if (tjDecompressHeader3(decoder, (const unsigned char *)jpg.bytes, jpg.length, &w, &h, &sub,
                                    &color))
                fail("Bad JPEG");
            pixels.resize(size_t(w) * h * 4);
            if (tjDecompress2(decoder, (const unsigned char *)jpg.bytes, jpg.length, pixels.data(), w, 0, h,
                              TJPF_RGBA, 0))
                fail("Material decode failed");
            tjDestroy(decoder);
        }
        Tex image = texture(w, h, format, MTLTextureUsageShaderRead, true, true);
        [image replaceRegion:MTLRegionMake2D(0, 0, w, h)
                 mipmapLevel:0
                   withBytes:pixels.data()
                 bytesPerRow:4 * w];
        return image;
    }
    void loadTextures() {
        if (!driving || world) {
            // Keep the optional foreground sampler bound for the aerial pipeline.
            cabin = texture(1, 1, MTLPixelFormatRGBA8Unorm, MTLTextureUsageShaderRead);
        } else {
            NSBitmapImageRep *image = [NSBitmapImageRep imageRepWithData:readFile("src/drive-interior.png")];
            if (!image)
                fail("Could not decode interior");
            int w = int(image.pixelsWide), h = int(image.pixelsHigh);
            vector<unsigned char> bytes(w * h * 4);
            auto space = CGColorSpaceCreateWithName(kCGColorSpaceSRGB);
            auto ctx =
                CGBitmapContextCreate(bytes.data(), w, h, 8, w * 4, space, kCGImageAlphaPremultipliedLast);
            if (!ctx)
                fail("Could not allocate cabin image context");
            CGContextDrawImage(ctx, CGRectMake(0, 0, w, h), image.CGImage);
            CGContextRelease(ctx);
            CGColorSpaceRelease(space);
            cabin = texture(w, h, MTLPixelFormatRGBA8Unorm, MTLTextureUsageShaderRead, false, true);
            [cabin replaceRegion:MTLRegionMake2D(0, 0, w, h)
                     mipmapLevel:0
                       withBytes:bytes.data()
                     bytesPerRow:4 * w];
        }
        auto data = readFile("data/sky.rgba16");
        sky = texture(8192, 2051, MTLPixelFormatRGBA16Float, MTLTextureUsageShaderRead, true, true);
        if (data.length != 8192 * 2051 * 8)
            fail("Bad sky map");
        [sky replaceRegion:MTLRegionMake2D(0, 0, 8192, 2051)
               mipmapLevel:0
                 withBytes:data.bytes
               bytesPerRow:8192 * 8];
        ground = jpeg(fs::exists("data/ground.jpg") ? "data/ground.jpg" : "");
        if (world) {
            aggregate = jpeg("references/materials/asphalt_03_diff_1k.jpg");
            relief = jpeg("references/materials/asphalt_03_nor_gl_1k.jpg", MTLPixelFormatRGBA8Unorm);
            cracks = jpeg("references/materials/aerial_asphalt_01_diff_1k.jpg");
            grass = jpeg("references/materials/grass_ground_diff_1k.jpg");
            grassNormal = jpeg("references/materials/grass_ground_nor_gl_1k.jpg", MTLPixelFormatRGBA8Unorm);
        }
        auto cmd = [queue commandBuffer];
        auto enc = [cmd blitCommandEncoder];
        [enc generateMipmapsForTexture:ground];
        [enc generateMipmapsForTexture:sky];
        if (world) {
            [enc generateMipmapsForTexture:aggregate];
            [enc generateMipmapsForTexture:relief];
            [enc generateMipmapsForTexture:cracks];
            [enc generateMipmapsForTexture:grass];
            [enc generateMipmapsForTexture:grassNormal];
        }
        [enc endEncoding];
        [cmd commit];
        [cmd waitUntilCompleted];
        check(cmd.error);
    }
    // Stack of square tiles, one JPEG, into an array texture with mips.
    // Tiles are square unless their height is given.
    // cut names a grey image of the same size for the alpha channel.
    Tex layers(string path, MTLPixelFormat format, int tall = 0, string cut = "") {
        int w = 1, h = 1, sub, color;
        auto jpg = readFile(path);
        tjhandle decoder = tjInitDecompress();
        if (tjDecompressHeader3(decoder, (const unsigned char *)jpg.bytes, jpg.length, &w, &h, &sub, &color) || h % (tall ? tall : w))
            fail("Bad JPEG " + path);
        const int rows = tall ? tall : w;
        vector<unsigned char> pixels(size_t(w) * h * 4);
        if (tjDecompress2(decoder, (const unsigned char *)jpg.bytes, jpg.length, pixels.data(), w, 0, h, TJPF_RGBA, 0))
            fail("Material decode failed");
        if (!cut.empty()) {
            auto mask = readFile(cut);
            vector<unsigned char> grey(size_t(w) * h);
            int mw = 0, mh = 0;
            if (tjDecompressHeader3(decoder, (const unsigned char *)mask.bytes, mask.length, &mw, &mh, &sub, &color) || mw != w || mh != h ||
                tjDecompress2(decoder, (const unsigned char *)mask.bytes, mask.length, grey.data(), w, 0, h, TJPF_GRAY, 0))
                fail("Bad JPEG " + cut);
            for (size_t i = 0; i < grey.size(); ++i)
                pixels[4 * i + 3] = grey[i];
        }
        tjDestroy(decoder);
        auto desc = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:format width:w height:rows mipmapped:YES];
        desc.textureType = MTLTextureType2DArray;
        desc.arrayLength = h / rows;
        desc.usage = MTLTextureUsageShaderRead;
        desc.storageMode = MTLStorageModeShared;
        Tex t = [dev newTextureWithDescriptor:desc];
        if (!t)
            fail("Texture allocation failed");
        for (int i = 0; i < h / rows; ++i)
            [t replaceRegion:MTLRegionMake2D(0, 0, w, rows)
                 mipmapLevel:0
                       slice:i
                   withBytes:pixels.data() + size_t(i) * w * rows * 4
                 bytesPerRow:4 * w
               bytesPerImage:4 * w * rows];
        return t;
    }
    Tex image(int w, int h, MTLPixelFormat format, const void *bytes, int stride, bool mips = false) {
        Tex t = texture(w, h, format, MTLTextureUsageShaderRead, mips, true);
        [t replaceRegion:MTLRegionMake2D(0, 0, w, h) mipmapLevel:0 withBytes:bytes bytesPerRow:size_t(w) * stride];
        return t;
    }
    // Maps for the street materials. The aerial viewer binds single pixels in their place.
    void loadStreetTextures() {
        uint8_t blank[16] = {};
        auto table = street::styleTable();
        styles = [dev newBufferWithBytes:table.data() length:table.size() * sizeof(F4) options:MTLResourceStorageModeShared];
        float dark[4] = {3, 3, 3, 3};
        lamps = [dev newBufferWithBytes:dark length:sizeof(dark) options:MTLResourceStorageModeShared];
        vector<F4> sky(street::Atmosphere::W * street::Atmosphere::H, F4{0, 0, 0, 1});
        skyTable = image(street::Atmosphere::W, street::Atmosphere::H, MTLPixelFormatRGBA16Float, street::halves((const float *)sky.data(), sky.size() * 4).data(), 8);
        if (!world) {
            layerColour = layerDetail = nil;
            auto desc = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:MTLPixelFormatRGBA8Unorm width:1 height:1 mipmapped:NO];
            desc.textureType = MTLTextureType2DArray;
            desc.arrayLength = 1;
            desc.usage = MTLTextureUsageShaderRead;
            layerColour = layerDetail = foliage = [dev newTextureWithDescriptor:desc];
            landCover = openMap = noises = lampMap = image(1, 1, MTLPixelFormatRGBA8Unorm, blank, 4);
            levelMap = image(1, 1, MTLPixelFormatR16Float, blank, 2);
            letters = image(1, 1, MTLPixelFormatR8Unorm, blank, 1);
            boreMap = image(1, 1, MTLPixelFormatRGBA16Float, blank, 8);
            return;
        }
        streets = make_unique<street::Scene>();
        drawLetters(streets->font);
        const auto &g = streets->ground;
        globals.region = {g.x0, g.z0, 1 / (g.x1 - g.x0), 1 / (g.z1 - g.z0)};
        layerColour = layers("streets/surface-colour.jpg", MTLPixelFormatRGBA8Unorm_sRGB);
        layerDetail = layers("streets/surface-detail.jpg", MTLPixelFormatRGBA8Unorm);
        landCover = image(g.coverWidth, g.coverHeight, MTLPixelFormatR8Unorm, g.cover.data(), 1);
        noises = image(256, 256, MTLPixelFormatRGBA8Unorm, street::noiseImage().data(), 4, true);
        auto open = streets->opennessPack.get<uint8_t>("open");
        openMap = image(int(open.columns / 4), int(open.rows), MTLPixelFormatRGBA8Unorm, open.data, 4);
        levelMap = image(g.columns, g.rows, MTLPixelFormatR16Float, street::halves(g.height.data(), g.height.size()).data(), 2);
        letters = image(street::Font::size, street::Font::size, MTLPixelFormatR8Unorm, streets->font.pixels.data(), 1, true);
        const auto &t = streets->tunnel;
        globals.bore = {t.x0, t.z0, 1.f / t.columns, 1.f / t.rows};
        boreMap = image(t.columns, t.rows, MTLPixelFormatRGBA16Float, street::halves((const float *)t.map.data(), t.map.size() * 4).data(), 8);
        auto cmd = [queue commandBuffer];
        auto enc = [cmd blitCommandEncoder];
        foliage = layers("streets/leaves-colour.jpg", MTLPixelFormatRGBA8Unorm_sRGB, 512, "streets/leaves-cut.jpg");
        for (Tex t : {layerColour, layerDetail, noises, letters, foliage})
            [enc generateMipmapsForTexture:t];
        [enc endEncoding];
        [cmd commit];
        [cmd waitUntilCompleted];
        check(cmd.error);
    }
    // Follow the street clock. Rebuild the sky only once the sun has moved enough to see.
    float shadowReach = 420; // half the width of the wide shadow map; grows with height above the city
    void setClock(double unixSeconds) {
        bool fresh = skyTime == 0 || fabs(unixSeconds - skyTime) > 20;
        if (fresh) {
            skyTime = unixSeconds;
            auto d = street::daylight(air, unixSeconds, cloud);
            [skyTable replaceRegion:MTLRegionMake2D(0, 0, street::Atmosphere::W, street::Atmosphere::H)
                        mipmapLevel:0
                          withBytes:street::halves((const float *)d.table.data(), d.table.size() * 4).data()
                        bytesPerRow:street::Atmosphere::W * 8];
            globals.live = d.live;
            openExposure = d.live.y;
            globals.beam = d.beam;
            globals.bounce = d.bounce;
            globals.glow = d.glow;
            globals.azimuth = d.azimuth;
            globals.moon = d.moon;
            std::copy_n(d.sh, 9, globals.sh);
            // Moonless nights still need a direction for the shadow maps.
            globals.sun = vec(d.sun, smooth(d.sun.y / .02f));
        }
        globals.moon.w = float(fmod(unixSeconds + 8 * 3600., 86400.) / 3600); // for the hands of the street clocks
        V sun = globals.sun.xyz;
        V side = simd_normalize(simd_cross(sun, fabsf(sun.y) > .98f ? V{0, 0, 1} : V{0, 1, 0}));
        V rise = simd_cross(side, sun);
        // A low sun needs a wide, flat map. A high one can hold the same detail over a square.
        globals.lightX = vec(side, shadowReach);
        globals.lightY = vec(rise, shadowReach * clamp(fabsf(sun.y) + .30f, .45f, 1.f));
    }
    Buffer readBuffer(string path) {
        NSData *bytes = readFile(path);
        return [dev newBufferWithBytes:bytes.bytes length:bytes.length options:MTLResourceStorageModeShared];
    }
    void loadGeometry() {
        F4 identity[] = {{0, 0, 0, 1}, {0, 1, 1, 1}};
        Buffer one = [dev newBufferWithBytes:identity
                                      length:sizeof(identity)
                                     options:MTLResourceStorageModeShared];
        vector<string> files;
        for (auto f : {"data/geo.bin", "data/landmarks.bin", "data/detail.bin"}) {
            if (!fs::exists(f))
                continue;
            files.push_back(f);
            staticVertexCount += fs::file_size(f) / 64;
        }
        if (staticVertexCount == 0)
            fail("Missing scene geometry");
        motor::Streets detail;
        int side = world ? motor::Streets::resolution : 1;
        cover = texture(side, side, MTLPixelFormatR8Unorm, MTLTextureUsageShaderRead, false, true);
        if (world) {
            NSData *mask = motor::Streets::unzip("geo/street-cover.gz", side * side);
            detail.mask = mask;
            if (mask.length != side * side)
                fail("Invalid street cover size");
            [cover replaceRegion:MTLRegionMake2D(0, 0, side, side)
                     mipmapLevel:0
                       withBytes:mask.bytes
                     bytesPerRow:side];
            world->filterParking((const uint8_t *)mask.bytes);
            world->streets = detail.scene = streets.get();
        }
        vector<float> street;
        size_t baseStreet = 0;
        if (driving) {
            street = world ? motor::riversideStreet(*world) : drive::street();
            if (world)
                world->openJunctions(street);
            if (!world) {
                auto clear = [](V) { return true; };
                drive::furniture(street, clear);
                driveSigns(street, clear);
            } else {
                detail.load(*world, street);
                lights = std::move(detail.lights);
                // The general streets take over beyond the hand-made foreshore strip.
                auto roads = world->roadMesh();
                streets->trimRoads(street, true);
                streets->trimRoads(roads, false);
                street.insert(street.end(), roads.begin(), roads.end());
                baseStreet = street.size();
                motor::doubleTree(street, *world);
                motor::ritzQuay(street, *world);
                motor::swanBells(street, *world);
            }
            staticVertexCount += street.size() / 16;
        }
        street::Mesh solid, marks, fine;
        if (world) {
            vector<street::P> posts;
            for (auto &group : detail.fixtures.cells)
                posts.insert(posts.end(), group.second.begin(), group.second.end());
            knitStrip(street);
            growGrove(detail);
            vector<street::P> lit;
            for (F4 l : lights)
                if (l.w > .9f)
                    lit.push_back(street::P{l.x, l.z});
            vector<street::Furniture::Stand> cars;
            for (auto &c : world->parked)
                cars.push_back({street::P{c.x, c.z}, c.yaw});
            vector<street::Furniture::Bay> bays;
            for (auto &b : world->markings)
                bays.push_back({b.centre, b.direction, b.length, b.width});
            streets->build(solid, marks, fine, posts, lit, cars, bays);
            lights.insert(lights.end(), streets->lights.begin(), streets->lights.end());
            staticVertexCount += solid.size() + marks.size() + fine.size();
        }
        const size_t spare = world ? 900000 : 0; // for the ramps that level the streets
        auto all = [dev newBufferWithLength:(staticVertexCount + spare) * 64 options:MTLResourceStorageModeShared];
        size_t cursor = 0;
        for (auto &path : files) {
            auto n = fs::file_size(path);
            if (n % 192)
                fail("Invalid mesh " + path);
            if (!ifstream(path, ios::binary).read((char *)all.contents + cursor, n))
                fail("Mesh read failed");
            auto bytes = (char *)all.contents + cursor;
            if (path == "data/landmarks.bin") {
                bool replaceQuay = world != nullptr;
                n = cleanLandmarks(bytes, n, replaceQuay);
                if (world && !replaceQuay) {
                    cerr << "Custom landmarks detected, retaining original waterfront buildings.\n";
                    street.resize(baseStreet);
                    n = motor::Streets::removeRoadPalm((float *)bytes, n);
                }
            }
            if (world && path == "data/geo.bin") {
                world->fitBridge((float *)bytes, n / 64);
                n = motor::Streets::removeReplacedBlocks((float *)bytes, n);
                n = streets->strip3((street::Vert *)bytes, n / 64, street) * 64;
            }
            cout << path << " " << n / 192 << " triangles\n";
            cursor += n;
        }
        if (driving) {
            if (world)
                streets->clearDecks((const street::Vert *)all.contents, cursor / 64, street);
            memcpy((char *)all.contents + cursor, street.data(), street.size() * sizeof(float));
            cursor += street.size() * sizeof(float);
        }
        size_t marksFrom = cursor / 64 + solid.size();
        const size_t streetFrom = cursor / 64 - street.size() / 16;
        cout << "Streets " << solid.size() / 3 << " + " << marks.size() / 3 << " + " << fine.size() / 3 << " triangles\n";
        size_t fineFrom = marksFrom + marks.size();
        for (auto *part : {&solid, &marks, &fine}) {
            memcpy((char *)all.contents + cursor, part->data(), part->size() * 64);
            cursor += part->size() * 64;
            street::Mesh().swap(*part); // hundreds of megabytes
        }
        if (world) {
            auto v = (street::Vert *)all.contents;
            streets->survey(v, cursor / 64);
            // Ramps go between what is always drawn and what is drawn near by.
            street::Levelling levelling(streets->network, streets->ground, streets->ways, streets->floor);
            streets->closeRim(levelling.wedges);
            const size_t ramps = min(levelling.wedges.size(), spare);
            memmove(v + marksFrom + ramps, v + marksFrom, cursor - marksFrom * 64);
            memcpy(v + marksFrom, levelling.wedges.data(), ramps * 64);
            marksFrom += ramps;
            fineFrom += ramps;
            cursor += ramps * 64;
            levelling.lift(v + streetFrom, fineFrom - streetFrom);
            cout << "Levelling " << ramps / 3 << " triangles, up to " << levelling.highest << " m\n";
            if (grove->clearWays(streets->ground, streets->floor, streets->ways, streets->obstacles))
                grove->finish(streets->ground);
            streets->ways = {};
            street::LampMap m(streets->ground, lights, streets->floor);
            lampMap = image(m.columns, m.rows, MTLPixelFormatR8Unorm, m.bytes.data(), 1);
        }
        sheets[0] = marksFrom;
        sheets[1] = fineFrom;
        staticVertexCount = cursor / 64;
        meshes.push_back({all, one, int(staticVertexCount), 1});
        if (world) {
            auto p = static_cast<const F4 *>(all.contents);
            for (size_t start = 0; start < staticVertexCount; start += batchVertices) {
                V lo = p[4 * start].xyz, hi = lo;
                for (size_t v = start + 1; v < min(staticVertexCount, start + batchVertices); ++v) {
                    lo = simd_min(lo, p[v * 4].xyz);
                    hi = simd_max(hi, p[v * 4].xyz);
                }
                bool holes = false;
                for (size_t v = start; v < min(staticVertexCount, start + batchVertices); v += 3) {
                    int kind = int(p[v * 4].w + .5f);
                    holes |= kind == 6 || kind == street::Text;
                }
                cityBatches.push_back({(lo + hi) * .5f, (hi - lo) * .5f + 1.f, start >= fineFrom ? 260.f : start >= marksFrom ? 430.f : 0.f, holes});
            }
        }
        if (fs::exists("data/life.bin")) {
            auto buf = readBuffer("data/life.bin");
            int count = int(buf.length / 64);
            if (driving) {
                // Clear the aerial traffic and lamps in the detailed corridor.
                auto data = (float *)buf.contents;
                // Retain only vessels in interactive mode. The first painted
                // car in life/streets.py follows ten chassis triangles.
                if (world)
                    for (int j = 0; j < count; j += 3)
                        if (data[j * 16 + 3] == 13) {
                            count = max(0, j - 30);
                            break;
                        }
                int dst = 0;
                for (int j = 0; j < count; j += 3) {
                    auto p = data + j * 16;
                    float d = drive::lateral(p[0], p[2]);
                    if (p[0] > 286 && p[0] < 980 && d > -62 && d < 8 && p[1] > 1)
                        continue;
                    if (dst != j)
                        memmove(data + dst * 16, p, 192);
                    dst += 3;
                }
                count = dst;
            }
            meshes.push_back({buf, one, count, 1});
        }
        if (world) {
            auto upload = [&](const vector<float> &data) -> Mesh {
                auto buf = [dev newBufferWithBytes:data.data()
                                            length:data.size() * sizeof(float)
                                           options:MTLResourceStorageModeShared];
                return {buf, one, int(data.size() / 16), 1};
            };
            trim = upload(motor::interior());
            for (const auto &finish : drive::fleet) {
                vector<float> car;
                driveCar(car, 0, drive::surface, 0, 0, finish.paint, finish.model);
                fleet.push_back(upload(car));
                parkedFleet.push_back(upload(parkedCarMesh(car)));
            }
            loadFleet();
        } else if (driving) {
            auto cars = drive::traffic();
            auto buf = [dev newBufferWithBytes:cars.data()
                                        length:cars.size() * 4
                                       options:MTLResourceStorageModeShared];
            meshes.push_back({buf, one, int(cars.size() / 16), 1});
        }
        treeBegin = int(meshes.size());
        for (int i = 0; i < 64; i++) {
            auto path = "data/tree" + to_string(i);
            if (!fs::exists(path + ".inst") || !fs::file_size(path + ".inst"))
                continue;
            if (world && (i < 4 || i == 10 || i == 11))
                continue; // the grove has taken these over
            auto buf = readBuffer(path + ".bin"), inst = readBuffer(path + ".inst");
            int copies = int(inst.length / 32);
            if (driving) {
                vector<float> nearTrees;
                auto data = (float *)inst.contents;
                int dst = 0;
                for (int j = 0; j < copies; ++j) {
                    auto p = data + 8 * j;
                    float d = drive::lateral(p[0], p[2]);
                    if (world) {
                        if (i >= 5 && i <= 7 && streets->ground.inside(p[0], p[2], 4))
                            continue;
                        if (detail.exclude(*world, p[0], p[2], i))
                            continue;
                    } else if (p[0] > 315 && p[0] < 910) {
                        if (d > -16.3f && d < 6.5f)
                            continue;
                        if (d > 6.5f && d < 36 && i != 4 && j % 5 != 0)
                            continue;
                        if (d < -16 && d > -45 && j % 2 == 0)
                            continue;
                    }
                    if (i < 4 && (world || (p[0] > 230 && p[0] < 901 && fabs(d) < 62)))
                        nearTrees.insert(nearTrees.end(), p, p + 8);
                    if (dst != j)
                        memcpy(data + dst * 8, p, 32);
                    ++dst;
                }
                copies = dst;
                if (world && i < 5 && !detail.plants[i].empty()) {
                    auto &added = detail.plants[i];
                    if (i < 4)
                        nearTrees.insert(nearTrees.end(), added.begin(), added.end());
                    added.insert(added.end(), data, data + dst * 8);
                    copies = int(added.size() / 8);
                    inst = [dev newBufferWithBytes:added.data()
                                            length:added.size() * 4
                                           options:MTLResourceStorageModeShared];
                }
                if (!nearTrees.empty()) {
                    auto detail = drive::foliage((const float *)buf.contents, int(buf.length / 4));
                    auto leaves = [dev newBufferWithBytes:detail.data()
                                                   length:detail.size() * 4
                                                  options:MTLResourceStorageModeShared];
                    auto trees = [dev newBufferWithBytes:nearTrees.data()
                                                  length:nearTrees.size() * 4
                                                 options:MTLResourceStorageModeShared];
                    meshes.push_back({leaves, trees, int(detail.size() / 16), int(nearTrees.size() / 8)});
                }
            }
            if (driving && !world && i == 8) {
                vector<float> hedge;
                for (int j = 0; j < 207; ++j) {
                    float x = 555 + 1.52f * j;
                    float scale = 1.06f + .21f * sin(37.42f * j);
                    hedge.insert(hedge.end(), {x, 2.31f, drive::center(x) - 18.28f, scale,
                                               .38f + .08f * sin(23.77f * j), .92f, 1.f, .88f});
                }
                auto plants = [dev newBufferWithBytes:hedge.data()
                                               length:hedge.size() * 4
                                              options:MTLResourceStorageModeShared];
                meshes.push_back({buf, plants, int(buf.length / 64), int(hedge.size() / 8)});
            }
            meshes.push_back({buf, inst, int(buf.length / 64), copies});
        }
        for (int i = 0; i < 2; ++i) {
            const auto &locations = detail.riverPalms[i];
            if (locations.empty())
                continue;
            for (size_t j = 0; j < locations.size(); j += 8) {
                auto p = &locations[j];
                float radius = p[3] * (i == 0 ? .54f : 1.32f);
                palmBases.push_back(F4{p[0], p[1], p[2], 1.f / (radius * radius)});
            }
            auto crown = motor::riversidePalm(i);
            auto verts = [dev newBufferWithBytes:crown.data()
                                          length:crown.size() * sizeof(float)
                                         options:MTLResourceStorageModeShared];
            auto inst = [dev newBufferWithBytes:locations.data()
                                         length:locations.size() * sizeof(float)
                                        options:MTLResourceStorageModeShared];
            meshes.push_back({verts, inst, int(crown.size() / 16), int(locations.size() / 8), 620.f});
        }
        ifstream wakes("data/wakes.txt");
        float x, z, vx, vz, beam;
        while (numWakes < 32 && wakes >> x >> z >> vx >> vz >> beam) {
            globals.wake[numWakes * 2] = {x, z, vx, vz};
            globals.wake[numWakes * 2 + 1] = {beam, 0, 0, 0};
            ++numWakes;
        }
        for (auto &mesh : meshes)
            totalTriangles += size_t(mesh.count / 3) * mesh.copies;
        cout << "Raster " << totalTriangles << " triangles, " << numWakes << " wakes\n";
        auto geo = [MTLAccelerationStructureTriangleGeometryDescriptor descriptor];
        geo.vertexBuffer = all;
        geo.vertexStride = 64;
        geo.vertexFormat = MTLAttributeFormatFloat3;
        geo.triangleCount = staticVertexCount / 3;
        geo.opaque = YES;
        auto desc = [MTLPrimitiveAccelerationStructureDescriptor descriptor];
        desc.geometryDescriptors = @[ geo ];
        auto sizes = [dev accelerationStructureSizesWithDescriptor:desc];
        city = [dev newAccelerationStructureWithSize:sizes.accelerationStructureSize];
        auto scratch = [dev newBufferWithLength:sizes.buildScratchBufferSize
                                        options:MTLResourceStorageModePrivate];
        Cmd cmd = [queue commandBuffer];
        auto enc = [cmd accelerationStructureCommandEncoder];
        [enc buildAccelerationStructure:city descriptor:desc scratchBuffer:scratch scratchBufferOffset:0];
        [enc endEncoding];
        [cmd commit];
        [cmd waitUntilCompleted];
        check(cmd.error);
    }
    // Only the screen-sized targets change when switching driving detail.
    // The scene, acceleration structure, shadow and mirror remain resident.
    void resizeFrame(int w, int h) {
        width = w;
        height = h;
        auto rasterUse = MTLTextureUsageShaderRead | MTLTextureUsageRenderTarget;
        auto rw = MTLTextureUsageShaderRead | MTLTextureUsageShaderWrite;
        base = texture(w, h, MTLPixelFormatRGBA16Float, rasterUse);
        normal = texture(w, h, MTLPixelFormatRGBA16Float, rasterUse);
        extra = texture(w, h, MTLPixelFormatRGBA16Float, rasterUse);
        motion = texture(w, h, MTLPixelFormatRG16Float, rasterUse);
        depth = texture(w, h, MTLPixelFormatDepth32Float, rasterUse);
        hdr = texture(w, h, MTLPixelFormatRGBA16Float, rw);
        settled = texture(world ? w : 1, world ? h : 1, MTLPixelFormatRGBA16Float, rw);
        past = texture(world ? w : 1, world ? h : 1, MTLPixelFormatRGBA16Float, rw);
        settledFrames = 0;
        glow = texture((w + 3) / 4, (h + 3) / 4, MTLPixelFormatRGBA16Float, rw, true);
        out = texture(w, h, MTLPixelFormatBGRA8Unorm, rw, false, true);
        globals.viewport = {float(w), float(h), 0, 0};
    }
    Engine(int w, int h, bool preview = false, bool car = false, motor::World *live = nullptr)
        : width(w), height(h), shadowSize(preview ? 4096 : 8192), fast(preview), driving(car), world(live),
          mirrorWidth(w >= 3840 ? 800 : 400), mirrorHeight(w >= 3840 ? 384 : 192) {
        dev = MTLCreateSystemDefaultDevice();
        if (!dev || !dev.supportsRaytracing)
            fail("A ray tracing capable Metal device is required");
        queue = [dev newCommandQueue];
        cout << dev.name.UTF8String << " | " << w << "x" << h << endl;
        NSError *err = nil;
        auto src = @(shaderSource("perth.metal").c_str());
        library = [dev newLibraryWithSource:src options:nil error:&err];
        if (!library)
            check(err);
        shadowPipe = raster(true);
        nearPipe = raster(true, true);
        surface = raster(false);
        solidSurface = raster(false, false, false);
        shade = compute(@"illuminate");
        finish = compute(@"grade");
        bloom = compute(@"highlights");
        average = compute(@"settle");
        auto dep = [MTLDepthStencilDescriptor new];
        dep.depthCompareFunction = MTLCompareFunctionGreater;
        dep.depthWriteEnabled = YES;
        depthState = [dev newDepthStencilStateWithDescriptor:dep];
        auto rasterUse = MTLTextureUsageShaderRead | MTLTextureUsageRenderTarget;
        auto rw = MTLTextureUsageShaderRead | MTLTextureUsageShaderWrite;
        resizeFrame(w, h);
        sunDepth = texture(shadowSize, shadowSize, MTLPixelFormatDepth32Float, rasterUse);
        sunNear = texture(world ? shadowSize : 1, world ? shadowSize : 1, MTLPixelFormatDepth32Float, rasterUse);
        sunPort = texture(world ? portSize : 1, world ? portSize : 1, MTLPixelFormatDepth32Float, rasterUse);
        auto mirror = [&]() {
            return texture(world ? mirrorWidth : 1, world ? mirrorHeight : 1, MTLPixelFormatRGBA16Float, rw);
        };
        rear = mirror();
        leftMirror = mirror();
        rightMirror = mirror();
        if (world) {
            rearBase = texture(mirrorWidth, mirrorHeight, MTLPixelFormatRGBA16Float, rasterUse);
            rearNormal = texture(mirrorWidth, mirrorHeight, MTLPixelFormatRGBA16Float, rasterUse);
            rearExtra = texture(mirrorWidth, mirrorHeight, MTLPixelFormatRGBA16Float, rasterUse);
            rearMotion = texture(mirrorWidth, mirrorHeight, MTLPixelFormatRG16Float, rasterUse);
            rearDepth = texture(mirrorWidth, mirrorHeight, MTLPixelFormatDepth32Float, rasterUse);
        }
        @autoreleasepool {
            loadTextures();
            loadStreetTextures();
            if (world)
                loadPeople();
            loadGeometry();
        }
        setSun(0);
        Cmd cmd = [queue commandBuffer];
        draw(cmd, true);
        [cmd commit];
        [cmd waitUntilCompleted];
        check(cmd.error);
        cout << fixed << setprecision(3) << "Ready in " << seconds() << " s, allocated "
             << dev.currentAllocatedSize / 1.e9 << " GB" << endl;
    }
    // Only the interactive viewer advances the sun. Offline exposures keep the original lighting.
    void setSun(float slider) {
        V sun = simd_normalize(V{-.893f, .153f, .425f});
        if (driving)
            sun = simd_normalize(V{-.991f, .081f, .118f});
        if (slider > 0) {
            float elevation = (1 - slider) * asinf(sun.y) - slider * 6.f * rad;
            V west = simd_normalize(V{sun.x, 0, sun.z});
            sun = west * cosf(elevation) + V{0, sinf(elevation), 0};
        }
        V horizontal = simd_normalize(simd_cross(sun, V{0, 1, 0}));
        globals.sun = vec(sun, smooth(sun.y / .045f));
        globals.lightX = vec(horizontal, driving ? 500 : 3400);
        globals.lightY = vec(simd_cross(horizontal, sun), driving ? 210 : 970);
    }
    void draw(Cmd cmd, bool light, bool close = false) {
        auto pass = [MTLRenderPassDescriptor renderPassDescriptor];
        pass.depthAttachment.texture = close ? sunNear : light ? sunDepth : depth;
        pass.depthAttachment.clearDepth = 0;
        pass.depthAttachment.loadAction = MTLLoadActionClear;
        pass.depthAttachment.storeAction = MTLStoreActionStore;
        if (!light) {
            for (int i = 0; i < 4; ++i) {
                auto a = pass.colorAttachments[i];
                a.texture = i == 3 ? motion : i == 2 ? extra : i ? normal : base;
                a.loadAction = MTLLoadActionDontCare;
                a.storeAction = MTLStoreActionStore;
            }
        }
        auto enc = [cmd renderCommandEncoderWithDescriptor:pass];
        [enc setRenderPipelineState:close ? nearPipe : light ? shadowPipe : surface];
        [enc setDepthStencilState:depthState];
        [enc setVertexBytes:&globals length:sizeof(globals) atIndex:2];
        if (!light) {
            [enc setFragmentTexture:ground atIndex:0];
            [enc setFragmentTexture:cover atIndex:1];
            [enc setFragmentTexture:(world ? aggregate : ground) atIndex:2];
            [enc setFragmentTexture:(world ? relief : ground) atIndex:3];
            [enc setFragmentTexture:(world ? cracks : ground) atIndex:4];
            [enc setFragmentTexture:(world ? grass : ground) atIndex:5];
            [enc setFragmentTexture:(world ? grassNormal : ground) atIndex:6];
            [enc setFragmentTexture:layerColour atIndex:7];
            [enc setFragmentTexture:layerDetail atIndex:8];
            [enc setFragmentTexture:landCover atIndex:9];
            [enc setFragmentTexture:noises atIndex:10];
            [enc setFragmentTexture:openMap atIndex:11];
            [enc setFragmentTexture:levelMap atIndex:12];
            [enc setFragmentTexture:letters atIndex:13];
            [enc setFragmentTexture:sunDepth atIndex:14];
            [enc setFragmentTexture:sunNear atIndex:15];
            [enc setFragmentTexture:foliage atIndex:18];
            [enc setFragmentTexture:boreMap atIndex:19];
            [enc setFragmentBytes:&globals length:sizeof(globals) atIndex:2];
            [enc setFragmentBuffer:styles offset:0 atIndex:3];
            [enc setFragmentBuffer:lamps offset:0 atIndex:4];
        }
        auto submit = [&](const Mesh &m) {
            if (!m.copies)
                return;
            [enc setVertexBuffer:m.vertices offset:0 atIndex:0];
            [enc setVertexBuffer:m.instances offset:0 atIndex:1];
            [enc drawPrimitives:MTLPrimitiveTypeTriangle
                    vertexStart:0
                    vertexCount:m.count
                  instanceCount:m.copies];
        };
        if (!world) {
            for (auto &m : meshes)
                submit(m);
        } else {
            drawBlocks(enc, light, close);
            if (!light)
                [enc setRenderPipelineState:surface];
            for (int i = 1; i < treeBegin; ++i)
                submit(meshes[i]);
            for (auto &m : vegetation)
                submit(m);
            for (size_t i = 0; i < fleet.size() && !life; ++i) {
                if (i == 0 && (globals.driveInfo.z != 0 || globals.driveInfo.w != 0) && !light)
                    continue;
                submit(fleet[i]);
            }
            for (size_t i = 0; i < parkedFleet.size() && !life; ++i)
                submit(parkedFleet[i]);
            if (!light && globals.driveInfo.z != 0 && globals.driveInfo.w == 0)
                submit(trim);
            if (!light)
                drawEffects(enc);
            drawActors(enc, light, close);
            drawPeople(enc, light, close);
            drawGrove(enc, light, close);
        }
        [enc endEncoding];
    }
    void dispatch(id<MTLComputeCommandEncoder> enc, id<MTLComputePipelineState> pipe, Tex target) {
        [enc setComputePipelineState:pipe];
        [enc setBytes:&globals length:sizeof(globals) atIndex:0];
        [enc dispatchThreads:MTLSizeMake(target.width, target.height, 1)
            threadsPerThreadgroup:MTLSizeMake(16, 8, 1)];
        [enc endEncoding];
    }
    void sample(Cmd cmd, Camera cam, float time, float night, float jx, float jy, int pass) {
        if (driving && !world) {
            globals.driveInfo = {1, float(drive::count), 0, 0};
            for (int i = 0; i < drive::count; ++i)
                globals.cars[i] = drive::placement(i, time);
        }
        globals.eye = vec(cam.position, time);
        globals.right = vec(cam.right(), tan(cam.fov * rad * .5f));
        globals.up = vec(cam.up(), float(height) / width);
        globals.forward = vec(cam.forward(), night);
        globals.viewport.z = jx;
        globals.viewport.w = jy;
        globals.settings = {float(pass), float(numWakes), float(fast), cam.pitch};
        if (pass == 0 && !world)
            draw(cmd, true);
        draw(cmd, false);
        auto enc = [cmd computeCommandEncoder];
        [enc setTexture:base atIndex:0];
        [enc setTexture:normal atIndex:1];
        [enc setTexture:depth atIndex:2];
        [enc setTexture:sunDepth atIndex:3];
        [enc setTexture:sky atIndex:4];
        [enc setTexture:hdr atIndex:5];
        [enc setTexture:globals.driveInfo.w == 0 ? rear : base atIndex:6];
        [enc setTexture:globals.driveInfo.w == 0 ? leftMirror : base atIndex:7];
        [enc setTexture:globals.driveInfo.w == 0 ? rightMirror : base atIndex:8];
        [enc setTexture:extra atIndex:9];
        [enc setTexture:skyTable atIndex:10];
        [enc setTexture:openMap atIndex:11];
        [enc setTexture:levelMap atIndex:12];
        [enc setTexture:sunNear atIndex:13];
        [enc setTexture:noises atIndex:14];
        [enc setTexture:lampMap atIndex:15];
        [enc setTexture:boreMap atIndex:16];
        [enc setTexture:sunPort atIndex:17];
        [enc setBuffer:styles offset:0 atIndex:3];
        [enc setBuffer:meshes[0].vertices offset:0 atIndex:1];
        [enc setAccelerationStructure:city atBufferIndex:2];
        dispatch(enc, shade, hdr);
    }
#include "motor_render.inc"
#include "street_render.inc"
    void develop(Cmd cmd, Tex target) {
        Tex picture = settledFrames ? past : hdr;
        auto enc = [cmd computeCommandEncoder];
        [enc setTexture:picture atIndex:0];
        [enc setTexture:glow atIndex:1];
        dispatch(enc, bloom, glow);
        auto blit = [cmd blitCommandEncoder];
        [blit generateMipmapsForTexture:glow];
        [blit endEncoding];
        enc = [cmd computeCommandEncoder];
        [enc setTexture:picture atIndex:0];
        [enc setTexture:glow atIndex:1];
        [enc setTexture:target atIndex:2];
        [enc setTexture:cabin atIndex:3];
        dispatch(enc, finish, target);
    }
};
static void saveJpeg(string path, int w, int h, vector<unsigned char> pixels) {
    tjhandle compressor = tjInitCompress();
    unsigned char *data = nullptr;
    unsigned long size = 0;
    if (tjCompress2(compressor, pixels.data(), w, 0, h, TJPF_BGRA, &data, &size, TJSAMP_444, 96,
                    TJFLAG_ACCURATEDCT))
        fail("JPEG encode failed");
    ofstream file(path + ".part", ios::binary);
    file.write((char *)data, size);
    file.close();
    if (!file)
        fail("Cannot save " + path);
    fs::rename(path + ".part", path);
    tjFree(data);
    tjDestroy(compressor);
}
std::string choosePerthMode(int testChoice = 0);
static void viewer(bool test);
static void motorViewer(string mode);
int main(int argc, char **argv) {
    @autoreleasepool {
        NSBundle *bundle = NSBundle.mainBundle;
        bool packaged = [bundle.bundleIdentifier isEqualToString:@"com.github.elcronos.Perth"];
        try {
            if (packaged)
                fs::current_path(bundle.resourcePath.fileSystemRepresentation);
            string action = argc > 1 ? argv[1] : "";
            if (action == "test" && argc == 2) {
                if (choosePerthMode(1) != "aerial" || choosePerthMode(2) != "drive")
                    fail("The launcher selected the wrong viewer");
                cout << "PASS: aerial and street launcher" << endl;
                viewer(true);
                motorViewer("test");
                return 0;
            }
            if (action.empty() || (packaged && action != "aerial" && action != "drive" && action != "street" && action != "flight" &&
                                   action != "view")) {
                action = choosePerthMode();
                if (action.empty())
                    return 0;
                argc = 1;
            }
            if (action == "flight" || action == "view") {
                if (argc > 3 || (argc == 3 && string(argv[2]) != "test"))
                    fail("Use perth flight [test]");
                viewer(argc == 3);
                return 0;
            }
            if (action == "aerial") {
                if (argc > 2)
                    fail("Use perth aerial");
                motorViewer("aerial");
                return 0;
            }
            if (action == "drive" || action == "street") {
                string mode = argc > 2 ? argv[2] : "";
                if (argc > 3 || !(mode.empty() || mode == "test" ||
                    (!packaged && (mode == "proof" || mode == "demo" || mode == "story" ||
                     mode == "cinema" || mode == "scout" || mode == "riverside" || mode == "riverside4k" ||
                     mode == "survey" || mode == "foreshore" || mode == "junction"))))
                    fail("Use perth drive [test | proof | demo | story | cinema | scout | riverside | "
                         "riverside4k | survey | foreshore | junction]");
                motorViewer(mode);
                return 0;
            }
        } catch (const std::exception &e) {
            fail(e.what());
        }
        bool help = argc == 2 && string(argv[1]) == "--help";
        if (argc < 7) {
            auto &out = help ? cout : cerr;
            out << "perth                  Choose a mode\n"
                   "perth aerial           Fly over the live city\n"
                   "perth drive [test]     Drive and walk the live streets (alias: street)\n"
                   "perth flight [test]    The filmed flight with its timeline (alias: view)\n"
                   "perth test             Check the native viewers\n";
            out << "perth WIDTH HEIGHT SAMPLES FIRST LAST DIRECTORY [STEP] [--still | --portrait | --civic "
                    "| --drive]\nperth drive [proof | demo | story | cinema | scout | "
                    "riverside | riverside4k | survey | foreshore | junction]\n";
            return help ? 0 : 2;
        }
        auto integer = [](const char *s) {
            char *end = nullptr;
            long n = strtol(s, &end, 10);
            if (!*s || *end || n < 0 || n > 1000000)
                fail("Expected a non-negative integer");
            return int(n);
        };
        int w = integer(argv[1]), h = integer(argv[2]), samples = integer(argv[3]);
        int from = integer(argv[4]), to = integer(argv[5]), step = argc > 7 ? integer(argv[7]) : 1;
        string mode = argc > 8 ? argv[8] : "";
        bool driving = mode == "--drive";
        bool study = mode == "--civic";
        bool still = study || mode == "--still";
        bool portrait = mode == "--portrait";
        if (argc > 9 || (!mode.empty() && !still && !portrait && !driving))
            fail("Expected --still, --portrait, --drive or --civic");
        if (driving && (to >= 960 || 9 * w != 16 * h))
            fail("Drive mode expects 16:9 framing and frames 0 through 959");
        if (study && to >= int(sizeof(civic) / sizeof(civic[0])))
            fail("Civic Heart views are numbered 0 to 3");
        if (portrait && 5 * w != 4 * h)
            fail("Portrait framing requires a 4:5 output");
        if (w < 1 || h < 1 || samples < 1 || step < 1 || from > to)
            fail("Invalid dimensions, frame bounds or sample count");
        string dir = argv[6];
        fs::create_directories(dir);
        Engine renderer(w, h, false, driving);
        future<void> writer;
        double gpuTotal = 0, begin = seconds();
        int rendered = 0;
        for (int frame = from; frame <= to; frame += step) {
            @autoreleasepool {
                ostringstream filename;
                filename << dir << "/" << setw(4) << setfill('0') << frame << ".jpg";
                if (fs::exists(filename.str()))
                    continue;
                Cmd cmd = [renderer.queue commandBuffer];
                for (int s = 0; s < samples; ++s) {
                    float u = (s + .5f) / samples - .5f;
                    float t = (frame + (still ? 0.f : u * .43f)) / 24.f;
                    bool reveal = frame >= 960;
                    float simTime = reveal ? holdTime : std::clamp(t, 0.f, 40.f);
                    float jx = samples == 1 ? 0.f : u;
                    // Interleave a radical inverse with shutter time to decorrelate edge sampling.
                    unsigned int bits = static_cast<unsigned int>(s);
                    float jy = 0.f;
                    for (float weight = .5f; bits; weight *= .5f, bits >>= 1)
                        jy += (bits & 1) * weight;
                    jy += .5f / samples - .5f;
                    auto camera = driving ? drive::camera(t) : (reveal ? revealAt(t) : pathAt(simTime));
                    if (portrait)
                        framePortrait(camera, simTime, reveal ? t : 0.f);
                    float night = reveal ? smooth((t - 46.5f) / 7.f) : 0.f;
                    if (study) {
                        camera = civic[frame].camera;
                        night = civic[frame].night;
                    }
                    renderer.sample(cmd, camera, simTime, night, jx, jy, s);
                }
                renderer.develop(cmd, renderer.out);
                [cmd commit];
                [cmd waitUntilCompleted];
                check(cmd.error);
                gpuTotal += cmd.GPUEndTime - cmd.GPUStartTime;
                vector<unsigned char> pixels(size_t(w) * h * 4);
                [renderer.out getBytes:pixels.data()
                           bytesPerRow:w * 4
                            fromRegion:MTLRegionMake2D(0, 0, w, h)
                           mipmapLevel:0];
                if (writer.valid())
                    writer.get();
                writer = async(launch::async, saveJpeg, filename.str(), w, h, std::move(pixels));
                ++rendered;
                if (rendered < 5 || rendered % 10 == 0 || frame == to)
                    cout << frame << " | " << (seconds() - begin) / rendered << " s/frame, GPU "
                         << gpuTotal / rendered << " s/frame, elapsed " << seconds() << " s" << endl;
            }
        }
        if (writer.valid())
            writer.get();
        cout << "Complete " << rendered << " frames in " << seconds() << " s. GPU " << gpuTotal << " s."
             << endl;
        return 0;
    }
}
#include "viewer.hpp"

#include "motor_viewer.hpp"
