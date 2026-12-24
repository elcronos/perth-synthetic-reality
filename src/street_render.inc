// Engine methods for the live streets: the fleet's meshes, and what moves in each frame.
struct Rigged {
    Buffer mesh[3], cabin;
    int count[3] = {}, cabins = 0;
    simd_float4 rig[6];
};
vector<Rigged> rigs;
street::Life *life = nullptr; // set while the live streets are running
street::Effects *effects = nullptr;
vector<pair<int, int>> stripHeads; // signal and approach for each hand-made stop line
size_t sheets[2] = {}; // where the road furniture and the small print start in the city's buffer
vector<street::Fallen> fallen;
double toppledAt = 0;
Buffer rubberBuffer, pieceBuffer;
int pieceCount = 0;
Buffer actorBuffer;
Pipeline actorPipe, actorShadow, actorNear, personPipe, personShadow, personNear, treePipe, treeShadow, treeNear, personPort;
unique_ptr<street::Grove> grove;
Tex foliage;
vector<array<pair<Buffer, int>, street::Grove::levels + 1>> treeMeshes; // levels of detail, then the far shadow
street::Grove::Batch planted;
float treeRange = 0;
V treeEye{0, 0, 0};
Buffer figureMesh, bodyBuffer, boneBuffer;
Tex peoplePages, peopleRelief, peopleHair, peopleStrands; // the pictures of the figures, see streets/people_maps.py
Tex sunPort; // shadows of the people close by
static constexpr int portSize = 2048;
struct Sign {
    Buffer buffer;
    int count;
};
map<int, Sign> signCache; // destination boards by headsign and body

Pipeline actorRaster(NSString *vertex, bool colour, NSString *cut = nil) {
    auto p = [MTLRenderPipelineDescriptor new];
    p.vertexFunction = [library newFunctionWithName:vertex];
    p.depthAttachmentPixelFormat = MTLPixelFormatDepth32Float;
    if (colour) {
        p.fragmentFunction = materials(true);
        for (int i = 0; i < 4; ++i)
            p.colorAttachments[i].pixelFormat = i == 3 ? MTLPixelFormatRG16Float : MTLPixelFormatRGBA16Float;
    }
    if (cut)
        p.fragmentFunction = [library newFunctionWithName:cut];
    NSError *err = nil;
    Pipeline result = [dev newRenderPipelineStateWithDescriptor:p error:&err];
    check(err);
    return result;
}
Buffer shared(const void *bytes, size_t length) {
    if (!length)
        return [dev newBufferWithLength:256 options:MTLResourceStorageModeShared];
    return [dev newBufferWithBytes:bytes length:length options:MTLResourceStorageModeShared];
}
// The clothes of whoever comes close, at full size. They are read again each time, which takes a tenth of a second on
// a thread of its own, and hang on the longest unused of a few places.
static constexpr int clothSize = 2048;
struct Hanger {
    int figure = -1;
    long used = -1000;
} hangers[8];
Tex peopleCloth;
unique_ptr<street::Pack> closet;
std::future<vector<uint8_t>> parcel;
int parcelFor = -1;
// The clothes of a figure as RGBA, at full size or half of it.
vector<uint8_t> undress(tjhandle decoder, int figure, int side) const {
    const auto at = closet->get<int32_t>("at");
    const auto files = closet->get<uint8_t>("jpeg");
    vector<uint8_t> px(size_t(side) * side * 4);
    if (tjDecompress2(decoder, files.data + at.data[figure], at.data[figure + 1] - at.data[figure], px.data(), side, 0, side, TJPF_RGBA, 0))
        px.clear();
    return px;
}
void dress(long frame) {
    if (!peopleCloth)
        return;
    auto &near = life->nearest;
    for (auto &h : hangers)
        if (h.figure >= 0 && near[size_t(h.figure)] < 5)
            h.used = frame;
    if (parcel.valid() && parcel.wait_for(chrono::seconds(0)) == future_status::ready) {
        const auto cloth = parcel.get();
        auto &h = *std::min_element(begin(hangers), end(hangers), [](auto &a, auto &b) { return a.used < b.used; });
        // Frames still on their way may show what hangs here now.
        if (!cloth.empty() && h.used < frame - 6) {
            if (h.figure >= 0)
                life->wardrobe[size_t(h.figure)] = 0;
            h = {parcelFor, frame};
            life->wardrobe[size_t(parcelFor)] = 1 + int(&h - hangers);
            [peopleCloth replaceRegion:MTLRegionMake2D(0, 0, clothSize, clothSize) mipmapLevel:0 slice:NSUInteger(&h - hangers) withBytes:cloth.data() bytesPerRow:clothSize * 4 bytesPerImage:cloth.size()];
        }
    }
    if (parcel.valid() || std::none_of(begin(hangers), end(hangers), [&](auto &h) { return h.used < frame - 6; }))
        return;
    int next = -1;
    for (size_t i = 0; i < life->figures.figures.size(); ++i)
        if (near[i] < 4 && !life->wardrobe[i] && (next < 0 || near[i] < near[size_t(next)]))
            next = int(i);
    if (next < 0)
        return;
    parcelFor = next;
    parcel = std::async(std::launch::async, [this, next] {
        tjhandle decoder = tjInitDecompress();
        auto px = undress(decoder, next, clothSize);
        tjDestroy(decoder);
        return px.empty() ? px : street::Squeeze::picture(px.data(), clothSize, clothSize, 4);
    });
}
// Shadows of the people close by, with texels of three and a half millimetres: fine enough for a nose or a collar.
void drawPortraits(Cmd cmd, const Camera &cam) {
    globals.portX = {};
    if (!life || globals.sun.w <= 0 || std::none_of(life->troupe.begin(), life->troupe.end(), [](auto &g) { return g.lod != 1 && g.lod != 2; }))
        return;
    constexpr float reach = 3.6f, texel = 2 * reach / portSize;
    const V side = globals.lightX.xyz, rise = globals.lightY.xyz;
    V centre = cam.position + simd_normalize(V{cam.forward().x, 0, cam.forward().z} + V{1e-4f, 0, 0}) * 2.3f - V{0, .6f, 0};
    centre += side * (roundf(simd_dot(centre, side) / texel) * texel - simd_dot(centre, side)) +
              rise * (roundf(simd_dot(centre, rise) / texel) * texel - simd_dot(centre, rise));
    globals.portX = vec(side, reach);
    globals.portY = vec(rise, reach);
    globals.portC = vec(centre);
    auto pass = [MTLRenderPassDescriptor renderPassDescriptor];
    pass.depthAttachment.texture = sunPort;
    pass.depthAttachment.clearDepth = 0;
    pass.depthAttachment.loadAction = MTLLoadActionClear;
    pass.depthAttachment.storeAction = MTLStoreActionStore;
    auto enc = [cmd renderCommandEncoderWithDescriptor:pass];
    [enc setRenderPipelineState:personPort];
    [enc setDepthStencilState:depthState];
    [enc setVertexBytes:&globals length:sizeof(globals) atIndex:2];
    [enc setVertexBuffer:figures() offset:0 atIndex:0];
    [enc setVertexBuffer:boneBuffer offset:0 atIndex:3];
    [enc setFragmentTexture:peopleHair atIndex:17];
    for (auto &g : life->troupe) {
        if (g.lod == 1 || g.lod == 2)
            continue;
        auto &range = life->figures.figures[size_t(g.figure)].range[0];
        [enc setVertexBuffer:bodyBuffer offset:g.first * sizeof(street::Body2) atIndex:1];
        [enc drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:range[0] vertexCount:range[1] instanceCount:g.count];
    }
    [enc endEncoding];
}
Buffer figures() {
    if (!figureMesh) {
        const auto &m = life->figures.mesh;
        figureMesh = shared(m.data(), m.size() * sizeof(street::Vert));
    }
    return figureMesh;
}
// Decode the pictures of forty people and compress them for the graphics card, on all cores.
void loadPeople() {
    const street::Pack pack("streets/people-skin.gz");
    const auto files = pack.get<uint8_t>("jpeg");
    const auto at = pack.get<int32_t>("at");
    closet = make_unique<street::Pack>("streets/people-cloth.gz");
    constexpr int kinds = 6, wide = 2048, tall = 1024; // head, relief, nature, hair, cut, strands
    const int figures = int(at.size() - 1) / kinds;
    // Virtual Macs may lack block compression. They get plain pixels at half the size.
    const bool tight = dev.supportsBCTextureCompression;
    auto stack = [&](int w, int h, bool colour) {
        const int cut = tight ? 1 : 2;
        const auto format = colour ? (tight ? MTLPixelFormatBC7_RGBAUnorm_sRGB : MTLPixelFormatRGBA8Unorm_sRGB)
                                   : (tight ? MTLPixelFormatBC5_RGUnorm : MTLPixelFormatRG8Unorm);
        auto desc = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:format width:w / cut height:h / cut mipmapped:YES];
        desc.textureType = MTLTextureType2DArray;
        desc.arrayLength = figures;
        desc.usage = MTLTextureUsageShaderRead;
        desc.storageMode = MTLStorageModeShared;
        int levels = 1;
        while (min(w, h) / cut >> levels >= 4)
            ++levels;
        desc.mipmapLevelCount = levels;
        Tex t = [dev newTextureWithDescriptor:desc];
        if (!t)
            fail("Texture allocation failed");
        return t;
    };
    peoplePages = stack(wide, tall, true);
    peopleRelief = stack(wide, tall, false);
    peopleHair = stack(tall, tall, true);
    peopleStrands = stack(512, 256, false);
    if (tight) {
        auto desc = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:MTLPixelFormatBC7_RGBAUnorm_sRGB width:clothSize height:clothSize mipmapped:NO];
        desc.textureType = MTLTextureType2DArray;
        desc.arrayLength = size(hangers);
        desc.usage = MTLTextureUsageShaderRead;
        desc.storageMode = MTLStorageModeShared;
        peopleCloth = [dev newTextureWithDescriptor:desc];
    }
    std::mutex door;
    // Every smaller size of a picture. For hair, each keeps the share of the picture that the strands cover.
    auto file = [&](Tex t, int slice, vector<uint8_t> px, int w, int h, int parts, bool strands) {
        const float level = 105, share = strands ? street::Squeeze::share(px, level) : 0;
        for (int k = tight ? 0 : -1;; ++k) {
            if (k >= 0) {
                const auto data = tight ? street::Squeeze::picture(px.data(), w, h, parts) : px;
                const size_t row = tight ? size_t(w / 4) * 16 : size_t(w) * parts;
                std::lock_guard hold(door);
                [t replaceRegion:MTLRegionMake2D(0, 0, w, h) mipmapLevel:k slice:slice withBytes:data.data() bytesPerRow:row bytesPerImage:data.size()];
            }
            if (k + 1 >= int(t.mipmapLevelCount))
                break;
            px = street::Squeeze::half(px, w, h, parts, parts == 4);
            w /= 2;
            h /= 2;
            if (share > .01f)
                street::Squeeze::keep(px, share, level);
        }
    };
    std::atomic<int> next{0};
    std::atomic<bool> bad{false};
    auto work = [&] {
        tjhandle decoder = tjInitDecompress();
        auto open = [&](int slice, int kind, int w, int h, int format) {
            const int32_t from = at.data[slice * kinds + kind], to = at.data[slice * kinds + kind + 1];
            const int parts = format == TJPF_GRAY ? 1 : 4;
            vector<uint8_t> px;
            if (to == from)
                return px;
            int iw = 0, ih = 0, sub, space;
            const unsigned char *bytes = files.data + from;
            px.resize(size_t(w) * h * parts);
            if (tjDecompressHeader3(decoder, bytes, to - from, &iw, &ih, &sub, &space) || iw != w || ih != h ||
                tjDecompress2(decoder, bytes, to - from, px.data(), w, 0, h, format, 0))
                bad = true;
            return px;
        };
        // Two halves of a grey picture, one above the other, become the two numbers of each pixel.
        auto pair = [](const vector<uint8_t> &grey) {
            const size_t n = grey.size() / 2;
            vector<uint8_t> px(n * 2);
            for (size_t i = 0; i < n; ++i) { px[i * 2] = grey[i]; px[i * 2 + 1] = grey[n + i]; }
            return px;
        };
        // How light a kind of hair is, in the middle of its range. from: the first pixel of each row, low and high: its alpha.
        auto tone = [](const vector<uint8_t> &px, int w, int from, int low, int high) {
            std::array<int, 256> many{};
            int all = 0;
            for (size_t k = 0; k < px.size(); k += 4) {
                const int light = (px[k] + 2 * px[k + 1] + px[k + 2]) / 4;
                if (int(k / 4) % w >= from && px[k + 3] >= low && px[k + 3] <= high && light > 3) { ++many[size_t(light)]; ++all; }
            }
            int light = 0;
            for (int sum = 0; light < 255 && (sum += many[size_t(light)]) * 2 < all;)
                ++light;
            return all > 3000 ? float(light) : 0.f;
        };
        for (int i; (i = next++) < figures && !bad;) {
            // Clothes at half size on the left of the page, the head on the right, and what they are made of in alpha.
            auto cloth = undress(decoder, i, tall), head = open(i, 0, tall, tall, TJPF_RGBA), nature = open(i, 2, wide / 2, tall / 2, TJPF_GRAY);
            if (bad || cloth.empty())
                break;
            vector<uint8_t> page(size_t(wide) * tall * 4);
            for (int y = 0; y < tall; ++y) {
                memcpy(&page[size_t(y) * wide * 4], &cloth[size_t(y) * tall * 4], size_t(tall) * 4);
                memcpy(&page[(size_t(y) * wide + tall) * 4], &head[size_t(y) * tall * 4], size_t(tall) * 4);
                for (int x = 0; x < wide; ++x)
                    page[(size_t(y) * wide + x) * 4 + 3] = nature[size_t(y / 2) * (wide / 2) + x / 2];
            }
            const float painted = tone(page, wide, tall, 45, 118);
            file(peoplePages, i, std::move(page), wide, tall, 4, false);
            file(peopleRelief, i, pair(open(i, 1, wide, tall * 2, TJPF_GRAY)), wide, tall, 2, false);
            file(peopleStrands, i, pair(open(i, 5, 512, 512, TJPF_GRAY)), 512, 256, 2, false);
            auto hair = open(i, 3, tall, tall, TJPF_RGBA), cut = open(i, 4, tall, tall, TJPF_GRAY);
            if (hair.empty())
                continue;
            for (size_t k = 0; k < cut.size(); ++k)
                hair[k * 4 + 3] = cut[k];
            // Loose hair was painted apart from the hair on the head. Bring the two closer. Scarves and helmets are lighter than any hair.
            const float loose = tone(hair, tall, 0, 180, 255);
            if (painted > 0 && loose > 0 && painted < 155 && loose < 175) {
                const float gain = std::clamp(powf(painted / loose, .8f), .6f, 1.5f);
                for (size_t k = 0; k < hair.size(); ++k)
                    if (k % 4 != 3) hair[k] = uint8_t(min(255.f, hair[k] * gain + .5f));
            }
            file(peopleHair, i, std::move(hair), tall, tall, 4, true);
        }
        tjDestroy(decoder);
    };
    vector<std::thread> crew;
    for (int i = 1; i < std::clamp(int(std::thread::hardware_concurrency()), 1, 12); ++i)
        crew.emplace_back(work);
    work();
    for (auto &t : crew)
        t.join();
    if (bad)
        fail("Bad JPEG in streets/people-skin.gz");
}
void loadFleet() {
    actorPipe = actorRaster(@"actorVertex", true);
    actorShadow = actorRaster(@"actorLight", false);
    actorNear = actorRaster(@"actorNear", false);
    personPipe = actorRaster(@"personVertex", true, @"figure");
    personShadow = actorRaster(@"personLight", false);
    personNear = actorRaster(@"personNear", false);
    personPort = actorRaster(@"personPort", false, @"personCut");
    auto cockpit = street::build::openCabin(motor::interior());
    for (int type = 0; type < street::Classes; ++type) {
        auto m = street::buildModel(type);
        if (type < street::Ute)
            m.cabin = cockpit;
        Rigged r;
        for (int i = 0; i < 3; ++i) {
            r.count[i] = int(m.mesh[i].size());
            r.mesh[i] = shared(m.mesh[i].data(), m.mesh[i].size() * sizeof(street::Vert));
        }
        r.cabins = int(m.cabin.size());
        r.cabin = shared(m.cabin.data(), m.cabin.size() * sizeof(street::Vert));
        std::copy_n(m.hub, 4, r.rig);
        std::copy_n(m.hinge, 2, r.rig + 4);
        rigs.push_back(r);
    }
}
// Route number and destination on the front board, the kerbside window and the back.
Sign &busSign(int head, int model) {
    auto [it, fresh] = signCache.try_emplace(head * 4 + model - street::BusClass);
    if (!fresh)
        return it->second;
    street::Mesh out;
    const auto &font = streets->font;
    const string &number = life->transit.numbers[size_t(head)], &place = life->transit.heads[size_t(head)];
    const V ink = head % 3 ? V{1, .80f, .30f} : V{.96f, .97f, 1};
    const float glow = 2.7f;
    auto plan = street::build::busPlan(model - street::BusClass);
    if (model != street::Trailer) {
        size_t from = out.size();
        bool name = number.size() > 4;
        if (name)
            font.write(out, number, V{0, 2.60f, 0}, V{-1, 0, 0}, V{0, 1, 0}, .15f, ink, glow, .5f, 1.9f);
        else {
            font.write(out, number, V{-1.02f, 2.575f, 0}, V{-1, 0, 0}, V{0, 1, 0}, .20f, ink, glow, 1, .62f);
            font.write(out, place, V{1.02f, 2.615f, 0}, V{-1, 0, 0}, V{0, 1, 0}, .125f, ink, glow, 0, 1.28f);
        }
        // Follow the bowed board above the windscreen. It leans back towards the roof, so tall letters need bending too.
        street::Mesh flat(out.begin() + long(from), out.end());
        out.resize(from);
        for (size_t i = 0; i + 5 < flat.size(); i += 6) {
            constexpr int strips = 5;
            const street::Vert &a = flat[i], &b = flat[i + 1], &c = flat[i + 2], &d = flat[i + 5]; // lower left, lower right, upper right, upper left
            auto at = [&](bool right, int k) {
                const street::Vert &p = right ? b : a, &q = right ? c : d;
                const float t = float(k) / strips;
                street::Vert v = p;
                v.y += (q.y - p.y) * t; v.v += (q.v - p.v) * t;
                v.z = street::build::busNose(plan, v.x, v.y, .012f).z;
                return v;
            };
            for (int k = 0; k < strips; ++k)
                for (auto [right, up] : {pair{false, 0}, {true, 0}, {true, 1}, {false, 0}, {true, 1}, {false, 1}})
                    out.push_back(at(right, k + up));
        }
        font.write(out, number, V{-1.252f, 2.16f, plan.doors[0][1] + 1.35f}, V{0, 0, 1}, V{0, 1, 0}, .13f, ink, glow, .5f, .8f);
    }
    if (model != street::Bendy)
        font.write(out, number, V{.55f, 1.78f, plan.tail + .012f}, V{1, 0, 0}, V{0, 1, 0}, .19f, ink, glow, .5f, .7f);
    it->second = {shared(out.data(), out.size() * sizeof(street::Vert)), int(out.size())};
    return it->second;
}
void drawActors(id<MTLRenderCommandEncoder> enc, bool light, bool close) {
    if (!life || life->actors.empty())
        return;
    [enc setRenderPipelineState:close ? actorNear : light ? actorShadow : actorPipe];
    auto draw = [&](Buffer mesh, int count, size_t first, size_t copies) {
        if (!count || !copies)
            return;
        [enc setVertexBuffer:mesh offset:0 atIndex:0];
        [enc setVertexBuffer:actorBuffer offset:first * sizeof(street::Actor) atIndex:1];
        [enc drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:0 vertexCount:count instanceCount:copies];
    };
    const bool inside = globals.driveInfo.z != 0 || globals.driveInfo.w != 0;
    for (auto &g : life->groups) {
        if ((g.own && inside && !light) || (close && g.lod == 2))
            continue;
        const auto &r = rigs[size_t(g.model)];
        [enc setVertexBytes:r.rig length:sizeof(r.rig) atIndex:3];
        int lod = light ? max(g.lod, 1) : g.lod;
        draw(r.mesh[lod], r.count[lod], g.first, g.count);
        if (light) { // the sun falls through the windows of the bus that is ridden, onto its seats
            for (size_t i = g.first; i < g.first + g.count; ++i)
                if (int(life->actors[i].paint.w) & street::Boarded)
                    draw(r.cabin, r.cabins, i, 1);
            continue;
        }
        if (g.lod == 2)
            continue;
        for (size_t i = g.first; i < g.first + g.count; ++i) {
            auto open = life->actors[i].open;
            bool bus = g.model >= street::BusClass;
            bool boarded = int(life->actors[i].paint.w) & street::Boarded;
            if (boarded || open.x + open.y + open.z + open.w > 0)
                draw(r.cabin, r.cabins, i, 1);
            int head = life->boards[i];
            if (bus && head >= 0) {
                auto &sign = busSign(head, g.model);
                draw(sign.buffer, sign.count, i, 1);
            }
        }
    }
}
// Lift or lower the outer edge of the hand-made strip so that its lawns meet the general ground.
void knitStrip(vector<float> &street) {
    const auto &g = streets->ground;
    for (size_t i = 0; i + 15 < street.size(); i += 16) {
        float *v = &street[i];
        int kind = int(v[3] + .5f);
        if (kind != 5 && kind != 26 && kind != 27)
            continue;
        if (!g.inside(v[0], v[2], 4) || (g.coverAt(v[0], v[2]) & street::Ground::OnRoad))
            continue;
        bool in = false, out = false;
        street::P away{0, 0};
        for (int k = 0; k < 8; ++k) {
            street::P d{cosf(k * float(M_PI) / 4), sinf(k * float(M_PI) / 4)};
            bool c = streets->corridor(v[0] + 1.3f * d.x, v[2] + 1.3f * d.y);
            (c ? in : out) = true;
            away += c ? -d : d;
        }
        float level = g.surface(v[0], v[2]);
        if (!in || !out || simd_length(away) < .3f || fabsf(v[1] - level) > (kind == 5 ? .4f : 1.8f))
            continue;
        away = simd_normalize(away) * .5f;
        // Banks of the river keep their wall.
        if (fabsf(v[1] - level) > .4f && !(g.coverAt(v[0] + away.x * 3, v[2] + away.y * 3) & 31))
            continue;
        // Tuck the edge half a metre under its neighbour.
        v[0] += away.x;
        v[2] += away.y;
        v[1] = g.surface(v[0], v[2]) - .012f;
    }
}
// Gather the surveyed trees, the older scatter and new planting into one grove.
void growGrove(motor::Streets &detail) {
    grove = make_unique<street::Grove>(street::Pack("streets/trees.gz"));
    treePipe = actorRaster(@"treeVertex", true);
    treeShadow = actorRaster(@"treeLight", false);
    treeNear = actorRaster(@"treeNear", false, @"treeCut");
    auto today = [NSCalendar.currentCalendar components:NSCalendarUnitMonth | NSCalendarUnitDay fromDate:NSDate.date];
    grove->bloomShare = street::Grove::bloomOn(int(today.month), int(today.day));
    for (auto &t : detail.grove)
        grove->add({t.x, t.y, t.z}, t.height, t.kind, t.seed | 1u);
    constexpr int same[] = {street::Grove::Plane, street::Grove::BrushBox, street::Grove::RoughGum, street::Grove::Jacaranda};
    for (int m = 0; m < 4; ++m)
        for (size_t i = 0; i + 7 < detail.plants[m].size(); i += 8) {
            const float *p = &detail.plants[m][i];
            grove->add({p[0], p[1], p[2]}, p[3] * motor::Streets::tall[m], same[m], street::mix32(uint32_t(i * 4 + m)));
        }
    const auto &g = streets->ground;
    for (int file : {0, 1, 2, 3, 5, 6, 7, 10, 11}) {
        ifstream input("data/tree" + to_string(file) + ".inst", ios::binary);
        float p[8];
        const int model = file < 4 ? file : file < 10 ? file - 5 : (file - 10) * 2;
        for (uint32_t n = 0; input.read((char *)p, sizeof(p)); ++n) {
            if (!g.inside(p[0], p[2], 4) || detail.exclude(*world, p[0], p[2], file))
                continue;
            float y = p[1];
            if (!streets->corridor(p[0], p[2])) {
                if (g.onRoad(p[0], p[2]) || streets->cell(p[0], p[2]))
                    continue;
                y = g.surface(p[0], p[2]) - .04f;
            }
            uint32_t seed = street::mix32(n * 16 + uint32_t(file));
            bool bush = (g.coverAt(p[0], p[2]) & 31) == street::Ground::Bush;
            constexpr int wild[] = {street::Grove::Banksia, street::Grove::RoughGum, street::Grove::Sheoak, street::Grove::RoughGum, street::Grove::Banksia, street::Grove::Paperbark, street::Grove::RoughGum, street::Grove::Sheoak};
            constexpr int park[] = {street::Grove::RoughGum, street::Grove::Plane, street::Grove::Paperbark, street::Grove::Fig, street::Grove::Peppermint, street::Grove::BrushBox, street::Grove::LemonGum, street::Grove::Peppermint};
            int kind = (bush ? wild : park)[seed >> 29];
            float r = (seed & 1023) / 1024.f;
            grove->add({p[0], y, p[2]}, .5f * (p[3] * motor::Streets::tall[model] + street::Grove::usual(kind, r)), kind, seed);
        }
    }
    grove->plant(g, streets->network, [&](float x, float z, float r) {
        for (float a : {-r, 0.f, r})
            for (float b : {-r, 0.f, r})
                if (streets->cell(x + a, z + b) || streets->corridor(x + a, z + b) || g.onRoad(x + a * .6f, z + b * .6f))
                    return false;
        return true;
    });
    erase_if(grove->trees, [&](const street::Tree &t) {
        for (auto &c : streets->clearings)
            if (hypotf(t.at.x - c.x, t.at.z - c.y) < c.z)
                return true;
        return false;
    });
    for (auto &v : street::Scene::views)
        grove->keepView(g, {v.x, g.surface(v.x, v.z) + 1.3f, v.z}, v.from, v.to);
    for (auto &t : grove->trees) {
        int kind = int(t.look.w) / street::Grove::variants;
        if (kind < street::Grove::Shrub)
            streets->obstacles.posts.push_back({{t.at.x, t.at.z}, max(.07f, grove->models[size_t(t.look.w)].trunk * t.at.w), t.at.y - 1, t.at.y + 5, 0});
    }
    grove->finish(g);
    size_t triangles = 0;
    for (auto &m : grove->models) {
        array<pair<Buffer, int>, street::Grove::levels + 1> lods;
        for (int k = 0; k <= street::Grove::levels; ++k) {
            const auto &mesh = k < street::Grove::levels ? m.mesh[k] : m.shade;
            lods[k] = {shared(mesh.data(), mesh.size() * sizeof(street::Vert)), int(mesh.size())};
            triangles += mesh.size() / 3;
        }
        treeMeshes.push_back(lods);
    }
    cout << "Grove " << grove->trees.size() << " trees and bushes, " << triangles << " triangles in the models\n";
}
// The viewer that levels of detail follow, and how far trees are drawn.
void chooseTrees(V eye, float widest) {
    treeEye = eye;
    treeRange = widest;
}
void drawGrove(id<MTLRenderCommandEncoder> enc, bool light, bool close) {
    if (!grove)
        return;
    // Every camera and shadow map gets only the trees that it can see.
    const bool mirror = globals.driveInfo.w != 0;
    street::Grove::Sight sight;
    cullPlanes(light, close, sight.from, sight.planes);
    grove->choose(planted, treeEye, light ? min(treeRange, 2.4f * shadowReach + 300) : mirror ? min(treeRange, 600.f) : treeRange, sight, light, close);
    if (planted.trees.empty())
        return;
    Buffer trees = shared(planted.trees.data(), planted.trees.size() * sizeof(street::Tree));
    [enc setRenderPipelineState:close ? treeNear : light ? treeShadow : treePipe];
    if (close)
        [enc setFragmentTexture:foliage atIndex:18];
    constexpr int picture = street::Grove::levels - 1;
    for (auto &d : planted.draws) {
        // The picture level casts a plain crown. Mirrors are small enough for the next level down.
        int level = light ? (d.level == picture ? picture + 1 : close ? d.level : max(d.level, 1)) : mirror ? min(d.level + 1, picture) : d.level;
        auto &[mesh, count] = treeMeshes[size_t(d.model)][size_t(level)];
        if (!count)
            continue;
        [enc setVertexBuffer:mesh offset:0 atIndex:0];
        [enc setVertexBuffer:trees offset:d.first * sizeof(street::Tree) atIndex:1];
        [enc drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:0 vertexCount:count instanceCount:d.count];
    }
}
// Posts knocked down since the last frame, and those still falling.
void topple(double clock) {
    float dt = clamp(float(clock - toppledAt), 0.f, .1f);
    toppledAt = clock;
    auto all = (street::Vert *)meshes[0].vertices.contents;
    auto &things = life->scene.obstacles;
    for (auto &b : life->physics.broken) {
        const auto &post = things.posts[size_t(b.post)];
        street::Fallen f;
        for (auto &piece : things.pieces)
            if (piece.post == b.post) {
                size_t from = sheets[piece.sheet - 1] + piece.first;
                f.spans.push_back({from, piece.count});
                f.rest.insert(f.rest.end(), all + from, all + from + piece.count);
            }
        V way{b.push.x, 0, b.push.z};
        float speed = simd_length(way);
        if (f.rest.empty() || speed < .1f)
            continue;
        f.foot = {post.at.x, post.low + 1, post.at.y};
        f.along = way / speed;
        f.high = max(2.f, post.high - post.low - 1);
        f.speed = min(speed, 9.f) * .7f;
        f.spin = min(2.6f, speed / f.high);
        fallen.push_back(std::move(f));
        std::erase_if(lights, [&](F4 l) { return hypotf(l.x - post.at.x, l.z - post.at.y) < 3.4f && l.y > post.low + 4; });
    }
    life->physics.broken.clear();
    for (auto &f : fallen)
        f.step(dt, all);
}
void prepareEffects(V eye) {
    std::fill(std::begin(globals.puffs), std::end(globals.puffs), F4{});
    pieceCount = 0;
    if (!effects)
        return;
    auto &fx = *effects;
    constexpr size_t strip = 6 * sizeof(street::Vert);
    if (!rubberBuffer)
        rubberBuffer = shared(fx.rubber.data(), fx.rubber.size() * sizeof(street::Vert));
    for (; fx.fresh; --fx.fresh, fx.first = (fx.first + 1) % fx.most)
        memcpy((char *)rubberBuffer.contents + fx.first * strip, &fx.rubber[fx.first * 6], strip);
    fx.shape(eye);
    pieceCount = int(fx.pieces.size());
    if (pieceCount)
        pieceBuffer = shared(fx.pieces.data(), fx.pieces.size() * sizeof(street::Vert));
    for (size_t i = 0; i < min(fx.puffs.size(), std::size(globals.puffs)); ++i) {
        auto &q = fx.puffs[i];
        float fade = smooth(q.age * 8) * (1 - q.age / q.life);
        globals.puffs[i] = vec(q.at, floorf(q.radius * 64) + clamp(q.density * fade, 0.f, .98f));
    }
}
void drawEffects(id<MTLRenderCommandEncoder> enc) {
    if (!life || !rubberBuffer)
        return;
    auto draw = [&](Buffer mesh, size_t count) {
        [enc setVertexBuffer:mesh offset:0 atIndex:0];
        [enc setVertexBuffer:meshes[0].instances offset:0 atIndex:1];
        [enc drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:0 vertexCount:count];
    };
    draw(rubberBuffer, street::Effects::most * 6);
    if (pieceCount)
        draw(pieceBuffer, pieceCount);
}
void drawPeople(id<MTLRenderCommandEncoder> enc, bool light, bool close) {
    if (!life || life->bodies.empty())
        return;
    [enc setRenderPipelineState:close ? personNear : light ? personShadow : personPipe];
    [enc setVertexBuffer:figures() offset:0 atIndex:0];
    [enc setVertexBuffer:boneBuffer offset:0 atIndex:3];
    if (!light) {
        [enc setFragmentTexture:peopleCloth ? peopleCloth : peoplePages atIndex:22];
        [enc setFragmentTexture:peoplePages atIndex:16];
        [enc setFragmentTexture:peopleHair atIndex:17];
        [enc setFragmentTexture:peopleRelief atIndex:20];
        [enc setFragmentTexture:peopleStrands atIndex:21];
    }
    for (auto &g : life->troupe) {
        if (light && !close && g.lod == 2)
            continue;
        const int split = light || g.lod < 3 ? 1 : g.lod - 1, lod = g.lod > 2 ? 0 : g.lod;
        auto &range = life->figures.figures[size_t(g.figure)].range[light ? max(lod, 1) : lod];
        [enc setVertexBuffer:bodyBuffer offset:g.first * sizeof(street::Body2) atIndex:1];
        if (!light)
            [enc setVertexBytes:&split length:sizeof split atIndex:4];
        [enc drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:NSUInteger(range[0]) * split * split vertexCount:NSUInteger(range[1]) * split * split instanceCount:g.count];
    }
}
// Uniforms and instances for one live frame. focus is the player: at the wheel, on foot, or in the air.
struct LiveView {
    Camera camera;
    V focus;
    float yaw = 0, pitch = 0, roll = 0;
    bool cockpit = false;
    float nearest = 0; // near plane, or 0 for the usual one
};
// The three junctions modelled by hand on the foreshore follow the same plan as the traffic there.
F4 stripSignals() {
    const auto &plan = streets->signals;
    if (stripHeads.empty())
        for (const auto &stop : motor::Signals::lines) {
            pair<int, int> best{-1, 0};
            float most = 45;
            for (size_t i = 0; i < plan.list.size(); ++i)
                for (size_t k = 0; k < plan.list[i].in.size(); ++k) {
                    const auto &link = streets->network.links[size_t(plan.list[i].in[k].link)];
                    auto at = streets->network.on(link, link.stop, 0).at;
                    float d = simd_distance(street::P{at.x, at.z}, stop.centre);
                    if (d < most && simd_dot(street::heading(plan.list[i].in[k].yaw), stop.direction) > .8f) {
                        most = d;
                        best = {int(i), int(k)};
                    }
                }
            stripHeads.push_back(best);
        }
    F4 out{0, 0, 0, 0};
    for (int g = 0; g < 3; ++g)
        for (int side = 0; side < 2; ++side) {
            auto [signal, approach] = stripHeads[size_t(g + side * 3)];
            int now = signal < 0 ? 2 : int(plan.at(signal, approach, street::Signals::Main) + .5f);
            if (now < 2 && out[g] == 0)
                out[g] = (side ? -1.f : 1.f) * (now + 1);
        }
    return out;
}
// Eyes take a moment to get used to the tunnel, and less to get used to daylight again. So does a camera.
float adapted = 0, adaptedAt = 0;
V adaptedEye{0, 0, 0};
void adapt(V eye, float clock) {
    const auto &tunnel = streets->tunnel;
    const auto place = tunnel.at(eye);
    const float dark = tunnel.dark(eye), gone = clock - adaptedAt;
    if (gone < 0 || gone > 1 || simd_distance(eye, adaptedEye) > 30)
        adapted = dark;
    else
        adapted += (dark - adapted) * (1 - expf(-gone / (dark > adapted ? .55f : .30f)));
    adaptedAt = clock;
    adaptedEye = eye;
    globals.live.y = powf(openExposure, 1 - adapted) * powf(street::Tunnel::exposure, adapted);
    globals.boreLight = {street::Tunnel::lamps, 1 - globals.beam.w, adapted, place.inside ? max(0.f, min(place.from, place.to)) : 0.f};
}
void prepareLive(const LiveView &view, float clock) {
    adapt(view.camera.position, clock);
    globals.signals = stripSignals();
    auto &state = streets->signals.state;
    lamps = shared(state.data(), state.size() * sizeof(float));
    const auto &car = life->car;
    globals.controls = {car.wheelAngle * car.machine->steering, car.speed(), view.pitch, float(life->braking)};
    globals.instruments = {car.rpm / 8000.f, fabsf(car.speed()) / 50.f, 0, 0};
    globals.driver = vec(view.focus, view.yaw);
    globals.pose = {view.roll, view.nearest, 0, 0};
    auto range = [&](F4 a) { return simd_length_squared(a.xyz - view.focus); };
    size_t count = min(lights.size(), std::size(globals.lamps));
    std::partial_sort(lights.begin(), lights.begin() + count, lights.end(),
                      [&](F4 a, F4 b) { return range(a) < range(b); });
    std::copy_n(lights.begin(), count, globals.lamps);
    size_t roots = min(palmBases.size(), std::size(globals.roots));
    std::partial_sort(palmBases.begin(), palmBases.begin() + roots, palmBases.end(),
                      [&](F4 a, F4 b) { return range(a) < range(b); });
    std::copy_n(palmBases.begin(), roots, globals.roots);
    globals.instruments.w = float(roots);
    topple(clock);
    prepareEffects(view.camera.position);
    life->crowd.lookFrom(view.camera.position, view.camera.forward(), view.camera.fov, float(height) / width);
    life->cast(view.camera.position, clock);
    dress(ticks);
    actorBuffer = shared(life->actors.data(), life->actors.size() * sizeof(street::Actor));
    bodyBuffer = shared(life->bodies.data(), life->bodies.size() * sizeof(street::Body2));
    boneBuffer = shared(life->bones.data(), life->bones.size() * sizeof(F4));
    auto &shades = life->shades;
    std::stable_partition(shades.begin(), shades.end(), [](const auto &s) { return s.bulk.z > 0; });
    int lit = 0;
    for (size_t i = 0; i < shades.size(); ++i) {
        globals.cars[i] = shades[i].pose;
        globals.bulk[i] = shades[i].bulk;
        lit += shades[i].bulk.z > 0;
    }
    globals.driveInfo = {2, float(shades.size()), float(view.cockpit), 0};
    globals.instruments.z = float(lit);
    // Trees near the viewer. From high up the whole region has to stay planted.
    float lift = max(0.f, view.camera.position.y - 30);
    chooseTrees(view.camera.position, min(5200.f, 1100 + lift * 22));
    vegetation.clear();
    for (size_t i = treeBegin; i < meshes.size(); i++) {
        const Mesh &m = meshes[i];
        const F4 *p = (const F4 *)m.instances.contents;
        vector<F4> instances;
        float radius = m.visibility > 0 ? m.visibility : m.count > 30000 ? 66.f : m.count > 4500 ? 268.f : 620.f;
        if (radius > 600)
            radius += lift * 14;
        for (int j = 0; j < m.copies; ++j, p += 2) {
            float dx = p[0].x - view.camera.position.x, dz = p[0].z - view.camera.position.z;
            if (dx * dx + dz * dz < radius * radius) {
                instances.push_back(p[0]);
                instances.push_back(p[1]);
            }
        }
        auto subset = m;
        subset.copies = int(instances.size() / 2);
        if (subset.copies)
            subset.instances = shared(instances.data(), instances.size() * sizeof(F4));
        vegetation.push_back(subset);
    }
}
void liveFrame(Cmd cmd, const LiveView &view, float clock, float night, int samples = 1) {
    prepareLive(view, clock);
    if (samples > 1) {
        settledFrames = 0;
        globals.pose.z = globals.pose.w = 0;
        present(cmd, view.camera, clock, night, view.pitch, view.cockpit, samples, -1);
        return;
    }
    // Sample a new point inside the pixels every frame, on a sequence that fills them evenly.
    auto radical = [](int i, int base) {
        float f = 1, r = 0;
        for (; i; i /= base)
            r += (f /= base) * float(i % base);
        return r - .5f;
    };
    int step = 1 + ticks++ % 16;
    jitter[0] = radical(step, 2);
    jitter[1] = radical(step, 3);
    // Cuts start a new average.
    if (simd_distance(view.camera.position, lastEye) > 12)
        settledFrames = 0;
    if (!settledFrames)
        remember(view);
    lastEye = view.camera.position;
    settledFrames = min(settledFrames + 1, 64);
    globals.pose.z = float(settledFrames);
    globals.pose.w = 1;
    present(cmd, view.camera, clock, night, view.pitch, view.cockpit, samples, -1);
    jitter[0] = jitter[1] = 0;
    auto enc = [cmd computeCommandEncoder];
    [enc setTexture:hdr atIndex:0];
    [enc setTexture:past atIndex:1];
    [enc setTexture:settled atIndex:2];
    [enc setTexture:depth atIndex:3];
    [enc setTexture:motion atIndex:4];
    dispatch(enc, average, settled);
    swap(settled, past);
    remember(view);
}
Tex motion, rearMotion, settled, past;
id<MTLComputePipelineState> average;
float jitter[2] = {0, 0};
int settledFrames = 0, ticks = 0;
V lastEye{0, 0, 0};
// Keep this frame's camera and car for the next one.
void remember(const LiveView &view) {
    const Camera &c = view.camera;
    globals.wasEye = vec(c.position, view.pitch);
    globals.wasRight = vec(c.right(), tan(c.fov * rad * .5f));
    globals.wasUp = vec(c.up(), float(height) / width);
    globals.wasForward = vec(c.forward(), view.roll);
    globals.wasDriver = vec(view.focus, view.yaw);
}
