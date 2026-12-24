#pragma once

#import <AppKit/AppKit.h>
#include "motor_cruise.hpp"
#include "street_play.hpp"
#include <algorithm>
#include <cmath>
#include <functional>

namespace motorhud {
inline NSColor *ink(unsigned rgb, CGFloat a = 1) {
    return [NSColor colorWithSRGBRed:(rgb >> 16) / 255.
                               green:((rgb >> 8) & 255) / 255.
                                blue:(rgb & 255) / 255.
                               alpha:a];
}
constexpr unsigned snow = 0xf5f7f7, amber = 0xffca75, ocean = 0x0a1824, aqua = 0x8ee4e5;

inline void box(NSRect r, CGFloat radius, NSColor *fill, NSColor *line = nil) {
    auto path = [NSBezierPath bezierPathWithRoundedRect:r xRadius:radius yRadius:radius];
    [fill setFill];
    [path fill];
    if (line) {
        [line setStroke];
        [path stroke];
    }
}

inline void dot(CGFloat x, CGFloat y, CGFloat r, NSColor *fill) {
    [fill setFill];
    [[NSBezierPath bezierPathWithOvalInRect:NSMakeRect(x - r, y - r, r * 2, r * 2)] fill];
}

// x is the leading edge, centre, or trailing edge according to anchor.
inline void text(NSString *s, CGFloat x, CGFloat y, CGFloat size, NSColor *color, CGFloat anchor = 0,
                 NSFontWeight weight = NSFontWeightMedium, CGFloat kern = 0) {
    auto font = [NSFont monospacedDigitSystemFontOfSize:size weight:weight];
    auto attrs =
        @{NSFontAttributeName : font,
          NSForegroundColorAttributeName : color,
          NSKernAttributeName : @(kern)};
    auto extent = [s sizeWithAttributes:attrs];
    [s drawAtPoint:NSMakePoint(x - extent.width * anchor, y - extent.height * .5) withAttributes:attrs];
}

// Map bounds in scene metres: those of portable/collision.py for the filmed drives, a wider square for the
// live streets. Map coordinates share the flipped view's positive-down axis, so clockwise angles are positive.
inline CGFloat west = -2400, north = -2600, span = 4800;

// Suppress the white markings in the map base, then burn in only
// the drivable segments, using the same widths as the simulation. Both views
// sample this one image, including during turns in the inset.
inline CGImageRef atlas(const motor::World &world) {
    auto image = [[NSImage alloc] initWithContentsOfFile:@"portable/minimap.jpg"];
    CGImageRef src = [image CGImageForProposedRect:nullptr context:nil hints:nil];
    if (!src)
        return nullptr;
    auto w = CGImageGetWidth(src), h = CGImageGetHeight(src);
    auto cs = CGColorSpaceCreateWithName(kCGColorSpaceSRGB);
    auto ctx = CGBitmapContextCreate(nullptr, w, h, 8, 4 * w, cs, kCGImageAlphaNoneSkipLast);
    CGColorSpaceRelease(cs);
    if (!ctx)
        return CGImageRetain(src);
    CGContextDrawImage(ctx, CGRectMake(0, 0, w, h), src);
    auto p = (unsigned char *)CGBitmapContextGetData(ctx);
    for (size_t i = 0; i < w * h; ++i, p += 4) {
        int r = p[0], g = p[1], b = p[2];
        int v = (r + g + b) / 3;
        v = std::min(v, 203);
        int green = std::clamp(g - r, 0, 18);
        if (b - r > 24 && b > g) {
            p[0] = v / 14;
            p[1] = v / 4;
            p[2] = v / 3;
        } else {
            p[0] = v / 5;
            p[1] = v / 5 + 11 + green;
            p[2] = v / 5 + 18;
        }
    }
    CGContextTranslateCTM(ctx, 0, h);
    CGContextScaleCTM(ctx, w / span, -CGFloat(h) / span);
    CGContextTranslateCTM(ctx, -west, -north);
    CGContextSetLineCap(ctx, kCGLineCapRound);
    CGContextSetRGBStrokeColor(ctx, .79, .86, .86, 1);
    world.eachRoadSegment([&](float x, float z, float bx, float bz, float width) {
        CGContextSetLineWidth(ctx, width);
        CGContextMoveToPoint(ctx, x, z);
        CGContextAddLineToPoint(ctx, bx, bz);
        CGContextStrokePath(ctx);
    });
    auto result = CGBitmapContextCreateImage(ctx);
    CGContextRelease(ctx);
    return result;
}

// The map of the live streets, drawn from their own land cover, houses and carriageways.
inline CGImageRef liveAtlas(const street::Scene &s) {
    using street::Ground;
    const auto &g = s.ground;
    west = g.x0;
    span = std::max(g.x1 - g.x0, g.z1 - g.z0);
    north = (g.z0 + g.z1 - span) / 2;
    constexpr int side = 3100;
    auto cs = CGColorSpaceCreateWithName(kCGColorSpaceSRGB);
    auto ctx = CGBitmapContextCreate(nullptr, side, side, 8, 4 * side, cs, kCGImageAlphaNoneSkipLast);
    CGColorSpaceRelease(cs);
    if (!ctx)
        return nullptr;
    const unsigned river = 0x0a2432, plain = 0x222e34, park = 0x1c4137, bush = 0x17362e;
    auto p = (unsigned char *)CGBitmapContextGetData(ctx);
    for (int j = 0; j < side; ++j)
        for (int i = 0; i < side; ++i) {
            float x = west + (i + .5f) * span / side, z = north + (j + .5f) * span / side;
            unsigned c = 0x14222b;
            if (g.inside(x, z)) {
                int cover = g.coverAt(x, z), kind = cover & 31;
                c = kind == Ground::Void || kind == Ground::Pool ? river : kind == Ground::Grass || kind == Ground::Court ? park
                    : kind == Ground::Bush || kind == Ground::Bed ? bush : kind == Ground::Beach ? 0x4a4c44 : kind == Ground::Rail ? 0x2b3039 : plain;
                if (s.cell(x, z))
                    c = 0x3a474f;
                else if (cover & Ground::OnPath)
                    c = kind == Ground::Bush || kind == Ground::Grass ? 0x3c5a50 : 0x35434a;
            }
            auto q = p + 4 * (size_t(j) * side + i);
            q[0] = c >> 16;
            q[1] = c >> 8 & 255;
            q[2] = c & 255;
            q[3] = 255;
        }
    CGContextTranslateCTM(ctx, 0, side);
    CGContextScaleCTM(ctx, side / span, -side / span);
    CGContextTranslateCTM(ctx, -west, -north);
    CGContextClipToRect(ctx, CGRectMake(g.x0, g.z0, g.x1 - g.x0, g.z1 - g.z0));
    CGContextSetLineCap(ctx, kCGLineCapRound);
    CGContextSetLineJoin(ctx, kCGLineJoinRound);
    // Tunnels first, then lanes and drives, so that the main roads lie on top.
    const auto &net = s.network;
    for (int rank = -1; rank < 6; ++rank)
        for (const auto &l : net.links) {
            const bool bore = l.flags & street::Network::Bore;
            if ((bore ? -1 : std::clamp(l.rank, 0, 5)) != rank || (l.twin >= 0 && l.twin < int(&l - net.links.data())))
                continue;
            CGFloat v = l.flags & street::Network::Tunnel ? .30 : bore ? .60 : rank < 1 ? .42 : rank < 2 ? .62 : rank < 3 ? .74 : .86;
            CGContextSetRGBStrokeColor(ctx, v * .93, v, v, 1);
            CGContextSetLineWidth(ctx, std::max<CGFloat>(l.width, rank < 1 ? 3 : 6));
            CGContextBeginPath(ctx);
            for (int k = 0; k < l.count; ++k) {
                auto q = net.points[size_t(l.first + k)];
                k ? CGContextAddLineToPoint(ctx, q.x, q.z) : CGContextMoveToPoint(ctx, q.x, q.z);
            }
            static const CGFloat dashes[] = {16, 11};
            CGContextSetLineCap(ctx, bore ? kCGLineCapButt : kCGLineCapRound);
            CGContextSetLineDash(ctx, 0, bore ? dashes : nullptr, bore ? 2 : 0);
            CGContextStrokePath(ctx);
        }
    auto result = CGBitmapContextCreateImage(ctx);
    CGContextRelease(ctx);
    return result;
}

struct Place {
    CGFloat x, z;
    NSString *name;
};
static const Place places[] = {{-1218, -1528, @"West Perth"}, {335, -1516, @"Northbridge"},
                               {511, -884, @"Perth Station"}, {1855, -857, @"East Perth"},
                               {-1034, -210, @"Kings Park"},  {145, -319, @"Elizabeth Quay"},
                               {1325, 90, @"Riverside Dr"},   {-360, 1585, @"South Perth"},
                               {-1775, 473, @"DNA Tower"}};
// Beyond the older map.
static const Place farPlaces[] = {{-2760, -1330, @"Subiaco"}, {-2960, 1330, @"Crawley"}, {520, 2560, @"Como"},
                                  {2720, 1480, @"Victoria Park"}};
template <class F> void eachPlace(bool live, F f) {
    for (const auto &p : places)
        f(p);
    if (live)
        for (const auto &p : farPlaces)
            f(p);
}
// Logical points at a 720-point window height. One shared layout for drawing
// and hit testing, independent of the screen's backing scale.
inline NSRect cityRect(NSSize size) {
    CGFloat scale = std::min(size.height / 720, size.width / 1180);
    return NSMakeRect((size.width - 1094 * scale) / 2, (size.height - 604 * scale) / 2, 604 * scale,
                      604 * scale);
}
struct Gallery {
    NSRect image, previous, next, jump, streetView, source, license;
    CGFloat scale;
    explicit Gallery(NSSize size) {
        auto chart = cityRect(size);
        scale = chart.size.width / 604;
        auto rect = [&](CGFloat x, CGFloat y, CGFloat w, CGFloat h) {
            return NSMakeRect(NSMaxX(chart) + (40 + x) * scale, NSMinY(chart) + y * scale, w * scale,
                              h * scale);
        };
        previous = rect(368, -46, 36, 34);
        next = rect(414, -46, 36, 34);
        image = rect(0, 0, 450, 284);
        source = rect(0, 329, 310, 30);
        license = rect(310, 329, 140, 30);
        jump = rect(0, 477, 450, 48);
        streetView = rect(0, 539, 450, 65);
    }
};
inline Place subject(NSDictionary *photo) {
    return {([photo[@"lon"] doubleValue] - 115.855) * 94500, (-31.96 - [photo[@"lat"] doubleValue]) * 110890,
            photo[@"name"]};
}
inline NSPoint marker(NSRect r, const Place &p) {
    return NSMakePoint(r.origin.x + (p.x - west) * r.size.width / span,
                       r.origin.y + (p.z - north) * r.size.height / span);
}
inline NSRect caption(NSRect map, NSPoint p, NSString *name, NSPoint driver, CGFloat scale, NSPoint selected) {
    CGFloat width = [name sizeWithAttributes:@{
                        NSFontAttributeName : [NSFont systemFontOfSize:12 weight:NSFontWeightSemibold]
                    }]
                        .width +
                    16;
    // The labels and their hit areas move together, away from the photo
    // marker and the car. Try the two sides when north and south are busy.
    CGFloat w = width * scale, h = 21 * scale, gap = 16 * scale;
    CGFloat x = std::clamp(p.x - w / 2, NSMinX(map) + 5 * scale, NSMaxX(map) - 5 * scale - w);
    auto above = NSMakeRect(x, p.y - gap - h, w, h);
    for (auto rect :
         {above, NSMakeRect(x, p.y + gap, w, h), NSMakeRect(p.x - gap - w, p.y - h / 2, w, h),
          NSMakeRect(p.x + gap, p.y - h / 2, w, h)}) {
        auto bounds = NSInsetRect(rect, -13 * scale, -13 * scale);
        if (!NSPointInRect(driver, bounds) && !NSPointInRect(selected, bounds))
            return rect;
    }
    return above;
}

inline void arrow(CGContextRef ctx, CGFloat x, CGFloat y, CGFloat yaw) {
    CGContextSaveGState(ctx);
    CGContextTranslateCTM(ctx, x, y);
    CGContextRotateCTM(ctx, yaw);
    dot(0, 0, 15, ink(amber, .21));
    CGContextMoveToPoint(ctx, 0, -12);
    CGContextAddLineToPoint(ctx, 8.5, 9);
    CGContextAddLineToPoint(ctx, 0, 5);
    CGContextAddLineToPoint(ctx, -8.5, 9);
    CGContextClosePath(ctx);
    CGContextSetLineWidth(ctx, 2.3);
    CGContextSetLineJoin(ctx, kCGLineJoinRound);
    CGContextSetStrokeColorWithColor(ctx, ink(ocean).CGColor);
    CGContextSetFillColorWithColor(ctx, ink(amber).CGColor);
    CGContextDrawPath(ctx, kCGPathFillStroke);
    CGContextRestoreGState(ctx);
}
} // namespace motorhud

@interface MotorHUD : NSView
@property(nonatomic, assign) motor::World *world;
@property(nonatomic, assign) const motor::Foreshore *route;
@property(nonatomic, assign) const street::Play *play; // the live streets, or null
@property(nonatomic) std::function<bool(float, float, float)> land; // puts the car on a live street: x, z, yaw
@property(nonatomic) BOOL mapOpen, minimal, cockpit, quality, paused, help, routeFinished;
@property(nonatomic) float fps, night;
@property(nonatomic, readonly) NSInteger photoIndex;
@property(nonatomic, readonly) NSInteger photoCount;
@property(nonatomic, readonly) BOOL visitedSite;
@property(nonatomic, copy) NSString *landmark;
@property(nonatomic, readonly) Camera viewpoint;
@property(nonatomic) Camera comparisonView;
- (BOOL)teleportAtX:(float)x y:(float)y;
@end

@interface MotorHUD (StreetView)
- (void)openStreetView;
@end

@implementation MotorHUD {
    CGImageRef _atlas;
    NSArray<NSDictionary *> *_photos;
    NSImage *_image;
    NSTimeInterval _missUntil;
}
- (instancetype)initWithFrame:(NSRect)frame {
    if ((self = [super initWithFrame:frame])) {
        self.wantsLayer = YES;
        self.autoresizingMask = NSViewWidthSizable | NSViewHeightSizable;
        auto data = [NSData dataWithContentsOfFile:@"references/photos.json"];
        if (data) {
            id records = [NSJSONSerialization JSONObjectWithData:data options:0 error:nil];
            if ([records isKindOfClass:NSArray.class])
                _photos = records;
        }
        _photoIndex = _photos.count > 1 ? 1 : 0;
    }
    return self;
}
- (void)setWorld:(motor::World *)world {
    if (_world == world)
        return;
    _world = world;
    if (_atlas)
        CGImageRelease(_atlas);
    _atlas = world ? motorhud::atlas(*world) : nullptr;
}
- (void)setPlay:(const street::Play *)play {
    _play = play;
    if (!play)
        return;
    if (_atlas)
        CGImageRelease(_atlas);
    _atlas = motorhud::liveAtlas(play->life.scene);
}
- (BOOL)placeAtX:(float)x z:(float)z yaw:(float)yaw {
    return _play && _land ? _land(x, z, yaw) : _world->teleport(x, z, yaw);
}
- (void)dealloc {
    if (_atlas)
        CGImageRelease(_atlas);
}
- (BOOL)isFlipped {
    return YES;
}
- (NSInteger)photoCount {
    return _photos.count;
}
- (BOOL)isOpaque {
    return NO;
}
- (NSView *)hitTest:(NSPoint)point {
    return nil;
}

- (BOOL)teleportAtX:(float)x y:(float)y {
    using namespace motorhud;
    if (!_world || !_mapOpen)
        return NO;
    auto r = cityRect(self.bounds.size);
    auto mouse = NSMakePoint(x, y);
    Gallery g(self.bounds.size);
    NSPoint selected = NSMakePoint(-100, -100);
    _visitedSite = NO;
    if (NSPointInRect(mouse, g.streetView)) {
        [self openStreetView];
        return NO;
    }
    if (_photos.count) {
        BOOL back = NSPointInRect(mouse, g.previous);
        if (back || NSPointInRect(mouse, g.next)) {
            NSInteger n = _photos.count;
            _photoIndex = (_photoIndex + (back ? n - 1 : 1)) % n;
            _image = nil;
            _missUntil = 0;
            [self setNeedsDisplay:YES];
            return NO;
        }
        auto photo = _photos[_photoIndex];
        BOOL source = NSPointInRect(mouse, g.source);
        if (source || NSPointInRect(mouse, g.license)) {
            NSURL *url = [NSURL URLWithString:photo[source ? @"source" : @"licenseURL"]];
            NSString *host = source ? @"commons.wikimedia.org" : @"creativecommons.org";
            if ([url.scheme isEqualToString:@"https"] && [url.host isEqualToString:host])
                [NSWorkspace.sharedWorkspace openURL:url];
            return NO;
        }
        auto p = subject(photo);
        selected = marker(r, p);
        CGFloat distance = std::hypot(x - selected.x, y - selected.y);
        // At Perth Station the photo and the original pin are only a few
        // points apart. Give the closer of the two targets priority.
        bool hit = distance < 10 * g.scale;
        if (hit)
            eachPlace(_play, [&](const Place &site) {
                auto pt = marker(r, site);
                if (std::hypot(x - pt.x, y - pt.y) < distance)
                    hit = false;
            });
        if (NSPointInRect(mouse, g.jump) || hit) {
            // The visible facade and the nearby lane are separate. For
            // example, the Quay footbridge has no vehicle access.
            NSArray *road = photo[@"approach"], *view = photo[@"view"];
            BOOL ok =
                road.count == 3 && view.count == 6 &&
                [self placeAtX:[road[0] floatValue] z:[road[1] floatValue] yaw:[road[2] floatValue] * rad];
            if (ok) {
                _visitedSite = YES;
                self.landmark = photo[@"name"];
                _viewpoint = {{[view[0] floatValue], [view[1] floatValue], [view[2] floatValue]},
                              [view[3] floatValue],
                              [view[4] floatValue],
                              0,
                              [view[5] floatValue]};
            }
            _missUntil = ok ? 0 : NSDate.timeIntervalSinceReferenceDate + 2;
            return ok;
        }
    }
    if (!NSPointInRect(mouse, r))
        return NO;
    float px = west + (x - r.origin.x) * span / r.size.width;
    float pz = north + (y - r.origin.y) * span / r.size.height;
    float yaw = _world->player.yaw;
    auto driver = marker(r, {_world->player.x, _world->player.z, nil});
    bool found = false;
    eachPlace(_play, [&](const Place &p) {
        auto pt = marker(r, p);
        if (!found && (std::hypot(x - pt.x, y - pt.y) < 10 * g.scale ||
                       NSPointInRect(mouse, caption(r, pt, p.name, driver, g.scale, selected)))) {
            found = true;
            px = p.x;
            pz = p.z;
            // Face up the street into the CBD, away from the quay promenade.
            if ([p.name isEqualToString:@"Perth Station"] || [p.name isEqualToString:@"Riverside Dr"])
                yaw = -69 * rad;
            if ([p.name isEqualToString:@"Elizabeth Quay"])
                yaw = 0;
        }
    });
    BOOL ok = [self placeAtX:px z:pz yaw:yaw];
    _missUntil = ok ? 0 : NSDate.timeIntervalSinceReferenceDate + 2;
    return ok;
}

- (void)drawChart:(NSRect)frame full:(BOOL)full {
    using namespace motorhud;
    auto ctx = NSGraphicsContext.currentContext.CGContext;
    auto &car = _world->player;
    CGFloat cx = NSMidX(frame), cy = NSMidY(frame), radius = frame.size.width / 2;
    CGFloat zoom = full ? frame.size.width / span : radius / 135;
    CGFloat x = full ? west + span / 2 : car.x, z = full ? north + span / 2 : car.z;
    CGFloat yaw = full ? 0 : -car.yaw;
    CGFloat corner = full ? 13 : radius;
    box(NSInsetRect(frame, -3, -3), corner + 3, ink(ocean, .84), ink(snow, .41));
    CGContextSaveGState(ctx);
    [[NSBezierPath bezierPathWithRoundedRect:frame xRadius:corner yRadius:corner] addClip];
    CGContextTranslateCTM(ctx, cx, cy);
    CGContextRotateCTM(ctx, yaw);
    CGContextScaleCTM(ctx, zoom, zoom);
    CGContextTranslateCTM(ctx, -x, -z);
    if (_atlas) {
        CGContextSaveGState(ctx);
        CGContextTranslateCTM(ctx, west, north + span);
        CGContextScaleCTM(ctx, 1, -1);
        CGContextSetInterpolationQuality(ctx, full ? kCGInterpolationHigh : kCGInterpolationLow);
        if (full) {
            CGContextDrawImage(ctx, CGRectMake(0, 0, span, span), _atlas);
        } else {
            // The inset only sees 270 m across. Crop before rotating to
            // avoid colour-converting the entire texture on each turn.
            CGFloat scale = CGImageGetWidth(_atlas) / span;
            CGRect part = CGRectIntegral(
                CGRectMake((x - west - 145) * scale, (z - north - 145) * scale, 290 * scale, 290 * scale));
            part = CGRectIntersection(part, CGRectMake(0, 0, span * scale, span * scale));
            if (!CGRectIsEmpty(part)) {
                auto tile = CGImageCreateWithImageInRect(_atlas, part);
                if (tile) {
                    CGContextDrawImage(ctx,
                                       CGRectMake(part.origin.x / scale, span - CGRectGetMaxY(part) / scale,
                                                  part.size.width / scale, part.size.height / scale),
                                       tile);
                    CGImageRelease(tile);
                }
            }
        }
        CGContextRestoreGState(ctx);
    }
    if (_route) {
        // Draw the remaining journey in the same coordinate transform as
        // the map. The inset needs only the next few hundred metres.
        int start = _route->station, end = full ? _route->end() : std::min(_route->end(), start + 220);
        CGContextSetLineJoin(ctx, kCGLineJoinRound);
        CGContextSetLineCap(ctx, kCGLineCapRound);
        for (bool edge : {true, false}) {
            CGContextSetStrokeColorWithColor(ctx, (edge ? ink(ocean, .94) : ink(amber)).CGColor);
            CGContextSetLineWidth(ctx, (edge ? 5.f : 2.6f) / zoom);
            CGContextBeginPath(ctx);
            CGContextMoveToPoint(ctx, _route->line[start].x, _route->line[start].y);
            for (int i = start + 3; i < end; i += 3)
                CGContextAddLineToPoint(ctx, _route->line[i].x, _route->line[i].y);
            CGContextAddLineToPoint(ctx, _route->line[end].x, _route->line[end].y);
            CGContextStrokePath(ctx);
        }
    }
    if (_play)
        [self drawTraffic:ctx full:full zoom:zoom x:x z:z];
    // Collect all pips into two paths so that the rounded clip is
    // applied only once per colour, even with all 160 cars in view.
    for (bool edge : {true, false}) {
        CGFloat r = (full ? (edge ? 2.1 : 1.25) : (edge ? 2.9 : 1.9)) / zoom;
        CGContextSetFillColorWithColor(ctx, (edge ? ink(ocean, .85) : ink(aqua)).CGColor);
        CGContextBeginPath(ctx);
        for (const auto &other : _world->traffic) {
            if (other.edge < 0)
                continue;
            if (!full && (std::abs(other.x - x) > 140 || std::abs(other.z - z) > 140))
                continue;
            CGContextAddEllipseInRect(ctx, CGRectMake(other.x - r, other.z - r, 2 * r, 2 * r));
        }
        CGContextFillPath(ctx);
    }
    CGContextRestoreGState(ctx);
    if (full) {
        auto driver = marker(frame, {car.x, car.z, nil});
        auto selected =
            _photos.count ? marker(frame, subject(_photos[_photoIndex])) : NSMakePoint(-100, -100);
        CGFloat s = frame.size.width / 604;
        eachPlace(_play, [&](const Place &p) {
            auto pt = marker(frame, p);
            dot(pt.x, pt.y, 5.5 * s, ink(ocean));
            dot(pt.x, pt.y, 3.5 * s, ink(amber));
            auto label = caption(frame, pt, p.name, driver, s, selected);
            box(label, 5 * s, ink(ocean, .9));
            text(p.name, NSMidX(label), NSMidY(label), 12 * s, ink(snow), .5, NSFontWeightSemibold);
        });
        arrow(ctx, driver.x, driver.y, car.yaw);
        if (_photos.count) {
            dot(selected.x, selected.y, 17 * s, ink(aqua, .29));
            dot(selected.x, selected.y, 9 * s, ink(ocean));
            dot(selected.x, selected.y, 7 * s, ink(aqua));
            dot(selected.x, selected.y, 3 * s, ink(ocean));
        }
    } else {
        arrow(ctx, cx, cy, 0);
        CGFloat nx = cx + radius * std::sin(yaw), ny = cy - radius * std::cos(yaw);
        dot(nx, ny, 10, ink(ocean));
        text(@"N", nx, ny, 10, ink(snow), .5, NSFontWeightBold);
    }
}

// Live cars and buses. The full map shows every bus on the road at this minute.
- (void)drawTraffic:(CGContextRef)ctx full:(BOOL)full zoom:(CGFloat)zoom x:(CGFloat)x z:(CGFloat)z {
    using namespace motorhud;
    const auto &life = _play->life;
    auto pip = [&](CGFloat px, CGFloat pz, CGFloat r, NSColor *colour) {
        r /= zoom;
        CGContextSetFillColorWithColor(ctx, colour.CGColor);
        CGContextFillEllipseInRect(ctx, CGRectMake(px - r, pz - r, 2 * r, 2 * r));
    };
    const unsigned green = 0x46d58a;
    if (full) {
        const auto &transit = life.transit;
        transit.underWay([&](int trip, int elapsed, double) {
            const auto &t = transit.trips[size_t(trip)];
            V at;
            if (t.mode == street::Transit::Bus) {
                if (!transit.locate(trip, float(elapsed), at))
                    return;
            } else {
                street::P d;
                if (!transit.onLine(trip, transit.where(trip, float(elapsed)), at, d))
                    return;
            }
            if (at.x < west + 20 || at.x > west + span - 20 || at.z < north + 20 || at.z > north + span - 20)
                return;
            const std::string &no = transit.numbers[size_t(t.head)];
            bool numbered = t.mode == street::Transit::Bus && no.size() < 4;
            CGFloat s = 1 / zoom, w = numbered ? 21 : 8, h = numbered ? 11 : 8;
            CGContextSaveGState(ctx);
            CGContextTranslateCTM(ctx, at.x, at.z);
            CGContextScaleCTM(ctx, s, s);
            box(NSMakeRect(-w / 2 - 1, -h / 2 - 1, w + 2, h + 2), 4, ink(ocean));
            box(NSMakeRect(-w / 2, -h / 2, w, h), 3, t.mode == street::Transit::Bus ? ink(green) : t.mode == street::Transit::Train ? ink(0xf0884a) : ink(0x6ab7ff));
            if (numbered)
                text([NSString stringWithUTF8String:no.c_str()], 0, 0, 8, ink(ocean), .5, NSFontWeightBold);
            CGContextRestoreGState(ctx);
        });
    } else
        for (auto &a : life.traffic.agents) {
            if (a->own || std::abs(a->body.p.x - x) > 150 || std::abs(a->body.p.z - z) > 150)
                continue;
            bool bus = a->type >= street::BusClass;
            pip(a->body.p.x, a->body.p.z, bus ? 4.2 : 2.9, ink(ocean, .85));
            pip(a->body.p.x, a->body.p.z, bus ? 3.2 : 1.9, bus ? ink(green) : ink(aqua));
        }
    if (_play->mode != street::Play::Driving) { // where the car is parked
        pip(life.car.p.x, life.car.p.z, 5, ink(ocean));
        pip(life.car.p.x, life.car.p.z, 3.6, ink(0xff6b5e));
    }
}

// The display for the live streets: place and time, what the action key does, the bus board.
- (void)drawLive {
    using namespace motorhud;
    using street::Play;
    auto ctx = NSGraphicsContext.currentContext.CGContext;
    const auto &s = *_play;
    CGFloat w = self.bounds.size.width, h = self.bounds.size.height;
    auto white = ink(snow), muted = ink(snow, .74), accent = ink(amber);
    if (_paused) {
        box(NSMakeRect(w / 2 - 94, 25, 188, 36), 18, ink(ocean, .81));
        text(@"Paused     ·     P to resume", w / 2, 43, 13, white, .5);
    }
    auto hint = [&](NSString *key, NSString *what, CGFloat y) {
        auto font = [NSFont monospacedDigitSystemFontOfSize:15 weight:NSFontWeightSemibold];
        CGFloat width = [what sizeWithAttributes:@{NSFontAttributeName : font}].width + 66;
        width = std::min(width, w - 60);
        box(NSMakeRect((w - width) / 2, y - 20, width, 40), 20, ink(ocean, .84), ink(snow, .18));
        box(NSMakeRect((w - width) / 2 + 9, y - 12, 26, 24), 6, ink(amber));
        text(key, (w - width) / 2 + 22, y, 14, ink(ocean), .5, NSFontWeightBold);
        text(what, (w - width) / 2 + 46, y, 15, white, 0, NSFontWeightSemibold);
    };
    auto str = [](const std::string &t) { return [NSString stringWithUTF8String:t.c_str()] ?: @""; };
    if (!_paused) {
        NSString *offer = nil;
        switch (s.offer()) {
        case Play::GetOut:
            offer = s.clock < 25 || std::abs(s.life.car.speed()) < 1 ? @"Get out" : nil;
            break;
        case Play::GetIn:
            offer = @"Get in";
            break;
        case Play::Board: {
            auto *a = s.nearbyBus();
            auto *r = a ? const_cast<street::Transit &>(s.life.transit).runOf(a->id) : nullptr;
            if (r) {
                int head = s.life.transit.trips[size_t(r->trip)].head;
                offer = [NSString stringWithFormat:@"Board the %@ to %@", str(s.life.transit.numbers[size_t(head)]), str(s.life.transit.heads[size_t(head)])];
            }
            break;
        }
        case Play::StepOff:
            offer = @"Step off";
            break;
        default:
            break;
        }
        if (s.inWater() && s.mode == Play::Driving)
            hint(@"~", @"The car is in the river. Putting it back on the road.", h - 58);
        else if (s.overturned() && s.mode == Play::Driving)
            hint(@"R", @"Put the car back on its wheels", h - 58);
        else if (s.closed && std::abs(s.life.car.speed()) < 3)
            hint(@"E", [NSString stringWithFormat:@"No cars in %s. Get out and walk", s.closed], h - 58);
        else if (offer)
            hint(@"E", offer, h - 58);
        else if (s.mode == Play::Flying && s.clock < 40)
            hint(@"T", @"Back to the street     ·     Return   Land here", h - 58);
    }
    if (_minimal)
        return;
    CGContextSaveGState(ctx);
    CGContextSetShadowWithColor(ctx, CGSizeMake(0, 1), 5, ink(0, .9).CGColor);
    // Clock, as it is in Perth.
    static NSDateFormatter *time, *date;
    if (!time) {
        time = [NSDateFormatter new];
        date = [NSDateFormatter new];
        time.timeZone = date.timeZone = [NSTimeZone timeZoneForSecondsFromGMT:8 * 3600];
        time.locale = date.locale = [NSLocale localeWithLocaleIdentifier:@"en_AU"];
        time.dateFormat = @"h:mm a";
        date.dateFormat = @"EEE d MMM";
    }
    NSDate *now = [NSDate dateWithTimeIntervalSince1970:s.life.now];
    bool live = std::abs(now.timeIntervalSinceNow) < 90;
    text([time stringFromDate:now].lowercaseString, w - 32, 40, 22, white, 1, NSFontWeightSemibold);
    text([NSString stringWithFormat:@"%@  ·  %@", [date stringFromDate:now], live ? @"live" : @"N or [ ] change the time"], w - 32, 63, 12, live ? ink(0x7de3a8) : muted, 1);
    CGFloat d = std::clamp(h * .216, 114., 183.);
    [self drawChart:NSMakeRect(32, h - d - 32, d, d) full:NO];
    if (!s.street.empty())
        text(str(s.street), 32, h - d - 50, 15, white, 0, NSFontWeightSemibold);
    if (s.mode == Play::Driving || s.mode == Play::Leaving || s.mode == Play::Entering) {
        const auto &car = s.life.car;
        float speed = car.speed();
        text([NSString stringWithFormat:@"%d", (int)std::round(std::abs(speed) * 3.6)], w - 86, h - 67, 56, white, 1, NSFontWeightMedium, -2);
        text(speed < -.1 ? @"R" : car.gear > 0 ? [NSString stringWithFormat:@"D%d", car.gear] : @"R", w - 71, h - 77, 16, accent, 0, NSFontWeightSemibold);
        text(@"km/h", w - 71, h - 55, 13, white);
        if (s.cruising())
            text(@"Autopilot", w - 32, h - 108, 14, ink(0x7de3a8), 1, NSFontWeightSemibold);
        else if (car.health < .75f)
            text(car.health < .45f ? @"Engine badly damaged" : @"Engine damaged", w - 32, h - 108, 13, accent, 1, NSFontWeightSemibold);
    } else if (s.mode == Play::Flying)
        text([NSString stringWithFormat:@"%.0f m up", s.drone.position.y], w - 32, h - 55, 22, white, 1, NSFontWeightSemibold);
    CGContextRestoreGState(ctx);
    const auto &transit = s.life.transit;
    if (s.mode == Play::Riding) {
        auto *r = const_cast<street::Transit &>(transit).runOf(s.bus);
        if (r) {
            int head = transit.trips[size_t(r->trip)].head, next = transit.nextStop(*r);
            CGFloat x = w - 352;
            box(NSMakeRect(x, 86, 320, 86), 13, ink(ocean, .88), ink(snow, .16));
            text(str(transit.numbers[size_t(head)]), x + 16, 111, 20, ink(0x7de3a8), 0, NSFontWeightBold);
            text(str(transit.heads[size_t(head)]), x + 304, 111, 14, white, 1, NSFontWeightSemibold);
            text(next >= 0 ? [(transit.last(*r) ? @"Last stop   " : @"Next   ") stringByAppendingString:str(transit.stops[size_t(next)].name)] : @"Leaving the map soon", x + 16, 136, 12.5, muted);
            int late = int(std::round(transit.late(*r) / 60));
            text(late > 1 ? [NSString stringWithFormat:@"%d min late", late] : late < -1 ? [NSString stringWithFormat:@"%d min early", -late] : @"On time", x + 16, 156, 12, late > 1 ? accent : ink(0x7de3a8));
        }
    } else if (s.stop >= 0) {
        const auto &o = transit.stops[size_t(s.stop)];
        CGFloat x = w - 352, tall = 58 + 24 * std::max<size_t>(1, s.board_.size());
        box(NSMakeRect(x, 86, 320, tall), 13, ink(ocean, .88), ink(snow, .16));
        text(str(o.name), x + 16, 108, 14, white, 0, NSFontWeightSemibold);
        CGFloat y = 136;
        for (auto &c : s.board_) {
            int minutes = int((c.when - s.life.now) / 60);
            text(str(c.number), x + 16, y, 14, ink(0x7de3a8), 0, NSFontWeightBold);
            NSString *to = str(c.head);
            if (to.length > 27)
                to = [[to substringToIndex:26] stringByAppendingString:@"…"];
            text(to, x + 78, y, 13, white);
            text(minutes < 1 ? @"now" : [NSString stringWithFormat:@"%d min", minutes], x + 304, y, 13, accent, 1);
            y += 24;
        }
        if (s.board_.empty())
            text(@"No more buses in the next hour and a half", x + 16, y, 13, muted);
    }
    if (s.clock - s.modeAt < (s.modeAt ? 9 : 14) && !_paused) {
        NSString *keys = s.tour ? @"Guided flight      WASD  Take over      V  On and off      M  Map      H  Help"
                         : s.mode == Play::Flying ? @"WASD  Fly      Space / X  Up, down      Shift  Faster      M  Map      H  Help"
                         : s.mode == Play::Walking ? @"WASD  Walk      Shift  Run      Mouse  Look      C  Camera      T  Fly      H  Help"
                         : s.mode == Play::Riding ? @"Mouse  Look      E  Step off at a stop      T  Fly      H  Help"
                                                  : @"WASD  Drive      E  Get out      T  Fly      V  Autopilot      M  Map      H  Help";
        box(NSMakeRect(w / 2 - 285, 22, 570, 34), 17, ink(ocean, .76), ink(snow, .16));
        text(keys, w / 2, 39, 13, white, .5, NSFontWeightSemibold);
    }
}

- (void)drawGallery {
    using namespace motorhud;
    Gallery g(self.bounds.size);
    CGFloat s = g.scale, x = NSMinX(g.image), y = NSMinY(g.image), end = NSMaxX(g.image);
    auto white = ink(snow), muted = ink(snow, .76), ice = ink(aqua);
    dot(x + 6 * s, y - 29 * s, 5 * s, ice);
    text(@"Photo guide", x + 22 * s, y - 29 * s, 19 * s, white, 0, NSFontWeightSemibold);
    if (_photos.count) {
        NSString *count =
            [NSString stringWithFormat:@"%02ld  /  %02ld", (long)_photoIndex + 1, (long)_photos.count];
        text(count, NSMinX(g.previous) - 16 * s, NSMidY(g.previous), 13 * s, muted, 1);
        for (auto button : {g.previous, g.next}) {
            box(button, 10 * s, ink(snow, .10), ink(snow, .25));
            text(NSMinX(button) == NSMinX(g.previous) ? @"←" : @"→", NSMidX(button), NSMidY(button), 19 * s,
                 white, .5, NSFontWeightSemibold);
        }
        NSDictionary *photo = _photos[_photoIndex];
        if (!_image) {
            NSString *path =
                [@"references" stringByAppendingPathComponent:[photo[@"file"] lastPathComponent]];
            _image = [[NSImage alloc] initWithContentsOfFile:path];
        }
        // Preserve the photographer's composition, including tall spires.
        box(g.image, 12 * s, ink(0x040c13, .94), ink(snow, .15));
        if (_image && _image.size.width > 0 && _image.size.height > 0) {
            CGFloat k =
                std::min(g.image.size.width / _image.size.width, g.image.size.height / _image.size.height);
            NSRect fitted = NSInsetRect(g.image, (g.image.size.width - k * _image.size.width) / 2,
                                        (g.image.size.height - k * _image.size.height) / 2);
            [NSGraphicsContext saveGraphicsState];
            [[NSBezierPath bezierPathWithRoundedRect:g.image xRadius:12 * s yRadius:12 * s] addClip];
            [_image drawInRect:fitted
                      fromRect:NSZeroRect
                     operation:NSCompositingOperationSourceOver
                      fraction:1
                respectFlipped:YES
                         hints:nil];
            [NSGraphicsContext restoreGraphicsState];
        } else {
            text(@"Photo unavailable", NSMidX(g.image), NSMidY(g.image), 15 * s, muted, .5);
        }
        text(photo[@"name"], x, y + 313 * s, 22 * s, white, 0, NSFontWeightSemibold);
        NSString *by = [NSString stringWithFormat:@"© %@  ↗", photo[@"author"]];
        if ([photo[@"license"] hasPrefix:@"CC0"])
            by = [NSString stringWithFormat:@"%@  ↗", photo[@"author"]];
        text(by, x, NSMidY(g.source), 13 * s, ice);
        text([photo[@"license"] stringByAppendingString:@"  ↗"], end, NSMidY(g.license), 13 * s, ice, 1);
        auto style = [[NSMutableParagraphStyle alloc] init];
        style.lineSpacing = 3 * s;
        auto attrs = @{
            NSFontAttributeName : [NSFont systemFontOfSize:15 * s],
            NSForegroundColorAttributeName : muted,
            NSParagraphStyleAttributeName : style
        };
        [photo[@"notes"] drawInRect:NSMakeRect(x, y + 370 * s, g.image.size.width, 72 * s)
                     withAttributes:attrs];
        text(@"WIKIMEDIA COMMONS", x, y + 453 * s, 10 * s, ink(snow, .62), 0, NSFontWeightSemibold, 1.2 * s);
        auto car = _world->player;
        auto site = subject(photo);
        double metres = std::hypot(site.x - car.x, site.z - car.z);
        NSString *distance = metres >= 1000 ? [NSString stringWithFormat:@"%.1f km away", metres / 1000]
                                            : [NSString stringWithFormat:@"%.0f m away", metres];
        text(distance, end, y + 453 * s, 12 * s, muted, 1);
        box(g.jump, 11 * s, ink(amber));
        text(@"View in 3D and drive nearby", x + 17 * s, NSMidY(g.jump), 16 * s, ink(ocean), 0,
             NSFontWeightSemibold);
        text(@"→", end - 17 * s, NSMidY(g.jump), 20 * s, ink(ocean), 1, NSFontWeightSemibold);
    } else {
        text(@"Photo guide unavailable", NSMidX(g.image), NSMidY(g.image), 16 * s, muted, .5);
    }
    box(g.streetView, 11 * s, ink(snow, .065), ink(snow, .24));
    CGFloat mid = NSMidY(g.streetView);
    box(NSMakeRect(x + 16 * s, mid - 14 * s, 30 * s, 28 * s), 6 * s, ink(snow, .08), ink(snow, .45));
    text(@"G", x + 31 * s, mid, 14 * s, white, .5, NSFontWeightSemibold);
    text(@"Street View from 3D camera", x + 60 * s, mid - 10 * s, 15 * s, white, 0, NSFontWeightSemibold);
    text(@"Opens Google Maps in your browser", x + 60 * s, mid + 11 * s, 13 * s, muted);
    text(@"↗", end - 17 * s, mid, 19 * s, white, 1);
}

// Back the transparent overlay with a bitmap. This avoids replaying
// clipped, rotated map paths into the window's Retina display list.
// The offscreen movie exporter calls drawRect: on its own bitmap instead.
- (BOOL)wantsUpdateLayer {
    return YES;
}
- (void)updateLayer {
    NSSize size = self.bounds.size;
    if (size.width < 1 || size.height < 1)
        return;
    CGFloat scale = std::min(2., self.window.backingScaleFactor);
    scale = std::max(scale, 1.);
    size_t w = std::ceil(size.width * scale), h = std::ceil(size.height * scale);
    auto space = CGColorSpaceCreateWithName(kCGColorSpaceSRGB);
    auto ctx = CGBitmapContextCreate(nullptr, w, h, 8, w * 4, space,
                                     uint32_t(kCGBitmapByteOrder32Little) |
                                         uint32_t(kCGImageAlphaPremultipliedFirst));
    CGColorSpaceRelease(space);
    if (!ctx)
        return;
    CGContextTranslateCTM(ctx, 0, h);
    CGContextScaleCTM(ctx, scale, -scale);
    [NSGraphicsContext saveGraphicsState];
    NSGraphicsContext.currentContext = [NSGraphicsContext graphicsContextWithCGContext:ctx flipped:YES];
    [self drawRect:self.bounds];
    [NSGraphicsContext restoreGraphicsState];
    auto image = CGBitmapContextCreateImage(ctx);
    CGContextRelease(ctx);
    self.layer.contentsScale = scale;
    self.layer.contents = (__bridge id)image;
    CGImageRelease(image);
}
- (void)drawHelp:(CGFloat)x y:(CGFloat)y {
    using namespace motorhud;
    y -= 34;
    box(NSMakeRect(x, y, 488, 452), 18, ink(ocean, .95), ink(snow, .2));
    text(@"Perth, live", x + 26, y + 37, 23, ink(snow), 0, NSFontWeightSemibold);
    text(@"H   CLOSE", x + 461, y + 38, 11, ink(snow, .74), 1, NSFontWeightSemibold, 1);
    NSArray *left = @[
        @"In the car", @"WASD or arrows|Drive", @"Space|Handbrake", @"E|Get out", @"C|Camera", @"V|Autopilot", @"R|Back on the road", @"",
        @"On foot", @"WASD|Walk", @"Shift|Run", @"Space|Jump", @"Mouse|Look", @"E|Get in, board a bus"
    ];
    NSArray *right = @[
        @"In the air", @"T|Take off, come back", @"WASD|Fly", @"Space and X|Up and down", @"Shift|Faster", @"Return|Land here", @"", @"",
        @"Everywhere", @"M|Map, photos, buses", @"N|Now, noon, dusk, night", @"[ and ]|15 minutes back, on", @"P  ·  Q  ·  F|Pause, detail, full screen", @"Tab  ·  G|Hide display, Street View"
    ];
    int column = 0;
    for (NSArray *list in @[ left, right ]) {
        CGFloat tx = x + 26 + 228 * column++, ty = y + 78;
        for (NSString *line in list) {
            NSArray *part = [line componentsSeparatedByString:@"|"];
            if (part.count == 1)
                text(line, tx, ty, 12, ink(aqua), 0, NSFontWeightBold, .6);
            else {
                text(part[0], tx, ty, 12, ink(amber), 0, NSFontWeightSemibold);
                text(part[1], tx + 208, ty, 12, ink(snow), 1);
            }
            ty += 23;
        }
    }
    text([NSString stringWithFormat:@"%@    ·    %.0f fps    ·    Bus times from Transperth, free at www.transperth.wa.gov.au", _quality ? @"1080p" : @"720p", _fps], x + 244, y + 428, 11, ink(snow, .7), .5);
}
- (void)drawRect:(NSRect)dirty {
    using namespace motorhud;
    auto ctx = NSGraphicsContext.currentContext.CGContext;
    CGContextClearRect(ctx, dirty);
    if (!_world)
        return;
    auto size = self.bounds.size;
    CGFloat w = size.width, h = size.height;
    auto white = ink(snow), muted = ink(snow, .74), accent = ink(amber);
    if (_mapOpen) {
        auto frame = cityRect(size);
        CGFloat s = frame.size.width / 604;
        box(self.bounds, 0, ink(ocean, .92));
        [self drawChart:frame full:YES];
        text(@"Perth", NSMinX(frame), NSMinY(frame) - 29 * s, 25 * s, white, 0, NSFontWeightSemibold);
        text(@"↑  NORTH     /     M   CLOSE", NSMaxX(frame), NSMinY(frame) - 28 * s, 11 * s, muted, 1,
             NSFontWeightSemibold, s);
        BOOL miss = _missUntil > NSDate.timeIntervalSinceReferenceDate;
        text(miss ? @"Choose a point closer to a road" : @"Click a street or landmark to drive there",
             NSMidX(frame), NSMaxY(frame) + 22 * s, 14 * s, miss ? accent : white, .5);
        text(_play ? @"© OpenStreetMap contributors, ODbL 1.0  ·  Bus times: Transperth, free of charge at www.transperth.wa.gov.au"
                   : @"© OpenStreetMap contributors  ·  ODbL 1.0", NSMidX(frame), NSMaxY(frame) + 42 * s, 10 * s,
             muted, .5);
        [self drawGallery];
        return;
    }
    if (_help) {
        CGFloat x = w / 2 - 244, y = h / 2 - 192;
        box(NSMakeRect(x, y, 488, 384), 18, ink(ocean, .94), ink(snow, .2));
        text(@"Driving controls", x + 26, y + 37, 23, white, 0, NSFontWeightSemibold);
        text(@"H   CLOSE", x + 461, y + 38, 11, muted, 1, NSFontWeightSemibold, 1);
        if (_play)
            return [self drawHelp:x y:y];
        NSArray *keys = @[
            @"WASD  /  ↑↓←→", @"Space", @"C", @"Hold + drag", @"M", @"G", @"R", @"V", @"B", @"P", @"N", @"Q",
            @"Tab", @"F", @"H", @"Esc"
        ];
        NSArray *labels = @[
            @"Drive", @"Brake", @"Camera", @"Look around", @"Map and photos", @"Street View ↗", @"Reset",
            @"Foreshore cruise", @"Barrack Square", @"Pause", @"Time of day", @"Detail", @"Hide HUD",
            @"Full screen", @"Help", @"Back or exit"
        ];
        for (int i = 0; i < int(keys.count); ++i) {
            CGFloat tx = x + 26 + 230 * (i / 8), ty = y + 83 + 32 * (i % 8);
            text(keys[i], tx, ty, 13, accent, 0, NSFontWeightSemibold);
            text(labels[i], tx + 204, ty, 14, white, 1);
        }
        NSString *status = [NSString
            stringWithFormat:@"%@    ·    %@    ·    %@    ·    %.0f fps", _cockpit ? @"Cockpit" : @"Chase",
                             _night > .5 ? @"Night" : @"Dusk", _quality ? @"1080p" : @"720p", _fps];
        text(status, x + 244, y + 353, 13, muted, .5);
        return;
    }
    if (_paused) {
        CGFloat width = _routeFinished ? 365 : 188;
        box(NSMakeRect((w - width) / 2, 25, width, 36), 18, ink(ocean, .81));
        text(_routeFinished ? @"Map boundary     ·     V to replay     ·     M to relocate"
                            : @"Paused     ·     P to resume",
             w / 2, 43, 13, white, .5);
    }
    if (_play && !(_landmark && !_paused))
        return [self drawLive];
    if (_landmark && !_paused) {
        if (!_minimal) {
            box(NSMakeRect(30, h - 105, 375, 75), 13, ink(ocean, .9), ink(snow, .17));
            text(_landmark, 49, h - 79, 18, white, 0, NSFontWeightSemibold);
            text(@"W   Start driving nearby       M   Photo guide", 49, h - 53, 14, accent);
        }
        return;
    }
    if (_minimal)
        return;

    CGFloat d = std::clamp(h * .216, 114., 183.);
    [self drawChart:NSMakeRect(32, h - d - 32, d, d) full:NO];
    CGContextSaveGState(ctx);
    CGContextSetShadowWithColor(ctx, CGSizeMake(0, 1), 5, ink(0, .96).CGColor);
    float speed = _world->player.speed;
    text([NSString stringWithFormat:@"%d", (int)std::round(std::abs(speed) * 3.6)], w - 86, h - 67, 56, white,
         1, NSFontWeightMedium, -2);
    text(speed < -.1 ? @"R" : @"D", w - 71, h - 77, 18, accent, 0, NSFontWeightSemibold);
    text(@"km/h", w - 71, h - 55, 13, white);
    if (_route && !_paused) {
        auto &stage = _route->section(_route->station);
        NSString *name = [NSString stringWithUTF8String:stage.street];
        int left = _route->end() - _route->station;
        NSString *distance = left >= 1000 ? [NSString stringWithFormat:@"%.1f km", left * .001]
                                          : [NSString stringWithFormat:@"%d m", left];
        box(NSMakeRect(32, h - d - 79, 226, 35), 11, ink(ocean, .86), ink(snow, .16));
        text(name, 45, h - d - 62, 14, white, 0, NSFontWeightSemibold);
        text(distance, 244, h - d - 62, 13, accent, 1, NSFontWeightMedium);
    }
    if (std::abs(_world->player.travel) < 1 && std::abs(speed) < .1f) {
        box(NSMakeRect(w / 2 - 232, 22, 464, 34), 17, ink(ocean, .76), ink(snow, .16));
        text(@"WASD   Drive      V   Cruise      C   Camera      M   Map      H   Help", w / 2, 39, 13, white,
             .5, NSFontWeightSemibold);
    }
    CGContextRestoreGState(ctx);
}
@end
