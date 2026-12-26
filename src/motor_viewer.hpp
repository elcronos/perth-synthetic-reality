#pragma once
#include "motor_hud.hpp"
#include "motor_sound.hpp"
#include "motor_ride.hpp"
#include "street_sound.hpp"

// Google Maps URLs select the closest available panorama on the user's
// device. Send the active camera pose only on explicit request. A landmark
// view can be several streets away from the car's nearest usable lane.
static NSURL *panoramaURL(Camera view) {
    double latitude = -31.96 - view.position.z / 110890., longitude = 115.855 + view.position.x / 94500.;
    double heading = fmod(fmod(view.yaw, 360.) + 360., 360.);
    return [NSURL
        URLWithString:[NSString stringWithFormat:@"https://www.google.com/maps/"
                                                 @"@?api=1&map_action=pano&viewpoint=%.7f%%2C%.7f&heading=%."
                                                 @"2f&pitch=%.2f&fov=%.2f",
                                                 latitude, longitude, heading, clamp(view.pitch, -90.f, 90.f),
                                                 clamp(view.fov, 10.f, 100.f)]];
}
@implementation MotorHUD (StreetView)
- (void)openStreetView {
    self.paused = YES;
    [[NSWorkspace sharedWorkspace] openURL:panoramaURL(self.comparisonView)];
}
@end

namespace motor {
static float riversideSteering(const Car &p, float t) {
    float lane = 1.75f - 3.5f * smooth((t - 2.f) / 1.9f);
    float desired =
        drive::heading(p.x - 6) * rad + clamp(.135f * (drive::lateral(p.x, p.z) - lane), -.30f, .30f);
    return clamp(3.f * remainderf(desired - p.yaw, 2 * M_PI), -1.f, 1.f);
}

struct Ride {
    Foreshore route;
    bool cruising = false;
    void cancelCruise() {
        cruising = false;
        hud.route = nullptr;
        hud.routeFinished = NO;
    }
    double cruiseTime = 0;
    double date = 0; // Unix time on the street clock. Zero keeps the filmed golden hour.
    float gas = 0;
    World world;
    MotorHUD *hud;
    CabinPose cabin;
    float clock = 0, yaw = 0, look = 0, tilt = 0, braking = 0, targetNight = 0;
    Camera vista{};
    std::unique_ptr<street::Play> play; // the live streets; empty for the filmed drives and their tests
    double shift = 0;                   // seconds between the street clock and the real one
    bool photo = false, returnToCabin = false, mapClick = false;
    bool running = true, fullscreen = false;

    Ride() {
        world.load();
        hud = [[MotorHUD alloc] initWithFrame:NSMakeRect(0, 0, 1280, 720)];
        hud.world = &world;
        hud.cockpit = YES;
        hud.quality = YES;
        align();
    }
    void leavePhoto() {
        if (!photo)
            return;
        hud.landmark = nil;
        hud.cockpit = returnToCabin;
        photo = false;
        tilt = look = 0;
    }
    void align() {
        leavePhoto();
        yaw = world.player.yaw;
        cabin.update(world, 0, false);
        look = tilt = 0;
    }
    bool stopped() const { return hud.paused || hud.mapOpen || hud.help; }
    // Preserve the fixed-duration film shot independently of live cruise.
    void startFilmShot() {
        cancelCruise();
        world.startRiverside();
        align();
        cruising = true;
        cruiseTime = 0;
        hud.cockpit = YES;
        hud.paused = hud.mapOpen = hud.help = NO;
    }
    // Live streets ----------------------------------------------------------------------------------
    double streetTime() const { return NSDate.date.timeIntervalSince1970 + shift; }
    void openStreets(Engine &engine, bool aerial) {
        play = std::make_unique<street::Play>(*engine.streets);
        engine.life = &play->life;
        engine.effects = &play->effects;
        int seed = 0;
        for (auto *list : {&world.parked, &world.kerbside})
            for (auto &c : *list)
                play->life.addParked(street::P{c.x, c.z}, c.yaw, seed++);
        world.traffic.clear();
        hud.play = play.get();
        hud.land = [this](float x, float z, float facing) { return land(x, z, facing); };
        play->life.setClock(streetTime());
        settle();
        if (aerial) {
            play->takeOff();
            play->drone = pathAt(play->tourAt = 14);
            play->yaw = play->drone.yaw;
            play->pitch = play->drone.pitch;
            play->tour = true;
        }
    }
    // Start from the place the older world has chosen for the car.
    void settle() {
        world.traffic.clear();
        auto &p = world.player;
        play->begin(V{p.x, world.carHeight(p, p.x, p.z), p.z}, p.yaw);
        mirror();
    }
    // Or from the free lane nearest to a point. False when no street is near.
    bool land(float x, float z, float facing) {
        V at;
        float way;
        if (!play->life.spot(street::P{x, z}, facing, at, way))
            return false;
        play->begin(at, way);
        mirror();
        return true;
    }
    // The map, gauges and sound read the older world's car.
    void mirror() {
        auto &p = world.player;
        const auto &car = play->life.car;
        V at = play->mode == street::Play::Driving ? car.origin() : play->mode == street::Play::Flying ? play->drone.position : play->me.p;
        float turn = play->mode == street::Play::Driving ? car.q.yaw() : play->yaw * rad;
        p.x = at.x;
        p.z = at.z;
        p.yaw = turn;
        p.speed = play->mode == street::Play::Driving ? car.speed() : 0;
        p.wheel = car.wheelAngle;
        p.steer = car.steer;
        p.rpm = car.rpm;
        p.travel = car.travelled;
        p.lateral = simd_dot(car.v, car.q.turn(V{1, 0, 0}));
        hud.cockpit = play->cockpit;
    }
    void liveKey(SDL_Keycode key) {
        auto &s = *play;
        switch (key) {
        case SDLK_e:
            leavePhoto();
            s.act();
            break;
        case SDLK_c:
            if (photo)
                leavePhoto();
            else if (s.mode == street::Play::Driving)
                s.cockpit = !s.cockpit;
            else if (s.mode == street::Play::Walking)
                s.eyes = !s.eyes;
            s.look = s.tilt = 0;
            break;
        case SDLK_t:
        case SDLK_RETURN:
            leavePhoto();
            if (!s.aerial())
                s.takeOff();
            else if (key == SDLK_t)
                s.comeDown();
            else { // set the car down on the street below the camera
                float a = s.drone.yaw * rad;
                land(s.drone.position.x + 40 * sin(a), s.drone.position.z - 40 * cos(a), a);
            }
            break;
        case SDLK_r:
            leavePhoto();
            if (s.mode == street::Play::Driving)
                s.recover();
            break;
        case SDLK_v:
            s.cruise();
            break;
        case SDLK_n: // now, then the next midday, golden hour and night
            hour = (hour + 1) % 4;
            setHour(hour == 0 ? -1 : hour == 1 ? 12.2f : hour == 2 ? 18.85f : 21.f);
            break;
        case SDLK_LEFTBRACKET:
            shift -= 900;
            break;
        case SDLK_RIGHTBRACKET:
            shift += 900;
            break;
        case SDLK_b:
            world.approachJetty();
            settle();
            break;
        }
    }
    int hour = 0;
    void setHour(float want) {
        double now = NSDate.date.timeIntervalSince1970;
        if (want < 0)
            shift = 0;
        else {
            double local = fmod(now + 8 * 3600, 86400);
            shift = want * 3600 - local;
            if (shift < -43200)
                shift += 86400;
        }
        play->restock(now + shift);
    }
    street::Play::Input controls;
    void liveTick(float dt) {
        auto &s = *play;
        if (photo && (controls.pedal != 0 || controls.steer != 0 || controls.ahead != 0 || controls.across != 0))
            leavePhoto();
        double t = streetTime();
        if (fabs(t - s.life.now) > 120)
            s.restock(t);
        else
            s.life.setClock(t);
        s.tick(dt, controls);
        gas = controls.pedal;
        clock += dt;
        braking = s.life.braking;
        hud.night = s.life.night;
        mirror();
    }
    // Free look with the pointer hidden, on foot and in the air.
    bool pointing() const {
        return play && !stopped() && !photo && (play->mode == street::Play::Walking || play->mode == street::Play::Flying || play->mode == street::Play::Riding);
    }
    void input(SDL_Event e) {
        if (e.type == SDL_QUIT)
            running = false;
        if (play && e.type == SDL_KEYDOWN && !e.key.repeat && !(e.key.keysym.mod & (KMOD_GUI | KMOD_CTRL | KMOD_ALT))) {
            switch (e.key.keysym.sym) {
            case SDLK_e: case SDLK_c: case SDLK_t: case SDLK_RETURN: case SDLK_r: case SDLK_v: case SDLK_n: case SDLK_b:
            case SDLK_LEFTBRACKET: case SDLK_RIGHTBRACKET:
                hud.paused = hud.mapOpen = hud.help = NO;
                liveKey(e.key.keysym.sym);
                return;
            }
        }
        if (play && pointing() && e.type == SDL_MOUSEMOTION) {
            if (play->mode == street::Play::Riding) {
                play->look = clamp(play->look + e.motion.xrel * .13f, -150.f, 150.f);
                play->tilt = clamp(play->tilt - e.motion.yrel * .12f, -40.f, 45.f);
            } else {
                play->yaw += e.motion.xrel * .13f;
                play->pitch = clamp(play->pitch - e.motion.yrel * .12f, -86.f, 80.f);
            }
            return;
        }
        if (play && e.type == SDL_MOUSEWHEEL && play->aerial())
            play->drone.fov = clamp(play->drone.fov - 2.f * e.wheel.y, 22.f, 95.f);
        if (e.type == SDL_WINDOWEVENT && e.window.event == SDL_WINDOWEVENT_FOCUS_LOST)
            hud.paused = YES;
        if (e.type == SDL_KEYDOWN && !e.key.repeat) {
            switch (e.key.keysym.sym) {
            case SDLK_ESCAPE:
                if (hud.mapOpen || hud.help)
                    hud.mapOpen = hud.help = NO;
                else
                    running = false;
                break;
            case SDLK_g:
                if (e.key.keysym.mod & (KMOD_GUI | KMOD_CTRL | KMOD_ALT))
                    break;
                hud.comparisonView = camera();
                [hud openStreetView];
                break;
            case SDLK_c:
                if (photo) {
                    leavePhoto();
                    break;
                }
                hud.cockpit = !hud.cockpit;
                align();
                break;
            case SDLK_m:
                hud.mapOpen = !hud.mapOpen;
                hud.help = NO;
                break;
            case SDLK_h:
                hud.help = !hud.help;
                hud.mapOpen = NO;
                break;
            case SDLK_TAB:
                hud.minimal = !hud.minimal;
                break;
            case SDLK_q:
                hud.quality = !hud.quality;
                break;
            case SDLK_n:
                targetNight = 1 - targetNight;
                break;
            case SDLK_b:
                cancelCruise();
                world.approachJetty();
                align();
                hud.paused = hud.mapOpen = hud.help = NO;
                break;
            case SDLK_v:
                route.start(world);
                hud.route = &route;
                hud.routeFinished = NO;
                align();
                cruising = true;
                cruiseTime = 0;
                hud.cockpit = YES;
                hud.paused = hud.mapOpen = hud.help = NO;
                break;
            case SDLK_r:
                cancelCruise();
                world.reset();
                align();
                hud.paused = hud.mapOpen = hud.help = NO;
                break;
            case SDLK_p:
                hud.paused = !hud.paused;
                break;
            case SDLK_f:
                fullscreen = !fullscreen;
                break;
            }
        }
        if (e.type == SDL_MOUSEBUTTONDOWN && e.button.button == SDL_BUTTON_LEFT && hud.mapOpen) {
            mapClick = true;
            hud.comparisonView = camera();
            if ([hud teleportAtX:e.button.x y:e.button.y]) {
                cancelCruise();
                NSString *landmark = hud.landmark;
                align();
                if (hud.visitedSite) {
                    hud.landmark = landmark;
                    photo = true;
                    returnToCabin = hud.cockpit;
                    hud.cockpit = NO;
                    vista = hud.viewpoint;
                }
                hud.mapOpen = NO;
                hud.paused = NO;
            }
        }
        if (e.type == SDL_MOUSEMOTION && (e.motion.state & SDL_BUTTON_LMASK) && !hud.mapOpen && !hud.help &&
            !mapClick) {
            look =
                clamp(look + e.motion.xrel * .23f, hud.cockpit ? -103.f : -180.f, hud.cockpit ? 103.f : 180.f);
            tilt = clamp(tilt - e.motion.yrel * .16f, hud.cockpit ? -30.f : -14.f, hud.cockpit ? 55.f : 22.f);
            if (play) {
                play->look = look;
                play->tilt = tilt;
            }
        }
        if (e.type == SDL_MOUSEBUTTONUP && e.button.button == SDL_BUTTON_LEFT) {
            if (!mapClick) {
                leavePhoto();
                look = tilt = 0;
                if (play && play->mode == street::Play::Driving)
                    play->look = play->tilt = 0;
            }
            mapClick = false;
        }
    }
    void tick(float dt, float throttle, float steer, bool handbrake) {
        if (stopped())
            return;
        if (play)
            return liveTick(dt);
        auto &p = world.player;
        if (throttle != 0 || steer != 0 || handbrake) {
            cancelCruise();
            leavePhoto();
        }
        if (cruising && hud.route) {
            if (!route.advance(world, dt)) {
                cancelCruise();
                gas = 0;
                hud.routeFinished = YES;
                hud.paused = YES;
                return;
            }
            throttle = route.pedal;
            cruiseTime += dt;
        } else if (cruising) {
            // Pause on the next tick so the final shutter sample and audio
            // block of the offline shot remain free of pause UI and silence.
            if (cruiseTime >= 40. - 1e-5) {
                cancelCruise();
                hud.paused = YES;
                return;
            }
            dt = std::min(dt, float(40. - cruiseTime));
            constexpr float speed = 12.5f;
            throttle = clamp((speed - p.speed) * .45f + .00033f * speed * speed, 0.f, 1.f);
            steer = riversideSteering(p, float(cruiseTime) * .58f);
            cruiseTime += dt;
        }
        gas = throttle;
        clock += dt;
        braking = handbrake || throttle * p.speed < -.1f || (cruising && p.speed < .5f && throttle <= 0);
        if (!hud.route)
            world.step(dt, throttle, steer, handbrake);
        yaw += remainderf(p.yaw - yaw, 2.f * M_PI) * (1 - expf(-dt * 9.f));
        cabin.update(world, dt, braking);
        hud.night += clamp(targetNight - hud.night, -dt * .65f, dt * .65f);
    }
    Camera camera() const {
        auto &p = world.player;
        float velocity = min(1.f, fabs(p.speed) / 12.f);
        V origin{p.x, world.carHeight(p, p.x, p.z), p.z};
        float heading = p.yaw / rad;
        if (photo) {
            Camera site = vista;
            site.yaw += look;
            site.pitch += tilt;
            return site;
        }
        if (play)
            return play->camera();
        if (hud.cockpit) {
            origin.y = cabin.height;
            Camera car{origin, heading, cabin.pitch / rad, 0, 87};
            car.position += car.right() * .308f + car.up() * 1.27f - car.forward() * .18f;
            car.yaw += look;
            // Pitch about the vehicle's transverse axis before looking
            // sideways. At 90 degrees a hill is visible as roll, not nod.
            car.pitch = tilt + 1.2f - cabin.dive + cabin.pitch / rad * cosf(look * rad);
            car.roll = -cabin.pitch / rad * sinf(look * rad);
            car.roll -= p.steer * velocity * .37f;
            return car;
        }
        Camera chase{origin, yaw / rad + look, 0, 0, 69.f + velocity * 5};
        V dir = chase.forward();
        float back = 2.7f;
        while (back < 7.8f) {
            V probe = origin - dir * (back + .55f);
            if (world.blocked(probe.x, probe.z))
                break;
            back += .25f;
        }
        float bump = velocity * (.006f * sin(6.1f * clock) + .002f * sin(17.f * clock));
        chase.position = origin - dir * back + V{0, 2.92f + bump, 0};
        chase.position.y =
            max(chase.position.y, world.carHeight(p, chase.position.x, chase.position.z) + 1.55f);
        chase.pitch = tilt + atan2f(origin.y + 1.34f - chase.position.y, back + 2.f) / rad;
        return chase;
    }
    void draw(Engine &engine, Cmd cmd, Tex target, int samples = 1) {
        engine.fast = !hud.quality;
        if (play) {
            Engine::LiveView view{camera()};
            engine.shadowReach = clamp(420 + (view.camera.position.y - 60) * 4.5f, 420.f, 1500.f);
            engine.setClock(play->life.now);
            auto &s = *play;
            view.cockpit = s.seated() && !photo;
            if (view.cockpit) {
                const auto &car = s.life.car;
                view.focus = car.origin();
                view.yaw = car.q.yaw();
                view.pitch = car.q.pitch();
                view.roll = car.q.roll();
            } else {
                view.focus = photo || s.aerial() ? view.camera.position : s.mode == street::Play::Driving ? s.life.car.origin() : s.me.p;
                view.yaw = view.camera.yaw * rad;
                view.nearest = photo || s.aerial() ? .5f : s.mode == street::Play::Driving ? 1.f : .08f;
                if (s.aerial() && !photo && view.focus.y > 60) {
                    // Centre the shadows on the ground in the middle of the view.
                    V f = view.camera.forward();
                    float away = min(engine.shadowReach * .75f, view.focus.y / max(.12f, -f.y));
                    view.focus += f * away;
                    view.focus.y = max(view.focus.y, 2.f);
                }
            }
            engine.liveFrame(cmd, view, clock, engine.globals.beam.w, samples);
            engine.develop(cmd, target);
            return;
        }
        float dark = hud.night;
        if (date > 0) {
            engine.setClock(date);
            dark = engine.globals.beam.w;
        } else {
            engine.skyTime = 0;
            engine.globals.live = {};
            engine.setSun(hud.night);
        }
        engine.driveFrame(cmd, camera(), clock, dark, braking, cabin.pitch, cabin.height, hud.cockpit, samples);
        engine.develop(cmd, target);
    }
    // Offscreen captures composite the very same AppKit instruments used in
    // the window. This keeps map and keyboard regression tests reproducible.
    void capture(Engine &engine, const string &file, int samples = 4) {
        Cmd cmd = [engine.queue commandBuffer];
        draw(engine, cmd, engine.out, samples);
        saveFrame(engine, cmd, file);
    }
    void saveFrame(Engine &engine, Cmd cmd, const string &file, bool drawHUD = true) {
        [cmd commit];
        [cmd waitUntilCompleted];
        check(cmd.error);
        int w = engine.width, h = engine.height;
        vector<unsigned char> pixels(w * h * 4);
        [engine.out getBytes:pixels.data()
                 bytesPerRow:w * 4
                  fromRegion:MTLRegionMake2D(0, 0, w, h)
                 mipmapLevel:0];
        if (!drawHUD)
            return saveJpeg(file, w, h, std::move(pixels));
        vector<unsigned char> overlay(w * h * 4);
        auto space = CGColorSpaceCreateWithName(kCGColorSpaceSRGB);
        auto ctx = CGBitmapContextCreate(overlay.data(), w, h, 8, w * 4, space,
                                         uint32_t(kCGBitmapByteOrder32Little) |
                                             uint32_t(kCGImageAlphaPremultipliedFirst));
        CGColorSpaceRelease(space);
        CGContextTranslateCTM(ctx, 0, h);
        CGContextScaleCTM(ctx, w / 1280., -h / 720.);
        [NSGraphicsContext saveGraphicsState];
        NSGraphicsContext.currentContext = [NSGraphicsContext graphicsContextWithCGContext:ctx flipped:YES];
        [hud drawRect:hud.bounds];
        [NSGraphicsContext restoreGraphicsState];
        CGContextRelease(ctx);
        for (size_t i = 0; i < pixels.size(); i += 4)
            if (overlay[i + 3])
                for (int k = 0; k < 3; k++)
                    pixels[i + k] = min(255, overlay[i + k] + pixels[i + k] * (255 - overlay[i + 3]) / 255);
        saveJpeg(file, w, h, std::move(pixels));
    }
    void tap(NSRect area) {
        SDL_Event click{};
        click.type = SDL_MOUSEBUTTONDOWN;
        click.button.button = SDL_BUTTON_LEFT;
        click.button.x = lround(NSMidX(area));
        click.button.y = lround(NSMidY(area));
        input(click);
        click.type = SDL_MOUSEBUTTONUP;
        input(click);
    }
    void key(SDL_Keycode key) {
        SDL_Event e{};
        e.type = SDL_KEYDOWN;
        e.key.keysym.sym = key;
        input(e);
    }
};
#include "motor_movie.hpp"

// One continuous Riverside shot or four city shots, all at the same eye height.
static void cinemaFrame(Ride &ride, Engine &engine, int frame, int fps, const string &file, bool preview,
                        float &throttle, bool riverside) {
    const int shot = riverside ? 0 : frame / (10 * fps);
    float t = (frame % (10 * fps)) / float(fps);
    constexpr float speeds[] = {14.f, 12.f, 13.f, 9.6f};
    constexpr Car starts[] = {{}, {806, -110, -69 * rad}, {344, -1250, -62 * rad}, {246, -861, 21 * rad}};
    auto &p = ride.world.player;
    float speed = speeds[shot];
    if (shot && frame % (10 * fps) == 0) {
        auto start = starts[shot];
        if (!ride.world.teleport(start.x, start.z, start.yaw))
            fail("Cinematic approach is blocked");
        ride.align();
        p.speed = speed;
    }
    if (shot == 1)
        ride.look = -6.f * sinf(t * .43f);
    if (shot == 2)
        ride.look = 4.f * sinf(t * .53f);
    if (shot == 3) {
        ride.look = 28.f * smooth((t - 5.f) / 5.f);
        ride.tilt = 8.f * smooth((t - 5.f) / 5.f);
    }
    float steer = shot ? 0 : riversideSteering(p, t);
    throttle = clamp((speed - p.speed) * .45f + .00033f * speed * speed, 0.f, 1.f);
    if (riverside) {
        float seconds = frame / float(fps);
        auto glance = [&](float at, float span) { return smooth(1.f - fabsf(seconds - at) / span); };
        // Follow the crossover on the left as the driver passes it, then
        // settle back on the road as it appears in the rear-view mirror.
        float passing = glance(15.5f, 5.5f);
        ride.look = -6.f * glance(6, 5) - 16.f * passing - 5.f * glance(27, 5) + 4.f * glance(37, 6);
        ride.tilt = -1.8f * glance(5.5f, 4.5f) - 1.4f * passing + 1.7f * glance(37, 6);
        throttle = steer = 0;
    }
    // Four poses through a 180-degree shutter. Sum in linear HDR before
    // bloom, tone mapping and the final JPEG. Never blend across a cut.
    Cmd cmd = preview ? nil : [engine.queue commandBuffer];
    if (!preview) {
        engine.fast = false;
        engine.setSun(ride.hud.night);
    }
    for (int phase = 0; phase < 4; phase++) {
        ride.tick((phase ? 1.f : 5.f) / (8 * fps), throttle, steer, false);
        if (!preview)
            engine.driveFrame(cmd, ride.camera(), ride.clock, ride.hud.night, ride.braking, ride.cabin.pitch, ride.cabin.height, true,
                              4, phase);
    }
    throttle = ride.gas;
    if (!preview) {
        engine.develop(cmd, engine.out);
        ride.saveFrame(engine, cmd, file, false);
    } else if (frame % fps == 0)
        ride.capture(engine, file, 1);
}
static void demo(Ride &ride, Engine &engine, const string &mode) {
    constexpr int fps = 24, samples = 48000 / fps;
    bool riverside = mode == "riverside" || mode == "riverside4k" || mode == "survey";
    bool cinema = riverside || mode == "cinema" || mode == "scout";
    bool preview = mode == "story" || mode == "scout" || mode == "survey";
    if (riverside)
        ride.startFilmShot();
    const string root = "build/motor/" + mode;
    const string folder = root + "/";
    fs::create_directories(folder);
    Sound sound;
    ofstream audio;
    if (!preview)
        audio.open(root + ".f32", ios::binary);
    vector<float> block(2 * samples);
    ride.key(SDLK_TAB); // Start with an uninterrupted view through the windscreen.
    motorhud::Gallery gallery(ride.hud.bounds.size);
    for (int frame = 0; frame < 40 * fps; ++frame)
        @autoreleasepool {
            float t = frame / float(fps);
            ostringstream name;
            name << folder << setw(4) << setfill('0') << (preview ? frame / fps : frame) << ".jpg";
            auto &p = ride.world.player;
            float throttle = 0;
            if (cinema)
                cinemaFrame(ride, engine, frame, fps, name.str(), preview, throttle, riverside);
            else {
                if (frame == 7 * fps) {
                    ride.key(SDLK_TAB);
                    ride.key(SDLK_c);
                }
                if (frame == 14 * fps || frame == 18 * fps || frame == 30 * fps)
                    ride.key(SDLK_m);
                if (frame == 18 * fps)
                    ride.tap(gallery.next);
                if (frame == 30 * fps) {
                    for (int i = 0; i < ride.hud.photoCount && ride.hud.photoIndex != 10; ++i)
                        ride.tap(gallery.previous);
                }
                if (frame == 16 * fps || frame == 20 * fps || frame == 32 * fps) {
                    ride.tap(gallery.jump);
                    if (ride.hud.mapOpen || !ride.photo || !ride.hud.landmark.length)
                        fail("Demo photo jump failed");
                }
                if (frame == 16 * fps || frame == 20 * fps || frame == 25 * fps || frame == 28 * fps)
                    ride.key(SDLK_n);
                if (ride.photo && !ride.hud.mapOpen) {
                    float time = t - (t < 19 ? 16 : t < 30 ? 20 : 32);
                    ride.look = (t < 19 ? 1 : -1) * 4.f * (smooth(time / 2.f) - .5f);
                }
                if (frame == 22 * fps || frame == 34 * fps) {
                    ride.leavePhoto();
                    ride.key(SDLK_c);
                    if (frame == 34 * fps)
                        ride.key(SDLK_TAB);
                }
                if (frame == 27 * fps)
                    ride.key(SDLK_c);
                float steer = 0;
                if (t < 14) {
                    steer = riversideSteering(p, t);
                    if (t >= 7)
                        ride.look = 135.f * smooth((t - 7.3f) / 6.4f);
                }
                if (t >= 27 && t < 30)
                    ride.look = 38.f * smooth((t - 27.f) / 3.f);
                if (t >= 34) {
                    ride.look = 14.f * smooth((t - 36.f) / 4.f);
                    ride.tilt = 5.f * smooth((t - 36.f) / 4.f);
                }
                float cruise = t < 14 ? 14.f : t < 22 ? 0.f : t < 30 ? 8.f : t < 34 ? 0.f : 13.f;
                throttle = clamp((cruise - p.speed) * .45f + .00033f * cruise * cruise, 0.f, 1.f);
                ride.tick(1.f / fps, throttle, steer, false);
                if (!preview || frame % fps == 0)
                    ride.capture(engine, name.str(), preview ? 1 : 4);
            }
            if (frame % fps == 0)
                cout << int(t) << " s: " << p.x << " " << p.z << " yaw " << p.yaw / rad << " v " << p.speed
                     << " steer " << p.steer << endl;
            if (!preview) {
                sound.render(ride.world, throttle, false, ride.stopped(), block.data(), samples);
                audio.write((char *)block.data(), block.size() * sizeof(float));
                if (!audio)
                    fail("Demo audio write failed");
            }
        }
}
// Fixed views across both hotel elevations, the loop and the jetty.
static void barrackViews(Ride &ride, Engine &engine) {
    struct View {
        const char *name;
        V eye, target;
        float lens;
        bool night = false;
    };
    const View views[] = {
        {"riverside", {483, 4.09f, drive::center(483) + 1.91f}, {333, 6, drive::center(333) + 1.91f}, 80},
        {"approach", {406, 4.09f, drive::center(406) + 1.91f}, {330, 12, drive::center(330) + 1.91f}, 89},
        {"turn", {391, 4.09f, drive::center(391) + 1.91f}, {330, 11, drive::center(330) + 1.91f}, 102},
        {"lights", {353, 4.09f, drive::center(353) + 1.91f}, {311, 6, drive::center(311) + 1.91f}, 80},
        {"access", {380, 5.52f, -134}, {368, 4, -105}, 84},
        {"entry", {370.3f, 4.68f, -113.36f}, {357, 8, -77}, 88},
        {"hilton", {351, 4.2f, -84.64f}, {367, 7, -79}, 81},
        {"waterfront", {339, 21, -193}, {378, 30, -80}, 66},
        {"drive", {344, 4.7f, -45}, {310, 12, -83}, 92},
        {"tower", {278, 4.7f, -47}, {304, 34, -114}, 91},
        {"quay", {262, 3.9f, -76}, {276, 18, -143}, 85},
        {"ritz", {366, 6, -130}, {284, 26, -191}, 84},
        // The Barrack Street turn and the covered arrival court are hidden
        // by the dashboard or off to the side in the longer cruise checks.
        {"corner", {338, 4.09f, -139.4f}, {313, 6.35f, -152.5f}, 78},
        {"stop", {340, 4.1f, drive::center(340) + 1.6f}, {326, 3.59f, drive::center(326) - 1.6f}, 87},
        {"lanes", {335, 61, -148}, {329, 3, -151}, 77},
        {"howard", {201, 7.56f, -400.9f}, {179, 11.3f, -424.5f}, 88},
        {"station", {79, 9.26f, -409}, {49, 10, -381}, 79},
        {"sculpture", {64.7f, 8.77f, -398}, {57, 8.98f, -391}, 77},
        {"mobius", {63.6f, 8.96f, -394.7f}, {58.59f, 8.94f, -392.16f}, 67},
        {"william", {51, 5.94f, -348}, {34, 6.1f, -307}, 83},
        {"path", {1228, 4.20f, 227.7f}, {1215, 2.14f, 224.4f}, 78},
        {"grass", {1492, 3.76f, 324.8f}, {1482, 2.3f, 322}, 73},
        {"perth", {382, 15.6f, -957}, {392, 17.6f, -963}, 79},
        {"boobook", {382, 15.6f, -957}, {392, 17.6f, -963}, 79, true},
        {"arcade", {323, 4.09f, -147.4f}, {312, 7.5f, -171}, 83},
        {"arrival", {321, 4.09f, -164.7f}, {317.5f, 6.8f, -185}, 84},
        {"arrival-night", {321, 4.09f, -164.7f}, {317.5f, 6.8f, -185}, 84, true},
        {"chevron", {341.4f, 4.09f, -217.76f}, {352, 6, -254}, 83},
        {"exit", {295, 4.65f, -143}, {318, 8, -159}, 87},
        {"evening", {279, 4.6f, -48}, {304, 34, -114}, 88, true},
        {"overview", {383, 97, 84}, {318, 22, -111}, 77},
    };
    ride.key(SDLK_b);
    auto &car = ride.world.player;
    if (ride.cruising || ride.stopped() || !ride.world.canDrive(car.point(), forward(car.yaw), false))
        fail("Barrack Square approach is blocked");
    ride.hud.cockpit = NO;
    ride.capture(engine, "build/motor/barrack-pocket.jpg", 2);
    ride.hud.minimal = YES;
    for (auto &view : views) {
        V v = simd_normalize(view.target - view.eye);
        ride.world.teleport(view.eye.x - 9 * v.x, view.eye.z - 9 * v.z, atan2f(v.x, -v.z));
        ride.photo = true;
        ride.look = ride.tilt = 0;
        ride.hud.night = view.night;
        ride.vista = {view.eye, atan2f(v.x, -v.z) / rad, asinf(v.y) / rad, 0, view.lens};
        ride.capture(engine, "build/motor/barrack-" + string(view.name) + ".jpg", 2);
    }
}
static void proof(Ride &ride, Engine &engine) {
    fs::create_directories("build/motor");
    ride.capture(engine, "build/motor/cockpit.jpg");
    ride.hud.minimal = YES;
    struct CabinView {
        const char *name;
        float yaw, tilt;
    };
    constexpr CabinView seatViews[] = {{"passenger", -99, -9}, {"left", -64, -4}, {"driver", 65, -5},
                                       {"right", 92, 9},       {"roof", 76, 27},  {"visor", 43, 38},
                                       {"header", 0, 46},      {"console", -32, -24},
                                       {"wheel", 0, -30},      {"door", 80, -25}};
    // Check that each proof angle is reachable by dragging a real window.
    for (auto view : seatViews) {
        SDL_Event drag{};
        drag.type = SDL_MOUSEMOTION;
        drag.motion.state = SDL_BUTTON_LMASK;
        drag.motion.xrel = lround(view.yaw / .23f);
        drag.motion.yrel = lround(-view.tilt / .16f);
        ride.input(drag);
        if (fabsf(ride.look - view.yaw) > .12f || fabsf(ride.tilt - view.tilt) > .09f)
            fail("Cockpit look angle out of reach");
        ride.capture(engine, "build/motor/cabin-" + string(view.name) + ".jpg", 2);
        SDL_Event release{};
        release.type = SDL_MOUSEBUTTONUP;
        release.button.button = SDL_BUTTON_LEFT;
        ride.input(release);
        if (ride.look != 0 || ride.tilt != 0)
            fail("Cockpit did not return to forward view");
    }
    ride.hud.minimal = NO;
    for (int i = 0; i < 200; ++i)
        ride.tick(1 / 60.f, i < 85 ? 1 : 0, i > 191 ? .31f : 0, false);
    if (ride.world.player.speed <= 2 || ride.world.player.steer <= 0)
        fail("Car did not move or steer");
    ride.capture(engine, "build/motor/turn.jpg");
    ride.key(SDLK_TAB);
    ride.capture(engine, "build/motor/glass.jpg");
    ride.look = 38;
    ride.capture(engine, "build/motor/right.jpg");
    ride.look = -36;
    ride.capture(engine, "build/motor/left.jpg");
    ride.key(SDLK_TAB);
    ride.key(SDLK_c);
    ride.capture(engine, "build/motor/chase.jpg");
    ride.look = 63;
    ride.capture(engine, "build/motor/profile.jpg");
    for (int side : {-90, 90}) {
        ride.look = side;
        ride.capture(engine, "build/motor/side" + to_string(side) + ".jpg");
    }
    ride.key(SDLK_m);
    auto before = ride.world.player.x;
    ride.tick(.01f, 1, 0, false);
    if (!ride.hud.mapOpen || before != ride.world.player.x)
        fail("Map did not freeze drive");
    ride.capture(engine, "build/motor/map.jpg");
    auto pin = motorhud::marker(motorhud::cityRect(ride.hud.bounds.size), motorhud::places[5]);
    ride.tap(NSMakeRect(pin.x, pin.y, 0, 0));
    if (ride.hud.mapOpen || abs(before - ride.world.player.x) < 200)
        fail("Map move failed");
    ride.key(SDLK_c);
    ride.capture(engine, "build/motor/city.jpg");
    ride.key(SDLK_n);
    for (int i = 0; i < 110; ++i)
        ride.tick(1 / 60.f, 0, 0, false);
    ride.capture(engine, "build/motor/night.jpg");
    ride.key(SDLK_r);
    ride.key(SDLK_q);
    ride.key(SDLK_TAB);
    ride.key(SDLK_p);
    if (!ride.hud.minimal || ride.hud.quality || !ride.stopped())
        fail("HUD controls failed");
    int id = 0;
    ride.key(SDLK_r);
    ride.hud.night = 0;
    ride.hud.minimal = YES;
    for (auto &location : motorhud::places) {
        ride.hud.mapOpen = YES;
        auto point = motorhud::marker(motorhud::cityRect(ride.hud.bounds.size), location);
        if (![ride.hud teleportAtX:point.x y:point.y])
            fail("Landmark jump failed");
        ride.align();
        ride.hud.mapOpen = NO;
        auto p = ride.world.player;
        cout << location.name.UTF8String << " " << p.x << " " << p.z << " " << p.yaw / rad << endl;
        ride.capture(engine, "build/motor/spot" + to_string(id++) + ".jpg", 1);
    }
    auto href = panoramaURL(Camera{{945, 4, -1108.9f}, -90, 8, 0, 74});
    if (![href.absoluteString
            containsString:@"viewpoint=-31.9500000%2C115.8650000&heading=270.00&pitch=8.00&fov=74.00"])
        fail("Bad Street View projection");
    motorhud::Gallery gallery(ride.hud.bounds.size);
    int count = int(ride.hud.photoCount);
    if (count < 10)
        fail("Missing photo guide");
    for (int i = 0; i < count; ++i) {
        ride.key(SDLK_m);
        if (i)
            ride.tap(gallery.next);
        int index = int(ride.hud.photoIndex);
        if (index != (i + 1) % count)
            fail("Photo selection failed");
        ride.tap(gallery.jump);
        if (ride.hud.mapOpen || !ride.photo || !ride.hud.landmark.length)
            fail("Photo jump failed");
        auto &p = ride.world.player;
        cout << "Photo " << index << " at " << p.x << " " << p.z << " yaw " << p.yaw / rad << " look "
             << ride.look << endl;
        ride.capture(engine, "build/motor/photo" + to_string(index) + ".jpg", 2);
        if (index < 2) {
            ride.hud.night = 1;
            ride.capture(engine, "build/motor/photo" + to_string(index) + "-night.jpg", 2);
            ride.hud.night = 0;
        }
        ride.tick(1 / 60.f, 1, 0, false);
        if (ride.photo || !ride.hud.cockpit)
            fail("Photo didn't release camera");
    }
    cout << "PASS photos, Street View projection" << endl;
    // Repeatable kerb and lane comparisons from a driver's eye, in metres.
    for (auto p : {Car{246, -861, 21 * rad}, Car{344, -1250, -62 * rad}, Car{806, -110, -69 * rad},
                   Car{2015, -438, -69 * rad}}) {
        if (!ride.world.teleport(p.x, p.z, p.yaw))
            fail("Road width checkpoint unreachable");
        ride.align();
        ride.hud.quality = YES;
        auto &c = ride.world.player;
        cout << "Cross-section " << p.x << ": " << c.x << " " << c.z << " " << c.yaw / rad << endl;
        ride.capture(engine, "build/motor/road" + to_string(int(p.x)) + ".jpg");
    }
    cout << "PASS cockpit, steering, chase, map, teleport, night, detail and pause" << endl;
    ride.key(SDLK_v);
    ride.key(SDLK_p);
    ride.tick(.05f, 0, 0, false);
    if (ride.cruiseTime != 0)
        fail("Paused Riverside cruise moved");
    ride.key(SDLK_p);
    ride.tick(1 / 60.f, 0, .3f, false);
    if (ride.cruising || ride.world.player.steer <= 0)
        fail("Steering did not override cruise");
    ride.key(SDLK_v);
    ride.tick(1 / 60.f, 0, 0, true);
    if (ride.cruising || !ride.braking)
        fail("Brake did not override cruise");
    ride.key(SDLK_v);
    ride.hud.minimal = NO;
    ride.hud.night = ride.targetNight = 0;
    int last = -1;
    bool held = false, released = false;
    for (int i = 0; ride.cruising && i < 510 * 60; ++i) {
        // Capture the actual wait and release on the same driver's sightline.
        if (ride.route.station >= 1515 && ride.route.station < 1523) {
            auto phase = ride.world.signals.heads().x;
            if (!held && phase <= 0 && ride.world.player.speed < .01f) {
                held = true;
                ride.capture(engine, "build/motor/barrack-red.jpg", 4);
                ride.hud.cockpit = NO;
                ride.capture(engine, "build/motor/barrack-stop-line.jpg", 4);
                ride.hud.cockpit = YES;
            }
            if (held && !released && phase == 1) {
                released = true;
                ride.capture(engine, "build/motor/barrack-green.jpg", 4);
            }
        }
        // Individual proofs at the video landmarks, never a movie.
        for (int station : {0,    227,  563,  851,  1190, 1470, 1530, 1547, 1562, 1592, 1620,
                            1780, 1954, 2093, 2220, 2395, 2790,
                            3130, 3242, 3270, 3370, 3600, 3900, 4022, 4396, 4440, 4560, 4690, 4840}) {
            if (station <= last || station > ride.route.station)
                continue;
            last = station;
            ride.hud.minimal = station != 0 && station != 1592 && station != 3130;
            ride.capture(engine, "build/motor/foreshore-" + to_string(station) + ".jpg", 1);
            if (station == 1592) {
                ride.key(SDLK_m);
                ride.capture(engine, "build/motor/foreshore-map.jpg", 1);
                ride.key(SDLK_m);
            }
        }
        ride.tick(1.f / 60, 0, 0, false);
    }
    if (!held || !released)
        fail("Expected the cruise to wait for green on Riverside Drive");
    if (ride.cruising || !ride.hud.paused || ride.route.station < ride.route.end() - 1 || last < 4840)
        fail("Foreshore cruise missed the map boundary");
    cout << "PASS Foreshore cruise " << ride.world.player.travel << " m in " << ride.cruiseTime << " s"
         << endl;
    ride.startFilmShot();
    ride.hud.minimal = YES;
    ride.hud.night = ride.targetNight = 0;
    auto &car = ride.world.player;
    for (int i = 0; i < 40 * 60; ++i) {
        if (i == 0 || i == 14 * 60 || i == 28 * 60 || i == 39 * 60)
            ride.capture(engine, "build/motor/riverside-" + to_string(i / 60) + ".jpg", 1);
        ride.tick(1 / 60.f, 0, 0, false);
        if (ride.stopped() || fabsf(drive::lateral(car.x, car.z)) > 2.1f || car.speed < 12.f)
            fail("Riverside cruise left its lane or stopped early");
    }
    ride.tick(1 / 60.f, 0, 0, false);
    if (ride.cruising || !ride.hud.paused || !ride.hud.cockpit || fabsf(car.travel - 500) > .2f)
        fail("Riverside cruise missed its endpoint");
    cout << "PASS Riverside takeover, pause, speed and " << car.travel << " m cruise" << endl;
    ride.hud.paused = NO;
    barrackViews(ride, engine);
}
} // namespace motor
static void motorViewer(string mode) {
    if (SDL_Init(SDL_INIT_VIDEO))
        fail(SDL_GetError());
    @autoreleasepool {
        motor::Ride ride;
        bool test = mode == "test";
        if (mode == "foreshore" || mode == "junction") {
            Engine engine(1920, 1080, true, true, &ride.world);
            motor::foreshoreMovie(ride, engine, mode == "junction");
        } else if (mode == "demo" || mode == "story" || mode == "cinema" || mode == "scout" || mode == "riverside" ||
                   mode == "riverside4k" || mode == "survey") {
            bool preview = mode == "story" || mode == "scout" || mode == "survey";
            bool uhd = mode == "riverside4k";
            int height = uhd ? 2160 : preview ? 720 : 1080;
            Engine engine(height * 16 / 9, height, !uhd, true, &ride.world);
            motor::demo(ride, engine, mode);
        } else if (mode == "proof") {
            Engine engine(1280, 720, true, true, &ride.world);
            motor::proof(ride, engine);
        } else {
            SDL_Window *window =
                SDL_CreateWindow("Perth  /  Riverside Drive     |     Map © OpenStreetMap contributors  ·  "
                                 "openstreetmap.org/copyright",
                                 SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED, 1280, 720, SDL_WINDOW_SHOWN);
            if (!window)
                fail(SDL_GetError());
            SDL_SysWMinfo info;
            SDL_VERSION(&info.version);
            if (!SDL_GetWindowWMInfo(window, &info))
                fail(SDL_GetError());
            NSView *host = info.info.cocoa.window.contentView;
            Engine engine(1920, 1080, true, true, &ride.world);
            ride.openStreets(engine, mode == "aerial");
            auto surface = [[FlightSurface alloc] initWithFrame:host.bounds];
            surface.autoresizingMask = NSViewWidthSizable | NSViewHeightSizable;
            auto layer = [CAMetalLayer layer];
            layer.device = engine.dev;
            layer.framebufferOnly = NO;
            layer.pixelFormat = MTLPixelFormatBGRA8Unorm;
            // Without this a wide-gamut display stretches every colour and the picture looks oversaturated.
            CGColorSpaceRef srgb = CGColorSpaceCreateWithName(kCGColorSpaceSRGB);
            layer.colorspace = srgb;
            CGColorSpaceRelease(srgb);
            surface.layer = layer;
            surface.wantsLayer = YES;
            [host addSubview:surface];
            [host addSubview:ride.hud];
            layer.drawableSize = CGSizeMake(engine.width, engine.height);
            layer.contentsGravity = kCAGravityResizeAspect;
            motor::Sound sound;
            street::Mixer mixer;
            sound.street = [&](float *samples, int count, bool paused) { mixer.add(*ride.play, samples, count, paused); };
            if (!test && !sound.open())
                cerr << "Playing without audio: " << SDL_GetError() << endl;
            bool full = false;
            int frames = 0;
            double then = seconds(), start = then;
            float pace = 1 / 60.f, owed = 0;
            double nextChart = 0;
            while (ride.running)
                @autoreleasepool {
                    SDL_Event e;
                    while (SDL_PollEvent(&e)) {
                        ride.input(e);
                        if (e.type == SDL_KEYDOWN || e.type == SDL_MOUSEBUTTONDOWN ||
                            e.type == SDL_WINDOWEVENT)
                            nextChart = 0;
                    }
                    if (full != ride.fullscreen) {
                        full = ride.fullscreen;
                        SDL_SetWindowFullscreen(window, full ? SDL_WINDOW_FULLSCREEN_DESKTOP : 0);
                    }
                    if (!ride.running)
                        break;
                    const int width = ride.hud.quality ? 1920 : 1280;
                    if (width != engine.width)
                        engine.resizeFrame(width, width * 9 / 16);
                    layer.drawableSize = CGSizeMake(engine.width, engine.height);
                    auto keys = SDL_GetKeyboardState(nullptr);
                    float throttle = (keys[SDL_SCANCODE_W] || keys[SDL_SCANCODE_UP]) -
                                     (keys[SDL_SCANCODE_S] || keys[SDL_SCANCODE_DOWN]);
                    float steer = (keys[SDL_SCANCODE_D] || keys[SDL_SCANCODE_RIGHT]) -
                                  (keys[SDL_SCANCODE_A] || keys[SDL_SCANCODE_LEFT]);
                    if (test) {
                        if (frames == 45 || frames == 85)
                            ride.key(SDLK_c);
                        if (frames == 80 || frames == 84)
                            ride.key(SDLK_m);
                        throttle = frames < 40 ? 1 : 0;
                        steer = frames > 32 && frames < 39 ? .3f : 0;
                    }
                    double now = seconds();
                    float dt = clamp(float(now - then), .0001f, .075f);
                    then = now;
                    ride.hud.fps += .05f * (1 / dt - ride.hud.fps);
                    // Frames are measured a little unevenly. Even steps keep the motion smooth, and the clock catches up.
                    pace += (dt - pace) * .12f;
                    if (fabsf(dt - pace) < pace * .5f && !test) {
                        owed += dt - pace;
                        dt = pace + clamp(owed * .1f, -pace * .1f, pace * .1f);
                        owed -= dt - pace;
                    } else owed = 0;
                    auto held = [&](SDL_Scancode a, SDL_Scancode b) { return float(keys[a] || keys[b]); };
                    auto &hands = ride.controls;
                    hands.pedal = throttle;
                    hands.steer = steer;
                    hands.handbrake = hands.jump = keys[SDL_SCANCODE_SPACE];
                    hands.ahead = held(SDL_SCANCODE_W, SDL_SCANCODE_UP) - held(SDL_SCANCODE_S, SDL_SCANCODE_DOWN);
                    hands.across = float(keys[SDL_SCANCODE_D]) - float(keys[SDL_SCANCODE_A]);
                    hands.rise = held(SDL_SCANCODE_SPACE, SDL_SCANCODE_PAGEUP) - held(SDL_SCANCODE_X, SDL_SCANCODE_PAGEDOWN);
                    hands.run = held(SDL_SCANCODE_LSHIFT, SDL_SCANCODE_RSHIFT) > 0;
                    if (ride.pointing()) // arrow keys can turn the view as well
                        ride.play->yaw += (float(keys[SDL_SCANCODE_RIGHT]) - float(keys[SDL_SCANCODE_LEFT])) * dt * 95;
                    if (bool(SDL_GetRelativeMouseMode()) != ride.pointing())
                        SDL_SetRelativeMouseMode(ride.pointing() ? SDL_TRUE : SDL_FALSE);
                    ride.tick(dt, throttle, steer, keys[SDL_SCANCODE_SPACE]);
                    sound.update(ride.world, ride.gas, keys[SDL_SCANCODE_SPACE], ride.stopped(), ride.play->mode != street::Play::Driving);
                    // Nothing moves on the full map. Only redraw on input
                    // or when the invalid-destination hint can expire.
                    if (!ride.hud.mapOpen || now >= nextChart) {
                        [ride.hud setNeedsDisplay:YES];
                        nextChart = ride.hud.mapOpen ? now + .5 : 0;
                    }
                    auto drawable = [layer nextDrawable];
                    if (!drawable)
                        continue;
                    Cmd cmd = [engine.queue commandBuffer];
                    ride.draw(engine, cmd, drawable.texture);
                    [cmd presentDrawable:drawable];
                    [cmd commit];
                    if (test) {
                        [cmd waitUntilCompleted];
                        check(cmd.error);
                        // Inspect the actual window layer, including the
                        // backing scale used by AppKit on this display.
                        if (frames == 83 || frames == 108) {
                            auto image = (__bridge CGImageRef)ride.hud.layer.contents;
                            if (!image)
                                fail("Empty window overlay");
                            auto bytes = CGDataProviderCopyData(CGImageGetDataProvider(image));
                            auto pixels = CFDataGetBytePtr(bytes);
                            auto size = ride.hud.bounds.size;
                            auto alpha = [&](double x, double y) {
                                size_t i = size_t(x / size.width * CGImageGetWidth(image));
                                size_t j = size_t(y / size.height * CGImageGetHeight(image));
                                return pixels[j * CGImageGetBytesPerRow(image) + 4 * i + 3];
                            };
                            if (frames == 83) {
                                motorhud::Gallery g(size);
                                if (alpha(NSMidX(g.jump), NSMidY(g.jump)) < 250)
                                    fail("Map action missing from layer");
                            } else {
                                auto r = std::clamp(size.height * .216, 114., 183.) / 2;
                                if (alpha(32 + r, size.height - r - 32) < 210 || alpha(32 + r, 32 + r) > 10)
                                    fail("Missing or inverted map inset");
                            }
                            CFRelease(bytes);
                        }
                        if (++frames == 120) {
                            cout << "PASS " << frames << " frames " << engine.width << "x" << engine.height
                                 << " at " << frames / (seconds() - start) << " fps" << endl;
                            if (ride.hud.quality) {
                                ride.key(SDLK_q);
                                ride.key(SDLK_r);
                                frames = 0;
                                start = then = seconds();
                            } else
                                ride.running = false;
                        }
                    }
                }
            [ride.hud removeFromSuperview];
            [surface removeFromSuperview];
            SDL_DestroyWindow(window);
        }
    }
    SDL_Quit();
}
