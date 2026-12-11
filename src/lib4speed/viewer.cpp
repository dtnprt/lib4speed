/* lib4speed-viewer: NFS III track viewer with a free camera on the lib4speed render backends.
 *   lib4speed-viewer <gamedata/tracks/trkNNN> [--backend gl|vk] [--size WxH] [--pos x,y,z] [--yaw deg] [--pitch deg] [--shot file.png]
 * Keys: WASD move, Q/E down/up, Shift fast, right mouse button held = look, wheel = speed, F1 info overlay, H HUD on/off, J next HUD skin, F2 textures, F3 vertex shade, F4 wireframe,
 *       +/- draw distance, F9 screenshot (./lib4speed_<n>.png), Esc quit. --shot writes one screenshot after a few frames and exits. */
#include "backend.h"
#include "carspec.h"
#include "ground.h"
#include "hud.h"
#include "dashboard.h"
#include "skid.h"
#include "particles.h"
#include "sound.h"
#include "nfs4_vroad.h"
#include "nfs4_exe.h"
#include "road.h"
#include "scene.h"
#include "parity.h"
#include "knock.h"
#include "physics/nfs3_vehicle.h"
#include "physics/ai_world.h"
#include "physics/nfs4_ai_race.h"
#include "physics/original_data.h"
#include "vehicle.h"

#include <filesystem>
#include <fstream>
#include <SDL3/SDL.h>
#include <SDL3/SDL_main.h>
#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/type_ptr.hpp>
#include <algorithm>

#include <cmath>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

using namespace lib4speed;

static bool savePng(Backend& backend, const std::string& file)
{
    int w = 0, h = 0;
    std::vector<uint8_t> px;
    if (!backend.readPixels(w, h, px))
        return false;
    SDL_Surface* s = SDL_CreateSurfaceFrom(w, h, SDL_PIXELFORMAT_RGBA32, px.data(), w * 4);
    const bool ok = s && SDL_SavePNG(s, file.c_str());
    SDL_DestroySurface(s);
    SDL_Log("screenshot %s: %s", file.c_str(), ok ? "ok" : SDL_GetError());
    return ok;
}

// Offline measurements of the driving model on a synthetic straight road (no window needed): acceleration, top speed, braking, steady turning.

/* gamepad: the first connected pad drives the car (left stick steers, triggers = throttle/brake, A = handbrake, X = horn, Y = respawn); the keyboard works at the same time */
struct PadInput {
    SDL_Gamepad* pad = nullptr;
    void update()
    {
        if (!pad)
        {
            int n = 0;
            SDL_JoystickID* ids = SDL_GetGamepads(&n);
            if (ids && n > 0)
            {
                pad = SDL_OpenGamepad(ids[0]);
                if (pad) SDL_Log("gamepad: %s (left stick steers, triggers throttle/brake; the keyboard always wins when a key is pressed)", SDL_GetGamepadName(pad));
            }
            SDL_free(ids);
        }
        else if (!SDL_GamepadConnected(pad))
        {
            SDL_CloseGamepad(pad);
            pad = nullptr;
        }
    }
    static float axis(SDL_Gamepad* p, SDL_GamepadAxis a, float dead)
    {
        const float v = float(SDL_GetGamepadAxis(p, a)) / 32767.f;
        const float m = std::fabs(v);
        if (m < dead) return 0.f;
        return (v < 0 ? -1.f : 1.f) * (m - dead) / (1.f - dead);
    }
};

/* --replay-input <file> --replay-start <trace of the original> --trace-out <file> [--replay-ticks n]: runs our physics with the controller bytes the original got and writes the same state trace
 * (parity.h); tools/parity_compare.py shows where the two diverge */
static void runParityReplay(Nfs3Vehicle& vehicle, const std::string& inputFile, const std::string& startFile, const std::string& outFile, int ticks)
{
    ParityRecord start;
    bool have = false;
    const int from = std::getenv("L4S_REPLAY_FROM") ? std::atoi(std::getenv("L4S_REPLAY_FROM")) : 0;   // debug: start from the original's state before tick n (separates later code from earlier drift)
    if (std::FILE* f = std::fopen(startFile.c_str(), "r"))
    {
        char line[1024];
        while (std::fgets(line, sizeof(line), f))
        {
            if (!have) have = parseParity(line, start) && start.n == from;
            else { parseParityAxes(line, start); break; }   // the optional B line right after the first S line
        }
        std::fclose(f);
    }
    if (!have) { std::fprintf(stderr, "replay: no start record in %s\n", startFile.c_str()); return; }
    const std::vector<ParityInput> script = readParityInput(inputFile.c_str());
    std::FILE* out = std::fopen(outFile.c_str(), "w");
    if (!out) { std::fprintf(stderr, "replay: cannot write %s\n", outFile.c_str()); return; }
    vehicle.parityInit(start);
    /* L4S_REPLAY_STATE=<memory dump of the same run>: start from the complete car state (a driver who held the pedals through the countdown leaves the drivetrain wound up) */
    if (const char* state = std::getenv("L4S_REPLAY_STATE"))
        if (!vehicle.replayLoad(state, from)) std::fprintf(stderr, "replay: no record %d in %s\n", from, state);
    size_t pos = 0;
    for (int n = from; n < ticks; ++n)
    {
        while (pos + 1 < script.size() && script[pos + 1].n <= n) ++pos;
        const bool active = !script.empty() && script[pos].n <= n;
        const int steer = active ? script[pos].steer : 0, thr = active ? script[pos].thr : 0, brk = active ? script[pos].brk : 0, btn = active ? script[pos].btn : 0;
        ParityRecord r = vehicle.parityRecord();
        r.inSteer = steer; r.inThr = thr; r.inBrk = brk; r.inBtn = btn;
        writeParity(out, r);
        vehicle.parityTick(steer, thr, brk, btn);
    }
    std::fclose(out);
    std::printf("replay: %d ticks written to %s\n", ticks, outFile.c_str());
}

/* the road condition in bad weather: "type" of the weather section of the track's 3trNNw.hrz, modulo 3 like the original (1 rain, 2 snow) */
static int trackWeatherType(const std::string& trackDir)
{
    std::error_code ec;
    for (const auto& e : std::filesystem::directory_iterator(trackDir, ec))
    {
        std::string n = e.path().filename().string();
        for (char& c : n) c = char(std::tolower(static_cast<unsigned char>(c)));
        if (n.size() != 10 || n.compare(0, 3, "3tr") != 0 || n.compare(5, 5, "w.hrz") != 0)
            continue;
        std::ifstream f(e.path());
        std::string line;
        bool section = false, type = false;
        while (std::getline(f, line))
        {
            if (line.find("weather parameters") != std::string::npos) section = true;
            else if (section && line.find("/* type */") != std::string::npos) type = true;
            else if (type) return std::atoi(line.c_str()) % 3;
        }
    }
    return 1;
}

static void runDriveTest(const CarSpec& spec)
{
    std::vector<RoadPoint> pts;
    for (int i = 0; i < 1400; ++i)
    {
        RoadPoint rp;
        rp.position = glm::vec3(0, 0, float(i) * 6.f);
        rp.forward = glm::vec3(0, 0, 1);
        rp.up = glm::vec3(0, 1, 0);
        rp.distLeft = rp.distRight = 900.f;
        pts.push_back(rp);
    }
    Road road;
    road.set(pts);
    const auto fresh = [&](Nfs3Vehicle& v) { v.init(spec, &road, glm::vec3(0, 0, 10), glm::vec3(0, 0, 1), nullptr); };
    Nfs3Vehicle v;
    fresh(v);
    VehicleInput in;
    in.throttle = 1.f;
    double t = 0, tTo60 = -1, tTo100 = -1, tQuarter = -1, vQuarter = 0, top = 0, z0 = v.position().z;
    int lastGear = 0;
    std::printf("== %s: acceleration, full throttle from standstill (automatic gearbox)\n", "car");
    for (int i = 0; i < 120 * 60; ++i)
    {
        v.step(1.f / 120.f, in);
        t += 1.0 / 120.0;
        const double kmh = double(v.speedKmh());
        if (tTo60 < 0 && kmh >= 96.56) tTo60 = t;
        if (tTo100 < 0 && kmh >= 100.0) tTo100 = t;
        if (tQuarter < 0 && double(v.position().z) - z0 >= 402.3) { tQuarter = t; vQuarter = kmh; }
        top = std::max(top, kmh);
        if (v.gear() != lastGear || i % (120 * 5) == 0)
        {
            std::printf("  t %5.2f s  %6.1f km/h  gear %d  %5.0f rpm  %6.1f m\n", t, kmh, v.gear(), double(v.rpm()), double(v.position().z) - z0);
            lastGear = v.gear();
        }
    }
    std::printf("  0-60 mph %.2f s, 0-100 km/h %.2f s, 1/4 mile %.2f s at %.0f km/h, top speed after 60 s %.1f km/h (carp.txt maximum %.1f km/h)\n", tTo60, tTo100, tQuarter, vQuarter, top, spec.maxSpeed * 3.6);
    // braking from 100 km/h
    fresh(v);
    in.throttle = 0.f;
    for (int i = 0; i < 120 * 10 && v.speedKmh() < 100.f; ++i) { VehicleInput g; g.throttle = 1.f; v.step(1.f / 120.f, g); }
    const double zb = v.position().z, tb0 = t;
    (void)tb0;
    in.brake = 1.f;
    double tb = 0;
    while (v.speedKmh() > 0.5f && tb < 20)
    {
        v.step(1.f / 120.f, in);
        tb += 1.0 / 120.0;
    }
    std::printf("== braking from 100 km/h: %.1f m in %.2f s (carp.txt maximum deceleration %.2f m/s^2 would give %.1f m)\n", double(v.position().z) - zb, tb, spec.brakeDecel, 27.78 * 27.78 / (2 * spec.brakeDecel));
    // steady turn: full steering lock at 60 km/h held by a simple speed governor
    fresh(v);
    for (int i = 0; i < 120 * 12 && v.speedKmh() < 60.f; ++i) { VehicleInput g; g.throttle = 1.f; v.step(1.f / 120.f, g); }
    double maxAy = 0;
    for (int i = 0; i < 120 * 6; ++i)
    {
        VehicleInput g;
        g.steer = 1.f;
        g.throttle = v.speedKmh() < 60.f ? 0.6f : 0.f;
        v.step(1.f / 120.f, g);
        maxAy = std::max(maxAy, double(std::fabs(v.lateralAccel())));
    }
    std::printf("== full steering at ~60 km/h: speed %.1f km/h, steering angle %.1f deg, peak lateral acceleration %.2f g\n", double(v.speedKmh()), double(v.steerAngle() * 57.2958f), maxAy / 9.81);
    // 100 km/h lane change style: steer 0.3 for 1 s, then back: just report that nothing explodes
    fresh(v);
    for (int i = 0; i < 120 * 15 && v.speedKmh() < 100.f; ++i) { VehicleInput g; g.throttle = 1.f; v.step(1.f / 120.f, g); }
    double maxYaw = 0;
    for (int i = 0; i < 120 * 4; ++i)
    {
        VehicleInput g;
        g.steer = i < 120 ? 0.35f : (i < 240 ? -0.35f : 0.f);
        g.throttle = 0.4f;
        v.step(1.f / 120.f, g);
        maxYaw = std::max(maxYaw, double(std::fabs(v.lateralAccel())));
    }
    std::printf("== steering pulse at 100 km/h: lateral acceleration peak %.2f g, final speed %.1f km/h, heading error %.1f deg\n", maxYaw / 9.81, double(v.speedKmh()), double(std::asin(std::min(1.f, std::fabs(v.forward().x))) * 57.2958f));
    // handling with DIGITAL keyboard steering (full lock or nothing): held for 3 s and tapped for 0.4 s at several speeds
    std::printf("== keyboard steering: speed | hold full lock for 3 s: peak lateral g, final sideslip deg, spun? | tap 0.4 s: peak sideslip deg, heading change deg, sideslip 2 s later deg\n");
    for (double kmh : {40.0, 70.0, 100.0, 140.0, 180.0, 220.0})
    {
        double res[6] = {0, 0, 0, 0, 0, 0};
        for (int mode = 0; mode < 2; ++mode)
        {
            fresh(v);
            const double target = kmh / 3.6;
            for (int i = 0; i < 120 * 40 && double(v.speed()) < target; ++i) { VehicleInput g; g.throttle = 1.f; v.step(1.f / 120.f, g); }
            const glm::vec3 f0 = v.forward();
            double peakAy = 0, peakBeta = 0, beta2 = 0;
            const int steps = 120 * (mode == 0 ? 3 : 4);
            for (int i = 0; i < steps; ++i)
            {
                VehicleInput g;
                g.steer = (mode == 0 ? i < 120 * 3 : i < 48) ? 1.f : 0.f;
                g.throttle = double(v.speed()) < target ? 0.7f : 0.2f;   // roughly holds the speed
                v.step(1.f / 120.f, g);
                const glm::vec3 vel = v.velocity();
                const double beta = std::atan2(double(glm::dot(vel, v.left())), std::max(0.5, double(glm::dot(vel, v.forward())))) * 57.2958;
                peakAy = std::max(peakAy, double(std::fabs(v.lateralAccel())));
                peakBeta = std::max(peakBeta, std::fabs(beta));
                if (mode == 1 && i == 120 * 3 - 1) beta2 = std::fabs(beta);
                if (mode == 0) res[1] = beta;
            }
            const double heading = std::acos(std::min(1.f, std::max(-1.f, glm::dot(f0, v.forward())))) * 57.2958;
            if (mode == 0) { res[0] = peakAy / 9.81; res[2] = peakBeta > 45 ? 1 : 0; }
            else { res[3] = peakBeta; res[4] = heading; res[5] = beta2; }
        }
        std::printf("   %3.0f km/h | %.2f g, %5.1f deg, %s | %5.1f deg, %5.1f deg, %5.1f deg\n", kmh, res[0], res[1], res[2] > 0 ? "SPUN" : "ok", res[3], res[4], res[5]);
    }
}


// pure pursuit on the road centre with a curvature dependent speed: the driver of the test autopilot and of the stand-in opponents
static VehicleInput autopilotInput(const Nfs3Vehicle& v, const Road& road, float aggression)
{
    VehicleInput in;
    const int base = v.lapIndexHint();
    const auto at = [&](int i) -> const RoadPoint& { return road.point(size_t(road.loop() ? ((i % int(road.size())) + int(road.size())) % int(road.size()) : std::min(std::max(i, 0), int(road.size()) - 1))); };
    const float look = 9.f + 0.30f * std::fabs(v.speed());
    const int ahead = base + std::max(2, int(look / 6.f));
    // L4S_AUTOPILOT_OFFSET=<metres>: the test autopilot drives this far left of the centre (negative: right; tests of roadside objects)
    static const float offset = std::getenv("L4S_AUTOPILOT_OFFSET") ? float(std::atof(std::getenv("L4S_AUTOPILOT_OFFSET"))) : 0.f;
    const RoadPoint& target = at(ahead);
    const glm::vec3 toT = target.position + (aggression == 1.f ? glm::normalize(glm::cross(target.up, target.forward)) * offset : glm::vec3(0.f)) - v.position();
    const float angErr = std::atan2(glm::dot(toT, v.left()), glm::dot(toT, v.forward()));
    in.steer = std::min(std::max(angErr * 1.7f, -1.f), 1.f);
    const int farIdx = base + std::max(5, int((1.6f * std::fabs(v.speed()) + 25.f) / 6.f));
    float maxTurn = 0.f;
    for (int k = 1; k <= 6; ++k)   // the sharpest bend within the braking distance
    {
        const int i0 = base + (farIdx - base) * (k - 1) / 6, i1 = base + (farIdx - base) * k / 6;
        const float ang = std::acos(std::min(1.f, std::max(-1.f, glm::dot(at(i0).forward, at(i1).forward)))) / std::max(6.f, float(i1 - i0) * 6.f);
        maxTurn = std::max(maxTurn, ang);
    }
    const float vTarget = std::min(75.f, std::sqrt(5.0f * aggression / std::max(maxTurn, 1e-4f)));
    const float vNow = v.speed();
    in.throttle = vNow < vTarget ? 1.f : 0.f;
    in.brake = vNow > vTarget + 2.f ? std::min(1.f, (vNow - vTarget) / 8.f) : 0.f;
    return in;
}

int main(int argc, char* argv[])
{
    std::string trackDir, backendName = "gl", shotFile;
    int width = 1280, height = 720;
    bool havePos = false, haveYaw = false, havePitch = false;
    glm::vec3 pos(0);
    float yaw = 0, pitch = 0, fovDeg = 0;
    bool shadeOn = true;
    int paintIndex = 0, benchFrames = 0;
    bool noDrive = false, driveTest = false, autopilot = false;
    int opponents = std::getenv("L4S_OPPONENTS") ? std::atoi(std::getenv("L4S_OPPONENTS")) : 0;
    bool traffic = std::getenv("L4S_TRAFFIC") != nullptr;   // --traffic: the free places of the 8 fill with traffic (the game's traffic option)   // --opponents <n>: cars driven by the autopilot logic (a stand-in until the original's AI is ported)
    std::string replayInput, replayStart, traceOut, lockstepDump;
    int replayTicks = 600;
    int weather = 0;
    int32_t raceSeed = 0;
    int trafficCars = 0;   // scene.cars after the opponents
    std::vector<int> nfs4TrafficIds;   // NFS4: the model ids of the traffic cars (the last trafficCars of scene.cars)
    int policeCars = 0;    // NFS4: police cars after the traffic (L4S_POLICE=<n>, TRAFFIC/PURSUIT/<model>)
    std::string carDirForSound;
    float soundRedline = 6000.f, soundIdle = 900.f;
    bool manual = false;
    float shotAt = 0.f;   // --shot-at <s>: fixed 1/60 s steps, screenshot at this virtual time (with L4S_DRIVE_SCRIPT="UP:0-12,LEFT:6-8" for scripted key presses)   // --free: no driving model, the car only stands (wheel demo keys)
    bool lightsOn = false;   // key L: lights on/off, the pop-up headlights of the Corvette, F355 and Diablo go up and down
    std::string carName = "corv";   // NFS III car folder (gamedata/carmodel/<name>), "none" = no car
    for (int i = 1; i < argc; ++i)
    {
        const std::string a = argv[i];
        auto next = [&]() -> const char* { return i + 1 < argc ? argv[++i] : ""; };
        if (a == "--backend") backendName = next();
        else if (a == "--size") std::sscanf(next(), "%dx%d", &width, &height);
        else if (a == "--pos") { float x, y, z; if (std::sscanf(next(), "%f,%f,%f", &x, &y, &z) == 3) { pos = {x, y, z}; havePos = true; } }
        else if (a == "--yaw") { yaw = float(std::atof(next())) * 3.14159265f / 180.f; haveYaw = true; }
        else if (a == "--pitch") { pitch = float(std::atof(next())) * 3.14159265f / 180.f; havePitch = true; }
        else if (a == "--shot") shotFile = next();
        else if (a == "--fov") fovDeg = float(std::atof(next()));
        else if (a == "--noshade") shadeOn = false;
        else if (a == "--car") carName = next();
        else if (a == "--paint") paintIndex = std::atoi(next());
        else if (a == "--lights") lightsOn = true;
        else if (a == "--free") noDrive = true;
        else if (a == "--drive-test") driveTest = true;
        else if (a == "--manual") manual = true;   // manual gearbox (E up, Q down)
        else if (a == "--wet") weather = -1;   // bad weather: the track's kind (rain or snow)
        else if (a == "--replay-input") replayInput = next();
        else if (a == "--replay-start") replayStart = next();
        else if (a == "--lockstep") lockstepDump = next();
        else if (a == "--trace-out") traceOut = next();
        else if (a == "--replay-ticks") replayTicks = std::atoi(next());
        else if (a == "--autopilot") autopilot = true;
        else if (a == "--opponents") opponents = std::atoi(next());
        else if (a == "--traffic") traffic = true;
        else if (a == "--shot-at") shotAt = float(std::atof(next()));
        else if (a == "--bench") benchFrames = std::atoi(next());
        else if (a == "--car-tex-scale") setCarTextureScale(std::atoi(next()));
        else trackDir = a;
    }
    if (trackDir.empty())
    {
        std::fprintf(stderr, "usage: %s <gamedata/tracks/trkNNN> [--backend gl|vk] [--size WxH] [--pos x,y,z] [--yaw deg] [--pitch deg] [--shot file.png]\n", argv[0]);
        return 1;
    }

    Scene scene;
    std::string error;
    // the values of the original that live in nfs3.exe (surface grip, clutch): from the game folder three levels above the track
    if (!physics::loadOriginalData(std::filesystem::path(trackDir) / "../../.."))
        (void)physics::originalData();   // falls back to $L4S_NFS3_DIR and the usual folders, warns when nothing is found
    const bool nfs4 = isNfs4TrackDirectory(trackDir);
    const bool sceneLoaded = nfs4 ? loadNfs4Scene(trackDir, scene, error) : loadNfs3Scene(trackDir, scene, error);
    if (sceneLoaded && SDL_getenv("L4S_TEX_DUMP"))
    {   // debug: all texture layers side by side (16 per row) as one PNG
        const int cols = 16, rows = int((scene.texLayers + cols - 1) / cols), w = int(scene.texWidth), h = int(scene.texHeight);
        std::vector<uint8_t> atlas(size_t(cols) * w * rows * h * 4, 0);
        for (uint32_t l = 0; l < scene.texLayers; ++l)
            for (int y = 0; y < h; ++y)
                std::memcpy(&atlas[((size_t(l / cols) * h + y) * cols * w + size_t(l % cols) * w) * 4], &scene.texels[(size_t(l) * w * h + size_t(y) * w) * 4], size_t(w) * 4);
        SDL_Surface* sf = SDL_CreateSurfaceFrom(cols * w, rows * h, SDL_PIXELFORMAT_RGBA32, atlas.data(), cols * w * 4);
        SDL_Log("texture dump %s: %s", SDL_getenv("L4S_TEX_DUMP"), sf && SDL_SavePNG(sf, SDL_getenv("L4S_TEX_DUMP")) ? "ok" : SDL_GetError());
        SDL_DestroySurface(sf);
    }
    if (!sceneLoaded)
    {
        std::fprintf(stderr, "track load failed: %s\n", error.c_str());
        return 1;
    }
    KnockAnimation knockAnimation;
    if (!scene.knockObjects.empty() && !knockAnimation.load(trackDir))
        std::fprintf(stderr, "no fall animations (trNN02.can / trNN03.can) in %s\n", trackDir.c_str());
    SDL_Log("scene: %zu vertices (%zu triangles), %zu ranges, %u texture layers of %ux%u, bounds (%.0f %.0f %.0f)..(%.0f %.0f %.0f)", scene.vertices.size(),
            scene.vertices.size() / 3, scene.ranges.size(), scene.texLayers, scene.texWidth, scene.texHeight, double(scene.boundsMin[0]), double(scene.boundsMin[1]),
            double(scene.boundsMin[2]), double(scene.boundsMax[0]), double(scene.boundsMax[1]), double(scene.boundsMax[2]));
    if (carName != "none")
    {
        // NFS4 tracks: the cars of the NFS4 game (DATA/CARS/<NAME>, found through TR.FRD's real path) when the name is one of them
        std::filesystem::path nfs4Cars;
        if (nfs4)
        {
            std::error_code ec;
            for (const auto& e : std::filesystem::directory_iterator(trackDir, ec))
                if (e.path().filename() == "TR.FRD") nfs4Cars = std::filesystem::canonical(e.path(), ec).parent_path().parent_path().parent_path() / "CARS";
        }
        auto upper = [](std::string n) { for (char& c : n) c = char(std::toupper(static_cast<unsigned char>(c))); return n; };
        const bool nfs4Car = !nfs4Cars.empty() && std::filesystem::exists(nfs4Cars / upper(carName) / "CAR.VIV");
        std::string carDir = nfs4Car ? (nfs4Cars / upper(carName)).string() : trackDir + "/../../carmodel/" + carName;
        carDirForSound = carDir;
        if (!nfs4Car && !nfs4Cars.empty())
        {
            // an NFS II SE car on an NFS4 track (a test of the engine): L4S_NFS2SE_DIR = the NFS II SE game folder (default: nfs2se/game next to
            // nfs4/); physics and sound come from the NFS4 car of the same name, else from L4S_NFS2_DONOR (default FF50)
            const std::filesystem::path nfs2se = std::getenv("L4S_NFS2SE_DIR") ? std::filesystem::path(std::getenv("L4S_NFS2SE_DIR"))
                                                                               : nfs4Cars.parent_path().parent_path().parent_path().parent_path() / "nfs2se" / "game";
            const std::filesystem::path model = nfs2se / "GAMEDATA" / "CARMODEL" / "PC" / upper(carName);
            if (std::filesystem::exists(model.string() + ".QFS"))
            {
                const std::string donorName = std::getenv("L4S_NFS2_DONOR") ? upper(std::getenv("L4S_NFS2_DONOR")) : "FF50";
                const std::filesystem::path donor = nfs4Cars / (std::filesystem::exists(nfs4Cars / upper(carName) / "CAR.VIV") ? upper(carName) : donorName);
                setNfs2CarDonor(donor.string());
                carDir = model.string();
                carDirForSound = donor.string();
                std::fprintf(stderr, "NFS II SE car %s, physics and sound of %s\n", upper(carName).c_str(), donor.filename().string().c_str());
            }
        }
        float carPos[3];   // the camera start is 3 units above the road: put the car on the road (its origin is about 0.65 above the ground)
        for (int i = 0; i < 3; ++i)
            carPos[i] = scene.startPosition[i] + scene.startUp[i] * (-3.f + 0.65f);
        if (!addNfs3Car(scene, carDir, carPos, scene.startForward, scene.startUp, error))
            std::fprintf(stderr, "car load failed (%s): %s\n", carName.c_str(), error.c_str());
        raceSeed = std::getenv("L4S_RACE_SEED") ? int32_t(std::atoi(std::getenv("L4S_RACE_SEED")))   // the game's race seed is the system time; 1233 = the snapshot race
                                                : int32_t(std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now().time_since_epoch()).count() & 0x7fffffff);
        static const char* const oppModels[] = {"diab", "f355", "cout", "amd7", "jxk8", "merc", "sl60", "elni", "peln", "scig"};
        for (int i = 0; i < opponents; ++i)   // stand-in opponents (cars of the original's list; the player's model is skipped)
        {
            static const char* const oppModels4[] = {"CCOR", "FF50", "JXKR", "LDIA", "MCLK", "BMW5", "ELNI", "FM50", "BZ3R", "CCAM"};   // NFS4 race cars
            std::string m = nfs4Car ? oppModels4[i % 10] : oppModels[i % 10];
            if (m == carName || m == upper(carName)) m = nfs4Car ? oppModels4[(i + 3) % 10] : oppModels[(i + 3) % 10];
            if (!addNfs3Car(scene, nfs4Car ? (nfs4Cars / m).string() : trackDir + "/../../carmodel/" + m, carPos, scene.startForward, scene.startUp, error))
                std::fprintf(stderr, "opponent load failed (%s): %s\n", m.c_str(), error.c_str());
        }
        const std::string folder = std::filesystem::path(trackDir).filename().string();
        const int trackNo = folder.size() > 3 ? int(std::strtol(folder.c_str() + 3, nullptr, 16)) : 0;
        if (traffic && nfs4 && nfs4Car && opponents < 7 && !SDL_getenv("L4S_STANDIN"))
        {   // NFS4: the free places of the 8 fill with traffic models of the track's list
            for (const auto& m : physics::Nfs4AiRace::trafficModels(trackDir, raceSeed, 1 + opponents, 7 - opponents))
            {
                if (addNfs3Car(scene, (nfs4Cars / "TRAFFIC" / m.folder).string(), carPos, scene.startForward, scene.startUp, error)) { ++trafficCars; nfs4TrafficIds.push_back(m.id); }
                else std::fprintf(stderr, "traffic load failed (%s): %s\n", m.folder.c_str(), error.c_str());
            }
        }
        else if (traffic && opponents > 0 && opponents < 7 && !SDL_getenv("L4S_STANDIN") && trackNo >= 0 && trackNo < 11)
        {   // the traffic cars of the track's list: the least used ones from a start of the shuffle table
            const std::vector<uint8_t>& list = physics::originalData().trafficModels[trackNo];
            const int want = 7 - opponents;
            const std::vector<int> picks = physics::pickLeastUsed(raceSeed, 1 + opponents, want, int(list.size()));
            for (int k = 0; k < want && !list.empty(); ++k)
            {
                char name[32];
                std::snprintf(name, sizeof(name), "traffic/%04d", int(list[size_t(picks[size_t(k)])]) - 50);
                if (addNfs3Car(scene, trackDir + "/../../carmodel/" + name, carPos, scene.startForward, scene.startUp, error)) ++trafficCars;
                else std::fprintf(stderr, "traffic load failed (%s): %s\n", name, error.c_str());
            }
        }
        if (const char* pol = SDL_getenv("L4S_POLICE"); pol && nfs4 && nfs4Car && !SDL_getenv("L4S_STANDIN"))
        {   // L4S_POLICE=<n>: n police cars (the pursuit models of the traffic folder), driven by the ported police task
            static const char* const policeModels[] = {"CAPRICE", "SEDAN", "SUV", "HATCHBK"};
            const int want = std::max(0, std::min(std::atoi(pol), 8));
            for (int k = 0; k < want; ++k)
            {
                const std::string m = policeModels[k % 4];
                if (addNfs3Car(scene, (nfs4Cars / "TRAFFIC" / "PURSUIT" / m).string(), carPos, scene.startForward, scene.startUp, error)) ++policeCars;
                else std::fprintf(stderr, "police load failed (%s): %s\n", m.c_str(), error.c_str());
            }
            if (policeCars > 0)
            {   // the roadblock props: 6 barriers (hay bales on Hometown and Country, track ids 10 / 14; else medians) and 12 flares
                std::string tn = std::filesystem::path(trackDir).filename().string();
                for (char& ch : tn) ch = char(std::tolower((unsigned char)ch));
                const std::string barrier = tn == "hometown" || tn == "country" ? "haybale" : "median";
                if (!addNfs4Props(scene, (nfs4Cars.parent_path() / "GAMEART").string(), barrier, 6, 12, error))
                    std::fprintf(stderr, "roadblock props: %s\n", error.c_str());
            }
        }
    }
    if (const char* sheet = SDL_getenv("L4S_DUMP_TEXSHEET"))   // contact sheet of all texture layers (debug)
    {
        const int cols = 16, rows = int((scene.texLayers + cols - 1) / cols);
        const int sw = cols * int(scene.texWidth), sh = rows * int(scene.texHeight);
        std::vector<uint8_t> img(size_t(sw) * sh * 4, 40);
        for (uint32_t l = 0; l < scene.texLayers; ++l)
            for (uint32_t y = 0; y < scene.texHeight; ++y)
                std::memcpy(&img[((size_t(l / cols) * scene.texHeight + y) * sw + size_t(l % cols) * scene.texWidth) * 4],
                            &scene.texels[(size_t(l) * scene.texHeight + y) * scene.texWidth * 4], size_t(scene.texWidth) * 4);
        SDL_Surface* s = SDL_CreateSurfaceFrom(sw, sh, SDL_PIXELFORMAT_RGBA32, img.data(), sw * 4);
        SDL_SavePNG(s, sheet);
        SDL_DestroySurface(s);
    }
    if (const char* dump = SDL_getenv("L4S_DUMP_UV"))   // debug: one line per vertex "layer flags x y z u v" (compare two runs)
        if (FILE* f = std::fopen(dump, "w"))
        {
            for (const Vertex& v : scene.vertices)
                std::fprintf(f, "%u %u %.2f %.2f %.2f %.3f %.3f %.2f %.2f %.2f %.2f\n", v.layer & 0xffffu, v.layer >> 16, double(v.pos[0]), double(v.pos[1]), double(v.pos[2]), double(v.uv[0]), double(v.uv[1]), double(v.shade[0]), double(v.shade[1]), double(v.shade[2]), double(v.shade[3]));
            std::fclose(f);
        }
    if (const char* find = SDL_getenv("L4S_FIND_LAYER"))   // debug: list triangles that use a texture layer
    {
        const uint32_t want = uint32_t(std::atoi(find));
        int shown = 0;
        for (size_t i = 0; i + 2 < scene.vertices.size() && shown < 12; i += 3)
            if ((scene.vertices[i].layer & 0xffffu) == want)
            {
                const Vertex& v = scene.vertices[i];
                SDL_Log("layer %u tri %zu at %.1f %.1f %.1f uv %.3f,%.3f %.3f,%.3f %.3f,%.3f", want, i / 3, double(v.pos[0]), double(v.pos[1]), double(v.pos[2]),
                        double(v.uv[0]), double(v.uv[1]), double(scene.vertices[i + 1].uv[0]), double(scene.vertices[i + 1].uv[1]), double(scene.vertices[i + 2].uv[0]), double(scene.vertices[i + 2].uv[1]));
                ++shown;
            }
    }
    SDL_Log("start pos %.2f %.2f %.2f forward %.3f %.3f %.3f up %.3f %.3f %.3f", double(scene.startPosition[0]), double(scene.startPosition[1]), double(scene.startPosition[2]), double(scene.startForward[0]),
            double(scene.startForward[1]), double(scene.startForward[2]), double(scene.startUp[0]), double(scene.startUp[1]), double(scene.startUp[2]));
    if (!havePos)
    {
        pos = glm::vec3(scene.startPosition[0], scene.startPosition[1], scene.startPosition[2]);
        if (carName != "none")   // chase camera behind the car
            pos += -glm::normalize(glm::vec3(scene.startForward[0], scene.startForward[1], scene.startForward[2])) * 6.5f + glm::vec3(scene.startUp[0], scene.startUp[1], scene.startUp[2]) * (-3.f + 1.8f);   // the start point is 3 above the road: the camera is 1.8 above it
    }
    if (!haveYaw) yaw = std::atan2(scene.startForward[0], scene.startForward[2]);
    if (!havePitch) pitch = -0.1f;

    if (!SDL_Init(SDL_INIT_VIDEO | SDL_INIT_GAMEPAD))
    {
        std::fprintf(stderr, "SDL_Init: %s\n", SDL_GetError());
        return 1;
    }
    std::unique_ptr<Backend> backend = createBackend(backendName);
    if (!backend)
    {
        std::fprintf(stderr, "unknown or unavailable backend '%s'\n", backendName.c_str());
        return 1;
    }
    SoundEngine sound;
    if (!SDL_getenv("L4S_NO_SOUND")) sound.init();
    SkidMarks skids;
    skids.reserve(scene);
    Particles particles;   // dust, gravel, spray and tyre smoke like the original (L4S_PARTICLES=0: off, 1: half)
    if (const char* pd = SDL_getenv("L4S_PARTICLES")) particles.detail = std::atoi(pd) == 0 ? 2 : std::atoi(pd) == 1 ? 1 : 0;
    if (nfs4 && !particles.setNfs4Types(trackDir)) std::fprintf(stderr, "particles: no nfs4.exe above %s: NFS III particle types\n", trackDir.c_str());
    particles.reserve(scene);
    SDL_Window* window = SDL_CreateWindow("lib4speed", width, height, SDL_WINDOW_RESIZABLE | windowFlagsFor(backendName));
    if (!window || !backend->init(window, error) || !backend->uploadScene(scene, error))
    {
        std::fprintf(stderr, "backend init failed: %s\n", error.empty() ? SDL_GetError() : error.c_str());
        return 1;
    }
    backend->resize(width, height);

    // paint colour of the first car: --paint <n>, key C = next paint
    const auto applyPaint = [&]() {
        if (scene.cars.empty() || scene.cars[0].paints.empty())
            return;
        const CarInstance& car = scene.cars[0];
        const auto& pc = car.paints[size_t(paintIndex) % car.paints.size()];
        backend->setPaint(car.bodyModel, pc.data());
        for (int w = 0; w < car.wheels; ++w)
            backend->setPaint(car.wheelModel[w], pc.data());
    };
    applyPaint();
    FrameParams frame;
    frame.vertexShade = shadeOn;
    if (fovDeg > 0) frame.fovY = fovDeg * 3.14159265f / 180.f;   // vertical field of view
    float speed = 60.f;
    bool running = true, looking = false;
    int shotsTaken = 0, frames = 0;
    // driving model: the car drives on the virtual road with the data of its carp.txt (W/UP gas, S/DOWN brake and reverse, A/D or LEFT/RIGHT steer, SPACE handbrake, E/Q gear up/down, R back to the road, BACKSPACE restart, TAB free camera)
    Road road;
    Ground ground;
    TrackQuads trackQuads;
    std::vector<std::unique_ptr<Nfs3Vehicle>> opps;   // the opponents' physics (scene.cars[1 + i])
    std::vector<int> oppSoundBank;       // per opponent: SoundEngine::loadOpponentBank (-1: none)
    std::vector<float> oppRedline;
    std::vector<bool> oppPolice;
    physics::AiWorld aiWorld;            // the ported AI of the original drives the opponents (L4S_STANDIN=1: the old stand-in autopilot)
    bool useAi = false;
    constexpr float kNfs4Countdown = 3.f;   // s before the start (NFS4 races)
    physics::Nfs4AiRace nfs4Ai;          // NFS4 tracks: the ported NFS4 AI (brain, motion)
    Nfs3Vehicle::HitEffect playerHit{};   // NFS4: the own car's strongest hit of the frame (impact sound)
    std::vector<physics::OriginalData::TyreSound> nfs4Surfaces;   // NFS4: the surface records of nfs4.exe (3 x 24)
    Nfs4Vroad nfs4Vroad;                 // NFS4 tracks: the virtual road the cars follow their slices on (covered road, wall kinds of hits)
    int nfs4Track = -1;                  // the game's track number (bridge rumble, no road bumps on Empire)
    bool useNfs4Ai = false;
    std::vector<float> oppWheelSpin;
    std::vector<int> progLast;           // race progress in road points: [0] the player, [1 + i] opponent i (unwrapped index)
    std::vector<double> progTotal;
    Nfs3Vehicle vehicle;   // the ported NFS III physics (the old bicycle model stays in vehicle.h for reference)
    bool driveMode = false, freeCam = false;
    // camera views of the original (measured at a standstill: mode ids poked into, camera pose against the car): offsets in the car frame, forward / up / right (m), pitch (deg).
    // order of C: Heli (default chase), In Car, Bumper, Roof, High, Low; chase views keep the lag of the heading, In Car and Bumper are rigid
    struct CamView { const char* name; float fwd, up, right, pitch; bool chase; bool hideCar; bool dash; };
    static const CamView camViews[6] = {
        {"heli",   -6.16f, 1.72f, 0.f, -1.3f, true,  false, false},
        {"in car", -1.00f, 0.61f, 0.40f, -0.5f, false, true, true},
        {"bumper",  1.20f, 0.58f, 0.f,  0.0f, false, true, false},
        {"roof",   -4.81f, 1.19f, 0.f, -3.1f, true,  false, false},
        {"high",   -5.96f, 2.04f, 0.f, -4.5f, true,  false, false},
        {"low",    -1.00f, 0.61f, 0.40f, -0.5f, false, true, true}};   // mode 6 measured like In Car (differences not found at a standstill)
    int camMode = getenv("L4S_CAM") ? std::atoi(getenv("L4S_CAM")) % 6 : 0;   // L4S_CAM=<n>: start camera view (tests)
    bool carHidden = false;
    PadInput padInput;
    // minimal lap counting on the virtual road: a lap is a wrap of the road index (loop tracks); the race clock starts with the first throttle
    int lapNumber = 1, lastRoadIndex = -1, maxLaps = std::getenv("L4S_LAPS") ? std::atoi(std::getenv("L4S_LAPS")) : 3;
    float lapStart = 0.f, bestLap = -1.f, lastLapTime = -1.f, raceClock = 0.f;
    bool raceRunning = false;
    const auto hudSkins = createHudSkins();
    Dashboard dashboard;
    if (carName != "none")   // the cockpit of the in car view (the car loader unpacks dash.qfs next to car.fce)
    {
        for (const std::string& d : {trackDir + "/../../../../exports/cars/" + carName + "/dash.qfs", trackDir + "/../../carmodel/" + carName + "/dash.qfs"})
            if (std::filesystem::exists(d) && dashboard.load(*backend, d)) break;
    }
    size_t hudSkin = 0;
    bool hudOn = true;
    bool overlayOn = SDL_getenv("L4S_OVERLAY") != nullptr;   // F1: all information of the engine on the screen
    VehicleInput lastInput;
    bool hornHeld = false;   // the driver's horn this frame
    float fpsSmooth = 60.f;
    glm::vec3 camDir(0, 0, 1);
    if (!noDrive && !scene.road.empty() && !scene.cars.empty() && !scene.cars[0].specPath.empty())
    {
        std::vector<RoadPoint> pts;
        for (const RoadPointData& d : scene.road)
        {
            RoadPoint rp;
            rp.position = glm::vec3(d.position[0], d.position[1], d.position[2]);
            rp.forward = glm::normalize(glm::vec3(d.forward[0], d.forward[1], d.forward[2]));
            rp.up = glm::normalize(glm::vec3(d.up[0], d.up[1], d.up[2]));
            rp.distLeft = d.distLeft; rp.distRight = d.distRight;
            pts.push_back(rp);
        }
        road.set(std::move(pts));
        CarSpec spec;
        std::string specError;
        if (loadCarSpec(scene.cars[0].specPath, spec, specError))
        {
            ground.build(scene.groundTriangles, scene.groundNormals, scene.groundSurface, scene.groundOrigins);
            ground.setRoadKinds(scene.groundRoadKind);
            if (nfs4) { nfs4Vroad.load(trackDir); nfs4Track = Nfs4Vroad::trackNumber(std::filesystem::path(trackDir).filename().string()); }
            if (nfs4)
            {   // the surface records (weather set * 864 + road kind * 36, the NFS III fields)
                Nfs4Exe exe;
                if (const uint8_t* t = exe.load(trackDir) ? exe.at(0x5bfe00, 3 * 24 * 0x24) : nullptr)
                {
                    nfs4Surfaces.resize(3 * 24);
                    for (size_t i = 0; i < nfs4Surfaces.size(); ++i)
                    {
                        const uint8_t* e = t + i * 0x24;
                        auto& o = nfs4Surfaces[i];
                        std::memcpy(&o.slideMin, e, 4); std::memcpy(&o.speedMin, e + 4, 4); std::memcpy(&o.speedRange, e + 8, 4);
                        std::memcpy(&o.rolling, e + 0xc, 4); std::memcpy(&o.marks, e + 0x10, 4);
                        o.skidSound = e[0x1c]; o.rollSound = e[0x20];
                    }
                }
            }
            soundRedline = float(spec.redlineRpm);
            soundIdle = float(spec.minRpm);
            if (sound.active() || SDL_getenv("L4S_SOUND_DUMP"))
                if (!sound.loadNfs4Car(carDirForSound)) sound.loadCar(carDirForSound);   // NFS4: careng.bnk + tables in CAR.VIV
            vehicle.setManualGearbox(manual || getenv("L4S_MANUAL") != nullptr);
            vehicle.init(spec, &road, road.point(0).position, road.point(0).forward, &ground);
            if (nfs4 && !nfs4Vroad.empty()) vehicle.setNfs4Vroad(&nfs4Vroad);
            if (!nfs4Surfaces.empty()) vehicle.setNfs4Surfaces(nfs4Surfaces.data());
            if (nfs4 && !SDL_getenv("L4S_NO_DAMAGE")) vehicle.enableNfs4Damage(false);   // L4S_NO_DAMAGE: the damage option off (1); the engine position (car record 0x3b9) is not known yet: front
            trackQuads.set(scene.trackQuads, scene.trackSlices);
            trackQuads.setObjects(scene.trackObjects);
            vehicle.setTrackQuads(&trackQuads);
            std::vector<Nfs3Vehicle*> earlier{&vehicle};
            if ((opponents > 0 || (nfs4 && trafficCars + policeCars > 0)) && !SDL_getenv("L4S_STANDIN"))
            {
                std::string aiError;
                const std::string folder = std::filesystem::path(trackDir).filename().string();
                const int trackNumber = folder.size() > 3 ? int(std::strtol(folder.c_str() + 3, nullptr, 16)) : 0;
                if (nfs4)
                {
                    useNfs4Ai = nfs4Ai.init(trackDir, false, 1, aiError);
                    if (useNfs4Ai && (sound.active() || SDL_getenv("L4S_SOUND_DUMP")))
                    {   // the police siren bank: <game>/DATA/AUDIO/SFX/SIREN.BNK (names in any case)
                        std::filesystem::path at = std::filesystem::path(trackDir).parent_path().parent_path();
                        for (const char* part : {"audio", "sfx", "siren.bnk"})
                        {
                            std::filesystem::path found;
                            std::error_code ec;
                            for (const auto& e : std::filesystem::directory_iterator(at, ec))
                            {
                                std::string n = e.path().filename().string();
                                for (char& ch : n) ch = char(std::tolower((unsigned char)ch));
                                if (n == part) { found = e.path(); break; }
                            }
                            at = found;
                            if (at.empty()) break;
                        }
                        if (!at.empty()) sound.loadSiren(at.string());
                    }
                    if (useNfs4Ai) { nfs4Ai.setLaps(maxLaps); nfs4Ai.setConditions(false, weather != 0); nfs4Ai.addCar(&vehicle, spec, false, 0); }
                }
                else useAi = aiWorld.init(trackDir, trackNumber, false, aiError);
                if (!useAi && !useNfs4Ai) std::fprintf(stderr, "AI not available (%s): stand-in opponents\n", aiError.c_str());
                else { aiWorld.addCar(&vehicle, spec, false, 0); aiWorld.setLaps(maxLaps); }
            }
            for (size_t i = 1; i < scene.cars.size(); ++i)   // the opponents on a grid ahead of the player, two abreast
            {
                CarSpec os; std::string oe;
                if (scene.cars[i].specPath.empty() || !loadCarSpec(scene.cars[i].specPath, os, oe)) continue;
                auto ov = std::make_unique<Nfs3Vehicle>();
                const int row = int((i - 1) / 2) + 1, n = int(road.size());
                const int idx = std::min(2 * row, n - 1);   // ahead of the player, who starts at the back of the grid
                const RoadPoint& rp = road.point(size_t(idx));
                const glm::vec3 lft = glm::normalize(glm::cross(rp.up, rp.forward));
                ov->init(os, &road, rp.position + lft * (((i - 1) % 2) ? -2.8f : 2.8f), rp.forward, &ground);
                if (nfs4 && !nfs4Vroad.empty()) ov->setNfs4Vroad(&nfs4Vroad);
                if (!nfs4Surfaces.empty()) ov->setNfs4Surfaces(nfs4Surfaces.data());
                ov->setTrackQuads(&trackQuads);
                ov->setWeather(getenv("L4S_WEATHER") ? std::atoi(getenv("L4S_WEATHER")) : weather < 0 ? trackWeatherType(trackDir) : weather);
                ov->setEarlierCars(earlier);
                earlier.push_back(ov.get());
                if (useNfs4Ai)
                {
                    const int p = int(i) - (int(scene.cars.size()) - policeCars);   // index among the police cars (the last ones)
                    const int t = int(i) - (int(scene.cars.size()) - policeCars - trafficCars);   // index among the traffic cars
                    if (p >= 0) nfs4Ai.addCar(ov.get(), os, true, int(i), 500, true);   // model id 500: not measured (the 6c5 bit 1 rule: < 500)
                    else nfs4Ai.addCar(ov.get(), os, true, int(i), t >= 0 && size_t(t) < nfs4TrafficIds.size() ? nfs4TrafficIds[size_t(t)] : 0);
                }
                if (useAi)
                {
                    static const std::vector<int> drivers = [raceSeed] {   // the game's pick from its race seed (L4S_RACE_SEED=1233 gives 5 1 4 6 0 3 2)
                        const int32_t seed = raceSeed;
                        std::vector<int> d = physics::pickDrivers(seed, 1, 7);
                        if (std::getenv("L4S_AI_TRACE")) { std::printf("race seed %d drivers", seed); for (int v : d) std::printf(" %d", v); std::printf("\n"); }
                        return d;
                    }();
                    const bool isTraffic = int(i) > int(scene.cars.size()) - 1 - trafficCars;
                    aiWorld.addCar(ov.get(), os, true, drivers[size_t(i - 1) % drivers.size()], isTraffic);
                }
                opps.push_back(std::move(ov));
                oppWheelSpin.push_back(0.f);
                // NFS4: the car's engine as an opponent (ocareng.bnk), its redline for the pitch and whether it is a police car
                oppSoundBank.push_back(nfs4 && (sound.active() || SDL_getenv("L4S_SOUND_DUMP")) ? sound.loadOpponentBank(scene.cars[i].sourceDir) : -1);
                oppRedline.push_back(float(os.redlineRpm));
                oppPolice.push_back(int(i) >= int(scene.cars.size()) - policeCars);
                const CarInstance& oc = scene.cars[i];
                if (!oc.paints.empty()) { backend->setPaint(oc.bodyModel, oc.paints[i % oc.paints.size()].data()); for (int w = 0; w < oc.wheels; ++w) backend->setPaint(oc.wheelModel[w], oc.paints[i % oc.paints.size()].data()); }
                for (uint32_t r : oc.headGlowRanges) backend->setRangeEnabled(r, false);
                for (uint32_t r : oc.tailGlowRanges) backend->setRangeEnabled(r, false);
                for (const auto& lamp : oc.sirenLamps) backend->setRangeEnabled(lamp.range, false);
            }
            if (useAi) aiWorld.placeOnGrid();   // the start grid of the original: every third slice, alternating columns
            if (useNfs4Ai) nfs4Ai.placeOnGrid();
            driveMode = true;
            camDir = road.point(0).forward;
            vehicle.setWeather(getenv("L4S_WEATHER") ? std::atoi(getenv("L4S_WEATHER")) : weather < 0 ? trackWeatherType(trackDir) : weather);
            if (const char* laps = getenv("L4S_LAPS")) vehicle.setRaceLaps(std::atoi(laps));   // the race ends: the car brakes to a stop (default: no end)
            if (driveTest) { runDriveTest(spec); return 0; }
            if (const char* gd = getenv("L4S_GROUND_DUMP")) { float gx = 0, gz = 0, gr = 8; std::sscanf(gd, "%f,%f,%f", &gx, &gz, &gr); ground.dumpNear(gx, gz, gr); return 0; }
            if (!lockstepDump.empty()) { vehicle.lockstep(lockstepDump, 0, 100000); return 0; }
            if (!replayInput.empty()) { runParityReplay(vehicle, replayInput, replayStart, traceOut, replayTicks); return 0; }
            SDL_Log("driving model: %s mass %.0f kg, %d gears, redline %.0f rpm, top speed %.1f m/s, loop %d, ground %zu triangles", scene.cars[0].name.c_str(), spec.mass, spec.gearCount, spec.redlineRpm, spec.maxSpeed, int(road.loop()), ground.triangleCount());
        }
        else
            SDL_Log("no driving model: %s", specError.c_str());
    }
    struct ScriptKey { SDL_Scancode key; float from, to; };
    std::vector<ScriptKey> script;
    if (const char* sc = SDL_getenv("L4S_DRIVE_SCRIPT"))
    {
        std::string text(sc);
        size_t pos0 = 0;
        while (pos0 < text.size())
        {
            size_t end = text.find(',', pos0);
            if (end == std::string::npos) end = text.size();
            const std::string item = text.substr(pos0, end - pos0);
            const size_t colon = item.find(':'), dash = item.find('-', colon == std::string::npos ? 0 : colon);
            if (colon != std::string::npos && dash != std::string::npos)
            {
                const std::string k = item.substr(0, colon);
                SDL_Scancode code = SDL_SCANCODE_UNKNOWN;
                if (k == "UP") code = SDL_SCANCODE_UP; else if (k == "DOWN") code = SDL_SCANCODE_DOWN; else if (k == "LEFT") code = SDL_SCANCODE_LEFT;
                else if (k == "RIGHT") code = SDL_SCANCODE_RIGHT; else if (k == "SPACE") code = SDL_SCANCODE_SPACE;
                else if (k.size() == 1 && k[0] >= 'A' && k[0] <= 'Z') code = SDL_Scancode(SDL_SCANCODE_A + (k[0] - 'A'));   // a letter key, e.g. N (horn)
                script.push_back({code, float(std::atof(item.c_str() + colon + 1)), float(std::atof(item.c_str() + dash + 1))});
            }
            pos0 = end + 1;
        }
    }
    float virtualTime = 0.f;
    bool shotRequested = false;
    int shotFrame = 0;
    float lampAngle = 0.f;
    if (!lightsOn) lampAngle = (getenv("L4S_LAMP_CLOSED_DEG") ? float(std::atof(getenv("L4S_LAMP_CLOSED_DEG"))) : -85.f) * 3.14159265f / 180.f;
    float carSpeed = 0.f, steer = 0.f, wheelSpin[4] = {0, 0, 0, 0};   // wheel demo: UP/DOWN change the speed, LEFT/RIGHT steer the front wheels
    if (const char* e = SDL_getenv("L4S_CAR_SPEED")) carSpeed = float(std::atof(e));
    if (const char* e = SDL_getenv("L4S_CAR_STEER")) steer = float(std::atof(e)) * 3.14159265f / 180.f;
    Uint64 last = SDL_GetTicks();
    const Uint64 benchStart = SDL_GetTicks();
    while (running)
    {
        SDL_Event e;
        bool gearUpPressed = false, gearDownPressed = false, resetPressed = false;
        while (SDL_PollEvent(&e))
        {
            switch (e.type)
            {
            case SDL_EVENT_QUIT: running = false; break;
            case SDL_EVENT_WINDOW_PIXEL_SIZE_CHANGED: backend->resize(e.window.data1, e.window.data2); break;
            case SDL_EVENT_MOUSE_BUTTON_DOWN:
                if (e.button.button == SDL_BUTTON_RIGHT) { looking = true; SDL_SetWindowRelativeMouseMode(window, true); }
                break;
            case SDL_EVENT_MOUSE_BUTTON_UP:
                if (e.button.button == SDL_BUTTON_RIGHT) { looking = false; SDL_SetWindowRelativeMouseMode(window, false); }
                break;
            case SDL_EVENT_MOUSE_MOTION:
                if (looking)
                {
                    yaw -= e.motion.xrel * 0.003f;
                    pitch = glm::clamp(pitch - e.motion.yrel * 0.003f, -1.55f, 1.55f);
                }
                break;
            case SDL_EVENT_MOUSE_WHEEL: speed = glm::clamp(speed * (e.wheel.y > 0 ? 1.25f : 0.8f), 2.f, 2000.f); break;
            case SDL_EVENT_KEY_DOWN:
                if (e.key.repeat) break;
                switch (e.key.key)
                {
                case SDLK_ESCAPE: running = false; break;
                case SDLK_F1: overlayOn = !overlayOn; break;
                case SDLK_H: hudOn = !hudOn; break;
                case SDLK_J: hudSkin = (hudSkin + 1) % hudSkins.size(); break;
                case SDLK_F2: frame.textured = !frame.textured; break;
                case SDLK_F3: frame.vertexShade = !frame.vertexShade; break;
                case SDLK_F4: frame.wireframe = !frame.wireframe; break;
                case SDLK_P: ++paintIndex; applyPaint(); break;
                case SDLK_C: if (driveMode) camMode = (camMode + 1) % 6; break;   // like the original's C: next camera view
                case SDLK_L: lightsOn = !lightsOn; break;
                case SDLK_R: resetPressed = true; break;
                case SDLK_BACKSPACE: if (driveMode) vehicle.respawn(); break;
                case SDLK_E: gearUpPressed = true; break;
                case SDLK_Q: gearDownPressed = true; break;
                case SDLK_TAB: if (driveMode) freeCam = !freeCam; break;
                case SDLK_M: sound.setMuted(!sound.muted()); break;
                case SDLK_F6: vehicle.setAirModel(vehicle.airModel() == Nfs3Vehicle::AirModel::Original ? Nfs3Vehicle::AirModel::Realistic : Nfs3Vehicle::AirModel::Original); break;
                case SDLK_F9: backend->captureNextFrame(); shotsTaken = -1; break;
                case SDLK_PLUS: case SDLK_KP_PLUS: frame.cullDistance *= 1.25f; frame.farZ = frame.cullDistance + 500.f; break;
                case SDLK_MINUS: case SDLK_KP_MINUS: frame.cullDistance = std::fmax(100.f, frame.cullDistance * 0.8f); frame.farZ = frame.cullDistance + 500.f; break;
                default: break;
                }
                break;
            default: break;
            }
        }
        const Uint64 now = SDL_GetTicks();
        float dt = float(now - last) * 0.001f;
        last = now;
        if (shotAt > 0.f) dt = 1.f / 60.f;   // reproducible steps
        virtualTime += dt;

        glm::vec3 forward(std::sin(yaw) * std::cos(pitch), std::sin(pitch), std::cos(yaw) * std::cos(pitch));
        const glm::vec3 right = glm::normalize(glm::cross(forward, glm::vec3(0, 1, 0)));
        const bool* realKeys = SDL_GetKeyboardState(nullptr);
        static bool keyCopy[SDL_SCANCODE_COUNT];
        std::memcpy(keyCopy, realKeys, sizeof(keyCopy));
        for (const ScriptKey& sk : script)
            if (virtualTime >= sk.from && virtualTime < sk.to && sk.key != SDL_SCANCODE_UNKNOWN) keyCopy[sk.key] = true;
        const bool* keys = keyCopy;
        const float v = speed * dt * (keys[SDL_SCANCODE_LSHIFT] ? 4.f : 1.f);
        if (!driveMode || freeCam)
        {
            if (keys[SDL_SCANCODE_W]) pos += forward * v;
            if (keys[SDL_SCANCODE_S]) pos -= forward * v;
            if (keys[SDL_SCANCODE_D]) pos += right * v;
            if (keys[SDL_SCANCODE_A]) pos -= right * v;
            if (keys[SDL_SCANCODE_E]) pos.y += v;
            if (keys[SDL_SCANCODE_Q]) pos.y -= v;
        }

        if (!scene.cars.empty())
        {
            const CarInstance& car = scene.cars[0];
            glm::mat4 placement = glm::make_mat4(car.placement);
            if (driveMode)
            {
                VehicleInput in;
                in.throttle = (keys[SDL_SCANCODE_W] || keys[SDL_SCANCODE_UP]) ? 1.f : 0.f;
                in.brake = (keys[SDL_SCANCODE_S] || keys[SDL_SCANCODE_DOWN]) ? 1.f : 0.f;
                in.steer = ((keys[SDL_SCANCODE_A] || keys[SDL_SCANCODE_LEFT]) ? 1.f : 0.f) - ((keys[SDL_SCANCODE_D] || keys[SDL_SCANCODE_RIGHT]) ? 1.f : 0.f);
                in.handbrake = keys[SDL_SCANCODE_SPACE] ? 1.f : 0.f;
                hornHeld = keys[SDL_SCANCODE_N];   // N (gamepad X): the horn
                in.gearUp = gearUpPressed; in.gearDown = gearDownPressed; in.reset = resetPressed;
                padInput.update();
                if (padInput.pad)
                {
                    const float st = PadInput::axis(padInput.pad, SDL_GAMEPAD_AXIS_LEFTX, 0.08f);
                    if (st != 0.f && in.steer == 0.f) in.steer = -st;    // stick right = steer right (+steer is left); keys win
                    const float gas = PadInput::axis(padInput.pad, SDL_GAMEPAD_AXIS_RIGHT_TRIGGER, 0.05f), brk = PadInput::axis(padInput.pad, SDL_GAMEPAD_AXIS_LEFT_TRIGGER, 0.05f);
                    if (gas > in.throttle) in.throttle = gas;            // the larger of keyboard and pad
                    if (brk > in.brake) in.brake = brk;
                    if (SDL_GetGamepadButton(padInput.pad, SDL_GAMEPAD_BUTTON_SOUTH)) in.handbrake = 1.f;
                    if (SDL_GetGamepadButton(padInput.pad, SDL_GAMEPAD_BUTTON_WEST)) hornHeld = true;
                    static bool yWas = false;
                    const bool y = SDL_GetGamepadButton(padInput.pad, SDL_GAMEPAD_BUTTON_NORTH);
                    if (y && !yWas) in.reset = true;
                    yWas = y;
                    static bool upWas = false, downWas = false;
                    const bool up = SDL_GetGamepadButton(padInput.pad, SDL_GAMEPAD_BUTTON_RIGHT_SHOULDER), down = SDL_GetGamepadButton(padInput.pad, SDL_GAMEPAD_BUTTON_LEFT_SHOULDER);
                    if (up && !upWas) in.gearUp = true;
                    if (down && !downWas) in.gearDown = true;
                    upWas = up; downWas = down;
                }
                if (autopilot)
                {
                    const float vNow = vehicle.speed();
                    const VehicleInput ap = autopilotInput(vehicle, road, 1.f);
                    in.steer = ap.steer; in.throttle = ap.throttle; in.brake = ap.brake;
                    static float stuck = 0.f;
                    stuck = std::fabs(vNow) < 2.f ? stuck + dt : 0.f;
                    if (stuck > 2.5f) { vehicle.respawn(); stuck = 0.f; }
                }
                if (useNfs4Ai && virtualTime < kNfs4Countdown) { in.throttle = 0.f; in.brake = 0.f; in.handbrake = 1.f; }   // held until the green light
                if (useNfs4Ai && (nfs4Ai.heldByPolice(0) || nfs4Ai.arrested(0)))
                {   // pulled over by the police (states 5/6): no controls, the car brakes to a stop until the bust is over
                    in.throttle = 0.f; in.steer = 0.f; in.handbrake = 1.f;
                    in.brake = vehicle.speed() > 1.f ? 1.f : 0.f;   // braking at a standstill would select reverse
                    static bool told = false;
                    if (!told) { std::printf("t %5.1f s  pulled over by the police\n", double(virtualTime)); told = true; }
                }
                lastInput = in;
                vehicle.step(dt, in);
                if (!script.empty() || autopilot)
                {
                    static float nextPrint = 0.f;
                    if (virtualTime >= nextPrint)
                    {
                        nextPrint = virtualTime + 2.f;
                        std::printf("t %5.1f s  %6.1f km/h  gear %d  %5.0f rpm  road %4d  lateral %+5.1f m (walls %.0f/%.0f)  height %.1f (road %.1f)\n", double(virtualTime), double(vehicle.speedKmh()), vehicle.gear(), double(vehicle.rpm()),
                                    vehicle.roadSample().index, double(vehicle.roadSample().lateral), double(vehicle.roadSample().distLeft), double(vehicle.roadSample().distRight), double(vehicle.position().y), double(vehicle.roadSample().centre.y));
                        if (SDL_getenv("L4S_VDEBUG")) std::printf("   %s | in thr %.1f brk %.1f steer %+.2f\n", vehicle.debug().c_str(), double(in.throttle), double(in.brake), double(in.steer));
                        std::fflush(stdout);
                    }
                }
                placement = vehicle.matrix();
                { const glm::mat4 zero = glm::scale(glm::mat4(1.f), glm::vec3(0.f)); backend->setModelMatrix(car.bodyModel, glm::value_ptr(carHidden ? zero : placement)); }
                for (const KnockObject& o : scene.knockObjects)   // standing, falling or lying
                {
                    glm::mat4 m(1.f);
                    for (const auto& k : vehicle.knocks())
                        if (k.id == o.id)
                            m = knockAnimation.matrix(k.variant, k.heading, o.orient, (vehicle.ticks() - k.tick) * 2, glm::vec3(o.pivot[0], o.pivot[1], o.pivot[2]));
                    if (const char* dbg = getenv("L4S_KNOCK_SHOW"))   // debug: "variant,heading,time" for every object
                    {
                        int v = 2, h = 0, t = 0;
                        if (std::sscanf(dbg, "%d,%d,%d", &v, &h, &t) == 3)
                            m = knockAnimation.matrix(v, h, o.orient, t, glm::vec3(o.pivot[0], o.pivot[1], o.pivot[2]));
                    }
                    backend->setModelMatrix(o.model, glm::value_ptr(m));
                }
                for (int w = 0; w < car.wheels && w < 4; ++w)   // tyre marks where a sliding axle touches the road
                {
                    const glm::vec3 c = glm::vec3(placement * glm::vec4(car.wheelCentre[w][0], car.wheelCentre[w][1] - car.wheelRadius[w], car.wheelCentre[w][2], 1.f));
                    const glm::vec3 up = glm::normalize(glm::vec3(placement[1]));
                    const float slide = car.wheelFront[w] ? vehicle.slideFront() : vehicle.slideRear();
                    const bool marking = !vehicle.airborne() && slide > 1.0f && std::fabs(vehicle.speed()) > 3.f;
                    skids.feed(w, c, up, marking, std::min(0.6f, 0.18f + slide * 0.06f), 0.24f);
                }
                skids.upload(*backend);
                {   // the particles the wheels threw during the ticks of this frame, from the wheel's contact point
                    const glm::vec3 right = -glm::normalize(glm::vec3(placement[0]));   // the model's +x points left
                    for (const auto& e : vehicle.takeParticleEmits())
                    {
                        if (SDL_getenv("L4S_PARTICLE_TRACE")) std::printf("EMIT tick %d wheel %d type %d speed %.1f\n", e.tick, e.wheel, e.type, double(e.speed));
                        const bool front = e.wheel < 2, leftSide = e.wheel == 0 || e.wheel == 3;
                        glm::vec3 at = vehicle.position();
                        for (int w = 0; w < car.wheels && w < 4; ++w)
                            if (car.wheelFront[w] == front && (car.wheelCentre[w][0] > 0.f) == leftSide)
                                at = glm::vec3(placement * glm::vec4(car.wheelCentre[w][0], car.wheelCentre[w][1] - car.wheelRadius[w], car.wheelCentre[w][2], 1.f));
                        if (e.type == -1) { particles.emitSparks(at, vehicle.position() + glm::vec3(0.f, 0.5f, 0.f), vehicle.velocity(), e.speed, e.tick); continue; }   // a flat tyre's rim
                        particles.emitWheel(e.type, at, vehicle.velocity(), right, leftSide, e.speed, e.tick, vehicle.weather() != 0, front);
                    }
                }
                {   /* NFS4 hit effects (when the car is in a visible slice car+0x90c: here always): vroad walls 0x4xxxx one particle
                       of type [side kind] (0, 3, 3, 2, 3, 2, 0, 2: sparks off concrete, dust off earth), another car 0x5xxxx the spark
                       shower at twice the strength (cars of a class != 0: one type 2), objects 0x6xxxx one type 2 (not sub 9 / 0xb);
                       road contacts 0x3xxxx none. L4S_PARTICLE_TRACE prints HITFX lines */
                    static const int wallType[8] = {0, 3, 3, 2, 3, 2, 0, 2};
                    playerHit = {};
                    auto effects = [&](Nfs3Vehicle& v) {
                        for (const auto& h : v.takeHitEffects())
                        {
                            if (!nfs4) continue;
                            const glm::vec3 at(-h.point.x, h.point.y, h.point.z);   // game -> viewer: x mirrored
                            const uint32_t kind = h.kind >> 16, sub = h.kind & 0xffff;
                            if (&v == &vehicle && h.strength > playerHit.strength) playerHit = h;
                            if (SDL_getenv("L4S_PARTICLE_TRACE")) std::printf("HITFX vt %.3f kind 0x%x sub %u strength %.1f at %.1f %.1f %.1f\n", double(virtualTime), kind, sub, double(h.strength), double(at.x), double(at.y), double(at.z));
                            if (kind == 4) { if (const int t = wallType[sub & 7]) particles.emitAt(t, at, h.tick, v.weather() != 0); }
                            else if (kind == 5) { if (sub == 0) particles.emitSparks(at, v.position() + glm::vec3(0.f, 0.5f, 0.f), v.velocity(), h.strength * 2.f, h.tick); else particles.emitAt(2, at, h.tick, v.weather() != 0); }
                            else if (kind == 6 && sub != 9 && sub != 0xb) particles.emitAt(2, at, h.tick, v.weather() != 0);
                        }
                    };
                    effects(vehicle);
                    for (auto& o : opps) if (o) effects(*o);
                }
                {
                    SoundParams sp;
                    sp.rpm = vehicle.rpm(); sp.redline = soundRedline; sp.throttle = lastInput.throttle; sp.speed = vehicle.speed();
                    sp.pedal = vehicle.pedalByte(); sp.airTicks = vehicle.airTicks();
                    sp.carSpeed = std::fabs(vehicle.speed());
                    sp.engineDamage = vehicle.damage()[9];
                    sp.horn = hornHeld;
                    if (useNfs4Ai) nfs4Ai.setHorn(0, hornHeld);
                    sp.roadKind = vehicle.roadKind(); sp.weatherSet = vehicle.weather();
                    {   // covered road when the polygon under the car has bit 0x20, else the slice side kind 2
                        const glm::vec3 g = vehicle.originGame();
                        const float gp[3] = {g.x, g.y, g.z};
                        sp.covered = vehicle.roadCovered() || nfs4Vroad.coveredSide(vehicle.nfs4Slice(), gp);
                        sp.slice = vehicle.nfs4Slice(); sp.track = nfs4Track;
                    }
                    {   // the listener of the NFS4 engine tables: the camera of the last frame
                        const glm::vec3 d = vehicle.position() - pos;
                        const float len = glm::length(d);
                        sp.idleRpm = soundIdle;
                        sp.interior = !freeCam && !camViews[camMode].chase;
                        sp.listenerDist = len;
                        sp.listenerBehind = len > 1e-3f ? glm::dot(d, vehicle.forward()) / len : 0.f;
                    }
                    for (int a = 0; a < 2; ++a) { const auto ts = vehicle.tyreSound(a); sp.tyreSound[a] = ts.sound; sp.tyreStrength[a] = ts.strength; }
                    sp.tyreSlide = vehicle.airborne() ? 0.f : std::min(1.f, std::max(0.f, std::max(vehicle.slideFront(), vehicle.slideRear()) - 2.f) / 6.f) * std::min(1.f, std::max(0.f, std::fabs(vehicle.speed()) - 6.f) / 10.f);
                    sp.impact = vehicle.takeImpact();
                    if (nfs4) { sp.impact = playerHit.strength; sp.impactKind = playerHit.kind; }
                    if (nfs4) { const auto fs = vehicle.takeFlatSound(); sp.puncture = fs.pop; sp.rimScrape = fs.scrape;
                                sp.flatRolling = vehicle.flatTyres() != 0 && vehicle.flatUpright() && glm::length(vehicle.velocity()) > 5.f; }   // the hit effects' strongest hit sp.airborne = vehicle.airborne;
                    if (useNfs4Ai)
                    {   // the siren: the nearest police car with its siren on (car+0x6c4 bit 4)
                        const glm::vec3 right = -glm::normalize(glm::vec3(placement[0]));
                        for (size_t i = 1; i < scene.cars.size() && i - 1 < opps.size(); ++i)
                        {
                            if (!opps[i - 1] || !nfs4Ai.sirenOn(i)) continue;
                            const glm::vec3 d = opps[i - 1]->position() - vehicle.position();
                            const float d2 = glm::dot(d, d);
                            if (sp.sirenDist2 >= 0.f && d2 >= sp.sirenDist2) continue;
                            sp.sirenDist2 = d2;
                            const float len = std::sqrt(std::max(d2, 1e-4f));
                            sp.sirenPan = glm::dot(d, right) / len;
                            // Doppler: the receding speed s along the line from the listener, 220 / (220 + s) in 16.16, the bend
                            // is that * 64 (linear: 64 = no shift)
                            const glm::vec3 dir = d / len;
                            const float recede = glm::dot(dir, opps[i - 1]->velocity()) - glm::dot(dir, vehicle.velocity());
                            const int factor = int(220.f / (220.f + recede) * 65536.f);
                            sp.sirenBend = (factor * 64) >> 16;
                        }
                    }
                    if (useNfs4Ai)
                    {   // the other cars' engines: distance, side and Doppler from the player's car
                        const glm::vec3 right = -glm::normalize(glm::vec3(placement[0]));
                        sp.startIn = virtualTime < kNfs4Countdown ? int(std::ceil((kNfs4Countdown - virtualTime) * 64.f)) : 0;
                        for (size_t i = 0; i < opps.size() && sp.otherCount < SoundParams::kOtherCars; ++i)
                        {
                            if (!opps[i] || i >= oppSoundBank.size() || (oppSoundBank[i] < 0 && !oppPolice[i])) continue;
                            SoundParams::OtherCar& oc = sp.others[sp.otherCount++];
                            const glm::vec3 d = opps[i]->position() - vehicle.position();
                            const float len = std::sqrt(std::max(glm::dot(d, d), 1e-4f));
                            const glm::vec3 dir = d / len;
                            const float recede = glm::dot(dir, opps[i]->velocity()) - glm::dot(dir, vehicle.velocity());
                            oc.id = int(i); oc.bank = oppSoundBank[i];
                            oc.dist2 = len * len; oc.pan = glm::dot(d, right) / len;
                            oc.doppler = int(220.f / std::max(1.f, 220.f + recede) * 65536.f);
                            oc.rpm = opps[i]->rpm(); oc.redline = oppRedline[i]; oc.speed = opps[i]->speed(); oc.police = oppPolice[i];
                            oc.horn = nfs4Ai.hornOn(i + 1);
                        }
                    }
                    sound.set(sp, dt);
                    static std::FILE* soundDump = SDL_getenv("L4S_SOUND_DUMP") ? std::fopen(SDL_getenv("L4S_SOUND_DUMP"), "wb") : nullptr;
                    if (soundDump) { sound.renderToFile(soundDump, dt); std::fflush(soundDump); }
                    if (SDL_getenv("L4S_SOUND_TRACE")) std::printf("SND rpm %.0f pedal %d air %d kind %d cov %d slice %d tyre %d %.2f %d %.2f siren %.1f m pan %.2f bend %d\n", double(sp.rpm), sp.pedal, sp.airTicks, sp.roadKind, int(sp.covered), sp.slice, sp.tyreSound[0], double(sp.tyreStrength[0]), sp.tyreSound[1], double(sp.tyreStrength[1]),
                                                                  sp.sirenDist2 < 0.f ? -1.0 : std::sqrt(double(sp.sirenDist2)), double(sp.sirenPan), sp.sirenBend);
                }
                steer = vehicle.steerAngle();
                carSpeed = vehicle.speed();
                if (!freeCam)
                {
                    const CamView& cv = camViews[camMode];
                    if (cv.chase)   // follows the heading with some lag
                    {
                        camDir = glm::normalize(glm::mix(camDir, vehicle.forward(), 1.f - std::exp(-7.5f * dt)));
                        // L4S_CAM_ORBIT=<degrees>: the chase camera turned about the car (tests: side and front views of the car models)
                        static const float orbit = std::getenv("L4S_CAM_ORBIT") ? float(std::atof(std::getenv("L4S_CAM_ORBIT"))) * 0.0174533f : 0.f;
                        const glm::vec3 viewDir = glm::vec3(glm::rotate(glm::mat4(1.f), orbit, glm::vec3(0, 1, 0)) * glm::vec4(camDir.x, 0, camDir.z, 0));
                        const glm::vec3 desired = vehicle.position() + viewDir * cv.fwd + glm::vec3(0, cv.up, 0);
                        pos = orbit != 0.f ? desired : glm::mix(pos, desired, 1.f - std::exp(-14.f * dt));
                        yaw = std::atan2(viewDir.x, viewDir.z);
                        pitch = cv.pitch * 0.0174533f;
                    }
                    else   // fixed to the body (the car frame: +x is the car's left, so right = -x)
                    {
                        const glm::vec3 f = vehicle.forward(), u = vehicle.up();
                        const glm::vec3 r = glm::normalize(glm::cross(u, f)) * -1.f;
                        camDir = f;
                        pos = vehicle.position() + f * cv.fwd + u * cv.up + r * cv.right;
                        glm::vec3 d = f * std::cos(cv.pitch * 0.0174533f) + u * std::sin(cv.pitch * 0.0174533f);
                        yaw = std::atan2(d.x, d.z);
                        pitch = std::asin(glm::clamp(d.y, -1.f, 1.f));
                    }
                    carHidden = cv.hideCar;
                }
                else carHidden = false;
            }
            else
            {
                if (keys[SDL_SCANCODE_UP]) carSpeed = std::min(carSpeed + 18.f * dt, 90.f);
                if (keys[SDL_SCANCODE_DOWN]) carSpeed = std::max(carSpeed - 30.f * dt, -12.f);
                float steerTarget = 0.f;
                if (keys[SDL_SCANCODE_LEFT]) steerTarget += 0.5f;
                if (keys[SDL_SCANCODE_RIGHT]) steerTarget -= 0.5f;
                if (!getenv("L4S_CAR_STEER"))
                    steer += glm::clamp(steerTarget - steer, -2.5f * dt, 2.5f * dt);
            }
            for (int w = 0; w < car.wheels; ++w)
            {
                const float omega = driveMode ? vehicle.wheelOmega(car.wheelFront[w]) : carSpeed / car.wheelRadius[w];
                wheelSpin[w] = std::fmod(wheelSpin[w] + omega * dt, 6.2831853f);
                glm::mat4 m = placement * glm::translate(glm::mat4(1.f), glm::vec3(car.wheelCentre[w][0], car.wheelCentre[w][1], car.wheelCentre[w][2]));
                if (car.wheelFront[w])
                    m = glm::rotate(m, steer, glm::vec3(0, 1, 0));   // positive = left (local +x is the car's left)
                m = glm::rotate(m, wheelSpin[w], glm::vec3(1, 0, 0));   // rolling forward: the top moves towards +z
                if (carHidden) m = glm::scale(glm::mat4(1.f), glm::vec3(0.f));
                backend->setModelMatrix(car.wheelModel[w], glm::value_ptr(m));
            }
            for (size_t i = 0; driveMode && i < opps.size(); ++i)   // the opponents: drive on the road with the autopilot logic
            {
                Nfs3Vehicle& ov = *opps[i];
                const CarInstance& oc = scene.cars[i + 1];
                static std::vector<float> stuckT;
                if (stuckT.size() < opps.size()) stuckT.assign(opps.size(), 0.f);
                VehicleInput oin;
                if (useNfs4Ai)
                    nfs4Ai.setRaceStarted(raceRunning || SDL_getenv("L4S_OPP_GO"));
                else if (useAi)
                    aiWorld.setRaceStarted(raceRunning || SDL_getenv("L4S_OPP_GO"));   // the AI drives (its brain and dynamics run in the cars' ticks)
                else
                {
                    if (raceRunning || SDL_getenv("L4S_OPP_GO")) oin = autopilotInput(ov, road, 0.85f + 0.02f * float(i % 4));
                    stuckT[i] = (raceRunning && std::fabs(ov.speed()) < 2.f) ? stuckT[i] + dt : 0.f;
                    if (stuckT[i] > 2.5f) { ov.respawn(); stuckT[i] = 0.f; }
                }
                ov.step(dt, oin);
                const glm::mat4 om = ov.active() ? ov.matrix() : glm::scale(glm::mat4(1.f), glm::vec3(0.f));   // a hidden car is not drawn
                backend->setModelMatrix(oc.bodyModel, glm::value_ptr(om));
                for (int w = 0; w < oc.wheels; ++w)
                {
                    oppWheelSpin[i] = std::fmod(oppWheelSpin[i] + ov.wheelOmega(oc.wheelFront[w]) * dt, 6.2831853f);
                    glm::mat4 m = om * glm::translate(glm::mat4(1.f), glm::vec3(oc.wheelCentre[w][0], oc.wheelCentre[w][1], oc.wheelCentre[w][2]));
                    if (oc.wheelFront[w]) m = glm::rotate(m, ov.steerAngle(), glm::vec3(0, 1, 0));
                    m = glm::rotate(m, oppWheelSpin[i], glm::vec3(1, 0, 0));
                    if (!ov.active()) m = om;
                    backend->setModelMatrix(oc.wheelModel[w], glm::value_ptr(m));
                }
                for (int l = 0; l < oc.lamps; ++l) backend->setModelMatrix(oc.lampModel[l], glm::value_ptr(om));
            }
            // pop-up headlights: the model is the OPEN pose (angle 0); closing turns the pods about the hinge
            const float closedDeg = getenv("L4S_LAMP_CLOSED_DEG") ? float(std::atof(getenv("L4S_LAMP_CLOSED_DEG"))) : -85.f;
            const float target = lightsOn ? 0.f : closedDeg * 3.14159265f / 180.f;
            const float rate = 2.2f;   // rad/s
            lampAngle += glm::clamp(target - lampAngle, -rate * dt, rate * dt);
            for (int l = 0; l < car.lamps; ++l)
            {
                const glm::vec3 pivot(car.lampPivot[l][0], car.lampPivot[l][1], car.lampPivot[l][2]);
                glm::mat4 m = placement * glm::translate(glm::mat4(1.f), pivot);
                m = glm::rotate(m, lampAngle, glm::vec3(1, 0, 0));
                m = m * glm::translate(glm::mat4(1.f), -pivot);
                if (carHidden) m = glm::scale(glm::mat4(1.f), glm::vec3(0.f));
                backend->setModelMatrix(car.lampModel[l], glm::value_ptr(m));
            }
            const bool lampsUp = car.lamps == 0 || std::fabs(lampAngle) < 0.25f;
            for (int l = 0; l < car.lamps; ++l)   // fully closed pods are not drawn at all (their remains showed as dark slivers in the hood)
                backend->setRangeEnabled(car.lampRange[l], lightsOn || std::fabs(lampAngle - closedDeg * 3.14159265f / 180.f) > 0.06f);
            for (uint32_t r : car.headGlowRanges) backend->setRangeEnabled(r, lightsOn && lampsUp);
            for (uint32_t r : car.tailGlowRanges) backend->setRangeEnabled(r, lightsOn || (driveMode && lastInput.brake > 0.05f));   // brake lights
        }
        if (!scene.props.empty())
        {   // the roadblock flares and barriers where the AI put them
            static std::vector<TrackObject> propObstacles;   // the barriers as solid circles for the cars (game coordinates)
            vehicle.setMovingObjects(&propObstacles);
            for (auto& o : opps) if (o) o->setMovingObjects(&propObstacles);
            propObstacles.clear();
            std::vector<bool> shown(scene.props.size(), false);
            if (useNfs4Ai)
                for (const auto& p : nfs4Ai.props())
                {
                    int nth = p.index;
                    size_t at = scene.props.size();
                    for (size_t k = 0; k < scene.props.size(); ++k)
                        if (scene.props[k].barrier == p.barrier && nth-- == 0) { at = k; break; }
                    if (at == scene.props.size()) continue;
                    const glm::vec3 f = glm::normalize(glm::vec3(p.forward[0], p.forward[1], p.forward[2])), u0 = glm::normalize(glm::vec3(p.up[0], p.up[1], p.up[2]));
                    const glm::vec3 left = glm::normalize(glm::cross(u0, f)), u = glm::cross(f, left);
                    glm::mat4 m(1.f);
                    // barriers are bodies in the original that settle on the road: here they stand on it (the model is built round its centre)
                    const glm::vec3 base = glm::vec3(p.pos[0], p.pos[1], p.pos[2]) + (p.barrier ? u * -scene.props[at].lo[1] : glm::vec3(0.f));
                    m[0] = glm::vec4(left, 0.f); m[1] = glm::vec4(u, 0.f); m[2] = glm::vec4(f, 0.f); m[3] = glm::vec4(base, 1.f);
                    backend->setModelMatrix(scene.props[at].model, glm::value_ptr(m));
                    shown[at] = true;
                    if (p.barrier)
                    {   // circles along the long side of the box (the original moves the barriers as bodies: not ported)
                        const PropInstance& pr = scene.props[at];
                        const glm::vec3 lo(pr.lo[0], pr.lo[1], pr.lo[2]), hi(pr.hi[0], pr.hi[1], pr.hi[2]), mid = (lo + hi) * 0.5f, half = (hi - lo) * 0.5f;
                        const bool alongX = half.x >= half.z;
                        const float radius = std::max(0.3f, alongX ? half.z : half.x), length = alongX ? half.x : half.z;
                        const int n = std::max(1, int(std::ceil(length / radius)));
                        for (int k = 0; k < n; ++k)
                        {
                            const float t = n == 1 ? 0.f : -length + radius + (2.f * (length - radius)) * float(k) / float(n - 1);
                            const glm::vec3 local = mid + (alongX ? glm::vec3(t, 0, 0) : glm::vec3(0, 0, t));
                            const glm::vec3 w = glm::vec3(m * glm::vec4(local, 1.f));
                            TrackObject o;
                            o.pos = glm::vec3(-w.x, w.y, w.z);
                            o.radius = radius;
                            o.type = 1;
                            o.id = 900000 + int(at) * 16 + k;
                            propObstacles.push_back(o);
                        }
                    }
                }
            for (size_t k = 0; k < scene.props.size(); ++k) backend->setRangeEnabled(scene.props[k].range, shown[k]);
            static size_t lastShown = 0;
            const size_t nShown = size_t(std::count(shown.begin(), shown.end(), true));
            if (nShown != lastShown && SDL_getenv("L4S_AI_TRACE"))
            {
                std::printf("t %5.1f s  roadblock props shown %zu\n", double(virtualTime), nShown);
                for (const auto& p : nfs4Ai.props())
                    std::printf("  prop %s %d at %.1f %.1f %.1f, %.0f m from the player\n", p.barrier ? "barrier" : "flare", p.index, double(p.pos[0]), double(p.pos[1]), double(p.pos[2]),
                                double(glm::length(glm::vec3(p.pos[0], p.pos[1], p.pos[2]) - vehicle.position())));
            }
            lastShown = nShown;
        }
        for (size_t i = 0; i < scene.cars.size(); ++i)   // NFS4 police: the siren lamps fade while the siren is on (car+0x6c4 bit 4)
        {
            const bool on = useNfs4Ai && nfs4Ai.sirenOn(i);
            const int t = int(virtualTime * 64.f);   // the light renderer's clock: a 128 Hz timer / 2
            for (const auto& lamp : scene.cars[i].sirenLamps)
            {
                backend->setRangeEnabled(lamp.range, on);
                if (!on) continue;
                // p = ((t + offset) mod 2^n) / 2^n as a triangle 0..1..0; O lamps p, E lamps 1 - p; size max(x, 0.25) * 1.5
                const int period = 1 << lamp.periodExp;
                float p = float((t + lamp.offset) % period) / float(period) * 2.f;
                if (p > 1.f) p = 2.f - p;
                const float x = lamp.odd ? p : 1.f - p;
                Vertex v[6];
                const float cu[6][2] = {{-1, -1}, {1, -1}, {1, 1}, {-1, -1}, {1, 1}, {-1, 1}};
                for (int k = 0; k < 6; ++k)
                {
                    v[k] = scene.vertices[lamp.firstVertex + uint32_t(k)];
                    v[k].uv[0] = cu[k][0]; v[k].uv[1] = cu[k][1];
                    for (int c = 0; c < 3; ++c) v[k].shade[c] = lamp.colour[c] * x;
                    v[k].normal[0] = lamp.size * std::max(x, 0.25f) * 1.5f;
                }
                backend->updateVertices(lamp.firstVertex, v, 6);
            }
        }
        if (const char* at = SDL_getenv("L4S_CAM_AT"))
        {   // L4S_CAM_AT=x,y,z,tx,ty,tz (test): a fixed camera at x,y,z looking at tx,ty,tz
            float c[6];
            if (std::sscanf(at, "%f,%f,%f,%f,%f,%f", &c[0], &c[1], &c[2], &c[3], &c[4], &c[5]) == 6)
            {
                pos = glm::vec3(c[0], c[1], c[2]);
                forward = glm::normalize(glm::vec3(c[3], c[4], c[5]) - pos);
            }
        }
        const glm::mat4 view = glm::lookAt(pos, pos + forward, glm::vec3(0, 1, 0));
        std::memcpy(frame.view, glm::value_ptr(view), sizeof(frame.view));
        frame.cameraPos[0] = pos.x; frame.cameraPos[1] = pos.y; frame.cameraPos[2] = pos.z;
        particles.step(dt);
        if (nfs4)
        {   /* NFS4 car shadows (with "shad"): the body box seen from above on the ground basis under the car, half sizes
               max(|ground right . car right| * hx, |ground right . car up| * hy) + 0.1 (and the same along), times 1 - min(h * 0.05,
               0.75); alpha 0x6f * (1 - min(h / 3, 0.75)); h = the height above the ground (car+0xdc). Not ported: the clipping to the
               road polygons (over the polygon under the car and its 8 neighbours), the plain variant */
            std::vector<Particles::Shadow> shadows;
            auto shadowOf = [&](const Nfs3Vehicle& v) {
                const glm::vec3 p = v.position();
                float gy = p.y; glm::vec3 n(0.f, 1.f, 0.f);
                if (!ground.query(p.x, p.z, p.y + 0.5f, 1.0f, gy, n)) { gy = p.y; n = glm::vec3(0.f, 1.f, 0.f); }
                n = glm::length(n) > 0.f ? glm::normalize(n) : glm::vec3(0.f, 1.f, 0.f);
                const float h = std::max(0.f, p.y - gy);
                const glm::vec3 cf = v.forward(), cu = v.up(), cr = -v.left();
                glm::vec3 gf = cf - n * glm::dot(cf, n);
                gf = glm::length(gf) > 1e-4f ? glm::normalize(gf) : glm::vec3(0.f, 0.f, 1.f);
                const glm::vec3 gr = glm::normalize(glm::cross(gf, n));
                const glm::vec3 half = v.halfSize();
                const float size = 1.f - std::min(std::max(h * 0.05f, 0.f), 0.75f);
                const float fade = 1.f - std::min(std::max(h / 3.f, 0.f), 0.75f);
                Particles::Shadow s;
                s.centre = glm::vec3(p.x, gy, p.z); s.normal = n; s.right = gr; s.forward = gf;
                s.halfX = (std::max(std::fabs(glm::dot(gr, cr)) * half.x, std::fabs(glm::dot(gr, cu)) * half.y) + 0.1f) * size;
                s.halfZ = (std::max(std::fabs(glm::dot(gf, cf)) * half.z, std::fabs(glm::dot(gf, cu)) * half.y) + 0.1f) * size;
                s.alpha = float(0x6f) / 255.f * fade;
                shadows.push_back(s);
            };
            shadowOf(vehicle);
            for (const auto& o : opps) if (o) shadowOf(*o);
            particles.setShadows(shadows);
            {   // the police spike strips
                std::vector<Particles::Strip> strips;
                if (useNfs4Ai)
                    for (const auto& s : nfs4Ai.spikeStrips())
                    {
                        if (!s.shown) continue;
                        Particles::Strip st;
                        for (int k = 0; k < 4; ++k) st.corner[k] = glm::vec3(s.corner[k][0], s.corner[k][1], s.corner[k][2]);
                        st.repeat = s.repeat;
                        strips.push_back(st);
                    }
                particles.setSpikeStrips(strips);
            }
        }
        {   // the size of a pixel per metre of distance, for the streaks' minimum width (0.5..1 pixel half width)
            int pw = 0, ph = 0; SDL_GetWindowSizeInPixels(window, &pw, &ph);
            particles.pixelPerDistance = ph > 0 ? 2.f * std::tan(frame.fovY * 0.5f) / float(ph) : 0.f;
        }
        particles.upload(*backend, pos, glm::vec3(view[0][0], view[1][0], view[2][0]), glm::vec3(view[0][1], view[1][1], view[2][1]), false);
        frame.fogEnd = frame.cullDistance;
        frame.fogStart = frame.cullDistance * 0.35f;

        const bool shotNow = shotAt > 0.f ? (virtualTime >= shotAt && !shotRequested) : (frames == 5);
        if (!shotFile.empty() && shotNow)
        {
            backend->captureNextFrame();
            shotRequested = true;
            shotFrame = frames + 1;
        }
        fpsSmooth += (1.f / std::max(dt, 1e-4f) - fpsSmooth) * 0.05f;
        if (overlayOn)
        {
            std::vector<std::string> lines;
            char b[220];
            std::snprintf(b, sizeof(b), "lib4speed  %s  %.0f fps (%.1f ms)  %u vertices drawn  cull %.0f m", backend->name(), double(fpsSmooth), double(1000.f / fpsSmooth), backend->drawnVertices() / 3, double(frame.cullDistance));
            lines.emplace_back(b);
            std::snprintf(b, sizeof(b), "camera %s  pos %.1f %.1f %.1f  yaw %.1f pitch %.1f  fov %.1f  textures %s shade %s wire %s lights %s", driveMode && !freeCam ? "chase" : "free", double(pos.x), double(pos.y), double(pos.z),
                          double(yaw * 57.2958f), double(pitch * 57.2958f), double(frame.fovY * 57.2958f), frame.textured ? "on" : "off", frame.vertexShade ? "on" : "off", frame.wireframe ? "on" : "off", lightsOn ? "on" : "off");
            lines.emplace_back(b);
            if (driveMode)
                for (auto& l : vehicle.overlayLines(lastInput)) lines.push_back(std::move(l));
            if (driveMode)
            {
                std::snprintf(b, sizeof(b), "tick %d  (counter of the original %d)", vehicle.ticks(), 572 + 2 * vehicle.ticks());
                lines.emplace_back(b);
            }
            lines.emplace_back("F1 overlay  F2 textures  F3 shade  F4 wire  F9 shot  TAB free cam  E/Q gear  R reset  L lights  C paint");
            backend->setOverlay(lines);
        }
        else
            backend->setOverlay({});
        if (hudOn && driveMode)
        {
            HudData hd;
            hd.speedKmh = vehicle.speedKmh(); hd.rpm = vehicle.rpm(); hd.gear = vehicle.gear(); hd.rpmRedline = 6000.f; hd.rpmIdle = 900.f;
            hd.throttle = lastInput.throttle; hd.brake = lastInput.brake; hd.steer = lastInput.steer; hd.steerAngleDeg = vehicle.steerAngle() * 57.2958f;
            {
                const int idx = vehicle.roadSample().index;
                if (useNfs4Ai)
                {   // NFS4: a count down of 3 s, then everyone goes (the original's race starts at a fixed tick)
                    if (!raceRunning && virtualTime >= kNfs4Countdown) { raceRunning = true; lapStart = virtualTime; }
                }
                else if (!raceRunning && (lastInput.throttle > 0.f || vehicle.speedKmh() > 1.f)) { raceRunning = true; lapStart = virtualTime; }
                if (raceRunning && road.loop() && lastRoadIndex >= 0 && lastRoadIndex > int(road.size()) * 3 / 4 && idx < int(road.size()) / 4)
                {
                    lastLapTime = virtualTime - lapStart; lapStart = virtualTime; ++lapNumber;
                    if (bestLap < 0.f || lastLapTime < bestLap) bestLap = lastLapTime;
                }
                lastRoadIndex = idx;
            }
            {   // race position: unwrapped road index of every car (a stand-in for the original's race logic)
                const int n = std::max(1, int(road.size()));
                std::vector<const Nfs3Vehicle*> all{&vehicle};
                for (size_t k = 0; k + size_t(trafficCars) < opps.size(); ++k) all.push_back(opps[k].get());   // the racers, no traffic
                if (progLast.size() != all.size()) { progLast.assign(all.size(), -1); progTotal.assign(all.size(), 0.0); }
                for (size_t k = 0; k < all.size(); ++k)
                {
                    const int idx = all[k]->lapIndexHint();
                    if (progLast[k] < 0) progTotal[k] = idx; else { int d = idx - progLast[k]; if (d < -n / 2) d += n; if (d > n / 2) d -= n; progTotal[k] += d; }
                    progLast[k] = idx;
                }
                hd.racers = int(all.size()); hd.position = 1;
                for (size_t k = 1; k < all.size(); ++k) if (progTotal[k] > progTotal[0]) ++hd.position;
                if (useAi && aiWorld.rank(0) > 0) hd.position = aiWorld.rank(0);   // the original's ranking (finished racers first, then progress)
                if (useNfs4Ai && nfs4Ai.rank(0) > 0) hd.position = nfs4Ai.rank(0);   // the original's ranking (finished racers first, then progress)
            }
            hd.lap = std::min(lapNumber, maxLaps); hd.laps = maxLaps; hd.bestLap = bestLap;
            if (useNfs4Ai)
            {
                hd.lap = std::min(std::max(1, nfs4Ai.lap(0) + 1), maxLaps);   // the player starts behind the line
                if (virtualTime < kNfs4Countdown) hd.message = std::to_string(int(std::ceil(kNfs4Countdown - virtualTime)));
                else if (virtualTime < kNfs4Countdown + 1.f) hd.message = "GO";
                else if (nfs4Ai.arrested(0)) hd.banner = "ARRESTED";               // the game's text: the last ticket ends the race
                else if (nfs4Ai.humanState(0) == 5) hd.banner = "PULL OVER";   // state 5: the police pull the player over (own text)
                else if (nfs4Ai.humanState(0) == 6) hd.banner = "TICKETED";    // state 6: stopped until the bust is over (the game's text)
                if (nfs4Ai.policeInRace()) hd.tickets = nfs4Ai.tickets(0);
            }
            hd.lapTime = raceRunning ? virtualTime - lapStart : 0.f;
            hd.carName = "car";
            int w = 0, h = 0; SDL_GetWindowSize(window, &w, &h);
            auto panels = hudSkins[hudSkin]->build(hd, w, h);
            if (!freeCam && camViews[camMode].dash && dashboard.loaded())   // the dashboard shows speed and rpm itself
                panels.erase(std::remove_if(panels.begin(), panels.end(), [](const TextPanel& t) { return t.anchor == TextPanel::BottomRight || t.anchor == TextPanel::BottomLeft || t.anchor == TextPanel::BottomCentre; }), panels.end());
            backend->setPanels(panels);
        }
        else
            backend->setPanels({});
        {
            int sw = 0, sh = 0; SDL_GetWindowSize(window, &sw, &sh);
            if (driveMode && !freeCam && camViews[camMode].dash && dashboard.loaded() && hudOn)
                backend->setSprites(dashboard.build(sw, sh, vehicle.rpm(), vehicle.speedKmh(), lastInput.steer));
            else
                backend->setSprites({});
        }
        backend->drawFrame(frame);
        ++frames;
        if (benchFrames > 0 && frames >= benchFrames)
        {
            const double ms = double(SDL_GetTicks() - benchStart) / double(frames);
            std::printf("bench: %d frames, %.2f ms/frame, %.1f fps, %u vertices drawn\n", frames, ms, 1000.0 / ms, backend->drawnVertices());
            running = false;
        }
        if (!shotFile.empty() && shotRequested && frames == shotFrame)
        {
            const bool saved = savePng(*backend, shotFile);
            sound.shutdown();
            return saved ? 0 : 1;
        }
        if (shotsTaken == -1)
        {
            static int counter = 0;
            const std::string base = "lib4speed_" + std::to_string(counter++);
            savePng(*backend, base + ".png");
            if (FILE* f = std::fopen((base + ".txt").c_str(), "w"))   // sidecar: where the screenshot was taken
            {
                std::fprintf(f, "track %s\nbackend %s\npos %.2f %.2f %.2f\nyaw %.2f pitch %.2f\ndraw distance %.0f\ntextures %d shade %d wireframe %d\n", trackDir.c_str(), backend->name(),
                             double(pos.x), double(pos.y), double(pos.z), double(yaw * 57.2958f), double(pitch * 57.2958f), double(frame.cullDistance), frame.textured, frame.vertexShade, frame.wireframe);
                std::fclose(f);
            }
            shotsTaken = 0;
        }
        if ((frames % 30) == 0)
        {
            char title[200];
            std::snprintf(title, sizeof(title), "lib4speed | %s | pos %.0f %.0f %.0f yaw %.0f | %u tris | draw %.0f | speed %.0f | shade %s tex %s | lights %s | car %s %.0f km/h steer %.0f", backend->name(), double(pos.x), double(pos.y), double(pos.z),
                          double(yaw * 57.2958f), backend->drawnVertices() / 3, double(frame.cullDistance), double(speed), frame.vertexShade ? "on" : "off", frame.textured ? "on" : "off", lightsOn ? "on" : "off", scene.cars.empty() || scene.cars[0].paintNames.empty() ? "" : scene.cars[0].paintNames[size_t(paintIndex) % scene.cars[0].paintNames.size()].c_str(), double(carSpeed * 3.6f), double(steer * 57.2958f));
            SDL_SetWindowTitle(window, title);
        }
    }
    sound.shutdown();   // the audio thread first: it reads state that is destroyed before the engine object (exit 139 after --shot)
    backend->shutdown();
    SDL_DestroyWindow(window);
    SDL_Quit();
    return 0;
}
