#include "nfs4_ai_race.h"
#include "nfs3_vehicle.h"

#include <cctype>
#include <functional>
#include <glm/glm.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>

namespace lib4speed::physics {

namespace {
constexpr uint32_t kCar = 0xad4, kPerf = 0x400, kDriver = 0x100, kWait = 0x68;
constexpr size_t kMaxCars = 16;   // 8 racers and traffic, up to 8 police
constexpr uint32_t kNfs3Record = 0x9ac;   // the NFS III car record the vehicle fills (writeAiRecord / readAiResult)

bool readFile(const std::filesystem::path& path, std::vector<uint8_t>& out)
{
    std::ifstream in(path, std::ios::binary);
    if (!in) return false;
    out.assign(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
    return true;
}

std::filesystem::path findFile(const std::filesystem::path& folder, const std::string& name)
{   // the game's files are upper case, copies may be lower case
    std::error_code ec;
    for (const auto& e : std::filesystem::directory_iterator(folder, ec))
    {
        std::string n = e.path().filename().string(), u = name;
        for (char& c : n) c = char(std::tolower(static_cast<unsigned char>(c)));
        for (char& c : u) c = char(std::tolower(static_cast<unsigned char>(c)));
        if (n == u) return e.path();
    }
    return {};
}

/* the track number of the original (its order of the track folders) */
int trackNumber(const std::string& folder)
{
    static const char* const names[] = {"hills", "germany", "coastal", "park", "france", "uk", "snowy", "gt1", "gt2", "gt3",
                                        "hometown", "redrock", "atlantic", "rockypas", "country", "lostcany", "aquatica", "summit", "empire"};
    std::string f = folder;
    for (char& c : f) c = char(std::tolower(static_cast<unsigned char>(c)));
    for (int i = 0; i < 19; ++i)
        if (f == names[i]) return i;
    return 0;
}

inline float fromBits(uint32_t b) { float f; std::memcpy(&f, &b, 4); return f; }
inline float dot3(const float* a, const float* b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
void normalise(float* v) { const float l = std::sqrt(dot3(v, v)); if (l > 0.f) for (int k = 0; k < 3; ++k) v[k] /= l; }
/* the lateral offset of a lane's middle, kept margin m inside the road's edges */
float laneLateral(const Nfs4AiWorld& w, int lane, int s, float m)
{
    const uint8_t* sl = w.slices + size_t(s) * 0x54;
    auto F = [&](uint32_t o) { float v; std::memcpy(&v, sl + o, 4); return double(v); };
    auto I = [&](uint32_t o) { int32_t v; std::memcpy(&v, sl + o, 4); return v; };
    const double half = double(m);
    float t;
    if (6 - I(0x44) == lane || I(0x48) + 7 == lane)
    {
        if (lane < 7) { t = float(double(lane - 6) * F(0x38)); t = float(double(t) - half); }
        else { t = float(double(lane - 7) * F(0x3c)); t = float(double(t) + half); }
    }
    else if (lane < 7) { t = float(double(lane - 6) * F(0x38)); t = float(double(t) - F(0x38) * double(0.5f)); }
    else { t = float(double(lane - 7) * F(0x3c)); t = float(F(0x3c) * double(0.5f) + double(t)); }
    if (!(F(0x34) - half >= double(t))) t = float(F(0x34) - half);
    if (half - F(0x30) > double(t)) t = float(half - F(0x30));
    return t;
}
int headingOf(float x, float z) { return int(std::nearbyint(std::atan2(double(x), double(z)) * (1024.0 / 6.283185307179586))); }
}

uint32_t Nfs4AiRace::alloc(uint32_t bytes)
{
    const uint32_t at = m_used;
    m_used += (bytes + 15) & ~15u;
    if (m_used > m_mem.size()) { std::fprintf(stderr, "Nfs4AiRace: out of record memory\n"); std::abort(); }   // fixed size: records are referenced by address
    return at;
}

namespace {
/* initialised data of a PE image at an address (nullptr outside its sections) */
std::function<const uint8_t*(uint32_t, size_t)> exeReader(const std::vector<uint8_t>& exe)
{
    return [&exe](uint32_t address, size_t bytes) -> const uint8_t* {
        if (exe.size() < 0x400) return nullptr;
        uint32_t pe; std::memcpy(&pe, exe.data() + 0x3c, 4);
        if (pe + 0x200 > exe.size() || std::memcmp(exe.data() + pe, "PE\0\0", 4) != 0) return nullptr;
        uint16_t sections, optSize; std::memcpy(&sections, exe.data() + pe + 6, 2); std::memcpy(&optSize, exe.data() + pe + 20, 2);
        uint32_t imageBase; std::memcpy(&imageBase, exe.data() + pe + 24 + 28, 4);
        for (uint16_t s = 0; s < sections; ++s)
        {
            const uint8_t* h = exe.data() + pe + 24 + optSize + 40 * s;
            uint32_t va, rawSize, raw; std::memcpy(&va, h + 12, 4); std::memcpy(&rawSize, h + 16, 4); std::memcpy(&raw, h + 20, 4);
            va += imageBase;
            if (raw != 0 && address >= va && address + bytes <= va + rawSize && raw + (address - va) + bytes <= exe.size()) return exe.data() + raw + (address - va);
        }
        return nullptr;
    };
}
}

bool Nfs4AiRace::loadExeTables(const std::string& exePath)
{
    std::vector<uint8_t> exe;
    if (!readFile(exePath, exe) || exe.size() < 0x400) return false;
    uint32_t pe; std::memcpy(&pe, exe.data() + 0x3c, 4);
    if (pe + 0x200 > exe.size() || std::memcmp(exe.data() + pe, "PE\0\0", 4) != 0) return false;
    uint16_t sections, optSize; std::memcpy(&sections, exe.data() + pe + 6, 2); std::memcpy(&optSize, exe.data() + pe + 20, 2);
    uint32_t imageBase; std::memcpy(&imageBase, exe.data() + pe + 24 + 28, 4);
    auto at = [&](uint32_t address, size_t bytes) -> const uint8_t* {   // initialised data of the image at an address
        for (uint16_t s = 0; s < sections; ++s)
        {
            const uint8_t* h = exe.data() + pe + 24 + optSize + 40 * s;
            uint32_t va, rawSize, raw; std::memcpy(&va, h + 12, 4); std::memcpy(&rawSize, h + 16, 4); std::memcpy(&raw, h + 20, 4);
            va += imageBase;
            if (raw != 0 && address >= va && address + bytes <= va + rawSize && raw + (address - va) + bytes <= exe.size()) return exe.data() + raw + (address - va);
        }
        return nullptr;
    };
    const uint8_t* names = at(0x598e15, 14);   // the track names: the one nfs4.exe this was taken from
    if (!names || std::memcmp(names, "Hills\0Germany", 14) != 0) return false;
    auto ints = [&](uint32_t a, size_t n, std::vector<int32_t>& out) { const uint8_t* p = at(a, 4 * n); if (!p) return false; out.resize(n); std::memcpy(out.data(), p, 4 * n); return true; };
    auto floats = [&](uint32_t a, size_t n, std::vector<float>& out) { const uint8_t* p = at(a, 4 * n); if (!p) return false; out.resize(n); std::memcpy(out.data(), p, 4 * n); return true; };
    static const uint32_t patterns[8] = {0x591257, 0x59125d, 0x591263, 0x591267, 0x591269, 0x59126d, 0x59126f, 0x591273};   // honk sequences
    for (int k = 0; k < 8; ++k)
    {
        const uint8_t* p = at(patterns[k], 8);
        if (!p) return false;
        m_hornPatterns[size_t(k)] = std::string(reinterpret_cast<const char*>(p), strnlen(reinterpret_cast<const char*>(p), 8));
    }
    {   // the track's section table (16 byte entries; none for track ids 7..9)
        static const uint32_t tables[19][2] = {{0x5ad058, 0xb}, {0x5ad228, 0xa}, {0x5aceb8, 0xd}, {0x5ad108, 8}, {0x5ad2c8, 0xb},
            {0x5ad188, 0xa}, {0x5acf88, 0xd}, {0, 0}, {0, 0}, {0, 0}, {0x5ad378, 0xb}, {0x5ad4e8, 0x16}, {0x5ad778, 0xf},
            {0x5ad988, 0xf}, {0x5ad428, 0xc}, {0x5ad648, 0x13}, {0x5ad868, 0x12}, {0x5ada78, 0xc}, {0x5adb38, 0x1a}};
        const int t = m_w.trackId;
        m_sections.clear();
        if (t >= 0 && t < 19 && tables[t][1] > 0)
            if (const uint8_t* p = at(tables[t][0], 16 * tables[t][1])) m_sections.assign(p, p + 16 * tables[t][1]);
    }
    return ints(0x5abc88, 8 * 32, m_styles) && floats(0x5ac580, 4 * 8, m_catchUp) && floats(0x5bfce0, 3 * 16, m_surfaceSpeed) && floats(0x5c0880, 3 * 16, m_surfaceGrip);
}

bool Nfs4AiRace::init(const std::string& trackFolder, bool reverse, int skill, std::string& error)
{
    const std::filesystem::path folder(trackFolder);
    std::vector<uint8_t> frd;
    const std::filesystem::path frdPath = findFile(folder, "TR.FRD");
    if (frdPath.empty() || !readFile(frdPath, frd) || frd.size() < 0x24) { error = "no TR.FRD in " + trackFolder; return false; }
    int32_t count; std::memcpy(&count, frd.data() + 0x20, 4);   // header: the slice count at +0x20, then the slices
    if (count < 10 || 0x24 + size_t(count) * 0x54 > frd.size()) { error = "TR.FRD virtual road"; return false; }
    m_slices.assign(frd.begin() + 0x24, frd.begin() + 0x24 + std::ptrdiff_t(count) * 0x54);
    m_skill = skill;

    m_mem.assign(0x40000, 0);
    Nfs4AiWorld& w = m_w;
    w.mem = m_mem.data();
    w.memSize = m_mem.size();
    w.slices = m_slices.data();
    w.sliceCount = count;
    w.trackId = trackNumber(folder.filename().string());
    w.reverse = reverse;
    w.reverseRaw = reverse ? 1 : 0;
    // the racing line: planned speeds (byte per 2 slices), lanes (byte per slice, high nibble), floats (recomputed below)
    const std::filesystem::path spd = findFile(folder, reverse ? "SPDRA.BIN" : "SPDFA.BIN");
    const size_t half = size_t(count + 1) / 2, need = half + 5 * size_t(count);
    if (!spd.empty() && readFile(spd, m_speedFile) && m_speedFile.size() >= need)
    {
        w.plannedSpeeds = m_speedFile.data();
        w.racingLanes = m_speedFile.data() + half;
        w.racingLine = reinterpret_cast<const float*>(m_speedFile.data() + half + size_t(count));   // aligned: the vector's storage
    }
    else std::fprintf(stderr, "Nfs4AiRace: no racing line (%s): the AI keeps lane 7 at 64 m/s\n", spd.empty() ? "file missing" : "short file");

    // the shared records and globals
    w.brain = m_mem.data() + alloc(0x140);
    w.humanLists = m_mem.data() + alloc(0x50);
    // the horn records (24 bytes per slot, the event list head at +0x14) and a pool of 32 events (time, kind, next) as the free list
    const uint32_t horn = alloc(24 * kMaxCars + 4);
    w.hornLists = m_mem.data() + horn + 0x14;
    w.hornFree = reinterpret_cast<uint32_t*>(m_mem.data() + horn + 24 * kMaxCars);
    const uint32_t pool = alloc(32 * 12);
    for (uint32_t k = 0; k < 32; ++k) rec(pool + 12 * k).u(8) = k + 1 < 32 ? pool + 12 * (k + 1) : 0;
    *w.hornFree = pool;
    const uint32_t block = alloc(0x110);   // step globals and the tuning
    uint8_t* b = m_mem.data() + block;
    w.g.dt = reinterpret_cast<float*>(b + 0x00);
    w.g.substeps = reinterpret_cast<int32_t*>(b + 0x04);
    w.tuning = reinterpret_cast<float*>(b + 0x08);
    w.g.targetDirection = reinterpret_cast<float*>(b + 0xec);
    w.g.headingError = reinterpret_cast<float*>(b + 0xf0);
    w.g.heading = reinterpret_cast<float*>(b + 0xf4);
    w.g.damping = reinterpret_cast<float*>(b + 0xf8);
    w.g.accel = reinterpret_cast<float*>(b + 0xfc);
    w.laneInverse = reinterpret_cast<float*>(m_mem.data() + alloc(4 * 80));
    w.wrecks = m_mem.data() + alloc(8 * 0x50);
    w.randomState = &m_random;
    w.randomMultiplier = &m_randomMul;
    w.randomLast = &m_randomLast;
    for (auto* l : {&m_carList, &m_humanList, &m_racerList, &m_aiList, &m_trafficList, &m_policeList}) l->reserve(kMaxCars);
    {   /* the police data (..): scratch 0x14, then policeData: spawn points, home points, radioed bits, 16 pursuits
           0x68, the 25 mph speed at +0x7e0; the radio event bits (60 dwords); 4 roadblocks of 0x210; 32 car event
           nodes of 12 bytes with their free list head right after them */
        const uint32_t police = alloc(0x14 + 0x800);
        w.policeScratch = reinterpret_cast<int32_t*>(m_mem.data() + police);
        w.policeData = m_mem.data() + police + 0x14;
        w.radioEventBits = reinterpret_cast<const uint32_t*>(m_mem.data() + alloc(60 * 4));
        w.roadblocks = alloc(0x840);
        const uint32_t events = alloc(32 * 12 + 4);
        w.carEventFree = reinterpret_cast<uint32_t*>(m_mem.data() + events + 32 * 12);
        w.bustsToWin = 999;
        w.ticketsToLose = 3;    // not measured (set by the game's Hot Pursuit option)
        for (uint32_t& b : m_propPool) b = alloc(0x20);   // the Hot Pursuit barrier pool (6)
        w.propPool = m_propPool;
        w.propPoolCount = 6;
        w.bustViewMode = 0;
        w.heliCount = 0;        // no helicopter here
    }
    w.parkedCount = &m_parked;
    w.laneJitter = m_laneJitter;
    w.parkOffset = m_parkOffset;
    w.spawnOffset = m_spawnOffset;
    w.placeCar = placeCallback;
    w.host = this;
    w.hostCall = hostCallback;   // the spike strips; the other host functions (speech, car reset) do nothing here
    w.trafficHonk = "MBT";
    w.cars = m_carList.data();
    w.humanCars = m_humanList.data();

    // the tables of nfs4.exe (game folder: DATA/TRACKS/<track>/../../..)
    std::error_code ec;
    std::filesystem::path game = std::filesystem::canonical(frdPath, ec).parent_path().parent_path().parent_path().parent_path();   // links resolved
    std::filesystem::path exe = findFile(game, "nfs4.exe");
    m_fromGame = !exe.empty() && loadExeTables(exe.string());
    if (!m_fromGame)
    {
        std::fprintf(stderr, "Nfs4AiRace: nfs4.exe not found or not recognised in %s: neutral driver styles and surface factors\n", game.string().c_str());
        m_styles.assign(8 * 32, 0);
        for (int d = 0; d < 32; ++d) { m_styles[size_t(8 * d)] = 1; m_styles[size_t(8 * d + 1)] = 1; m_styles[size_t(8 * d + 2)] = 1; }
        m_catchUp.assign(4 * 8, 0.f);
        m_surfaceSpeed.assign(3 * 16, 1.f);
        m_surfaceGrip.assign(3 * 16, 1.f);
    }
    for (int k = 0; k < 8; ++k) w.hornPatterns[k] = m_hornPatterns[size_t(k)].empty() ? nullptr : m_hornPatterns[size_t(k)].c_str();
    w.driverStyles = m_styles.data();
    w.styleMin = 0; w.styleMax = 2;
    w.catchUp = m_catchUp.data() + 4 * 3;   // difficulty row 3 (of a single race)
    w.surfaceSpeed = m_surfaceSpeed.data();
    w.surfaceGrip = m_surfaceGrip.data();
    {   // the slice info: sections from nfs4.exe: the narrow classes for track ids 10..12, 14..16, 18
        const int t = w.trackId;
        const bool wide = !(t == 10 || t == 11 || t == 12 || t == 14 || t == 15 || t == 16 || t == 18);
        m_sliceInfo.assign(size_t(count), 0);
        nfs4AiBuildSliceInfo(m_sections.data(), int(m_sections.size() / 16), wide, m_slices.data(), count, m_sliceInfo.data());
        w.sliceInfo = m_sliceInfo.data();
    }
    w.skill = skill;
    w.blockMode = skill;   // the same global
    w.gameMode = 0;
    w.gameType = 0;
    w.ranking = true;
    initGlobals();
    return true;
}

void Nfs4AiRace::initGlobals()
{
    Nfs4AiWorld& w = m_w;
    // the step globals and the AI dynamics tuning (immediates of the original's code)
    static const struct { uint32_t off, bits; } tuning[] = {
        {0x00, 0x00000000}, {0x04, 0x00000000}, {0x08, 0x40400000}, {0x0c, 0x40a00000},
        {0x10, 0x42000000}, {0x14, 0x42180000}, {0x18, 0x40800000}, {0x1c, 0x40200000},
        {0x20, 0x3f4ccccd}, {0x24, 0x3f4ccccd}, {0x28, 0x40a00000}, {0x2c, 0x41b2cfdf},
        {0x30, 0x3e041893}, {0x34, 0x3c449ba6}, {0x3c, 0x42000000}, {0x40, 0x43700000},
        {0x44, 0x41e00000}, {0x48, 0x40800000}, {0x4c, 0x40c00000}, {0x50, 0x40000000},
        {0x54, 0x40a00000}, {0x5c, 0x3e19999a}, {0x60, 0x3da3d70a}, {0x68, 0x41800000},
        {0x6c, 0x42180000}, {0x70, 0x40400000}, {0x74, 0x40200000}, {0x78, 0x3fcccccd},
        {0x7c, 0x3f4ccccd}, {0x80, 0x41200000}, {0x88, 0x3c23d70a}, {0x8c, 0x3ca3d70a},
        {0x94, 0x42000000}, {0x98, 0x42200000}, {0x9c, 0x40c00000}, {0xa0, 0x40400000},
        {0xa4, 0x40400000}, {0xa8, 0x3f800000}, {0xac, 0x41200000}, {0xb4, 0x3e4ccccd},
        {0xb8, 0x3d23d70a}, {0xc0, 0x42000000}, {0xc4, 0x41200000}, {0xc8, 0x40a00000},
        {0xcc, 0x40400000}, {0xd0, 0x40400000}, {0xd4, 0x3e4ccccd}, {0xd8, 0x3f800000},
        {0xe0, 0x3e4ccccd}, {0xe4, 0x3d23d70a}, {0xe8, 0x00000000},
    };
    for (const auto& t : tuning) std::memcpy(reinterpret_cast<uint8_t*>(w.g.dt) + t.off, &t.bits, 4);
    // the race's speed scale by the skill, the lane widths 1 / (n / 4 m), the top planned speed, the side rule
    float scale = 1.0f;
    switch (m_skill) { case 0: scale = fromBits(0x3f547ae1); break; case 1: scale = fromBits(0x3f6147ae); break; case 2: scale = fromBits(0x3f733333); break; default: break; }
    w.trackSpeedScale = scale;
    float* inv = const_cast<float*>(w.laneInverse);
    inv[0] = 0.f;
    for (int n = 1; n < 80; ++n) inv[n] = float(1.0 / (double(n) * double(0.25f)));
    float top = 0.f;
    for (int s = 0; s < w.sliceCount; ++s) top = std::max(top, nfs4AiPlannedSpeed(w, s));
    w.brainF(0x138) = top;
    {   // the most traffic cars on the road and the range of a parked car's wait (brain calls), per track
        static const int maxActive[19] = {7, 7, 7, 7, 7, 7, 7, 0, 0, 0, 8, 6, 9, 5, 7, 6, 5, 5, 12};
        static const int wait[19] = {50, 40, 80, 80, 40, 30, 120, 100, 100, 100, 40, 120, 80, 100, 40, 120, 80, 80, 20};
        const bool known = w.trackId >= 0 && w.trackId < 19;
        w.maxActiveTraffic = known ? maxActive[w.trackId] : 7;
        w.parkTicksRange = (known ? wait[w.trackId] : 40) + (m_weather ? 200 : 0) + (m_night ? 400 : 0);
    }
    w.night = m_night;
    w.sideRuleOff = w.trackId == 7 || w.trackId == 8 || w.trackId == 9;   // the GT tracks
    w.sideRule = w.trackId == 0 || w.trackId == 5 ? -1 : 1;              // the Scottish and English tracks keep left
    // the racing line's lateral offsets from its lanes (with a margin of 2 m)
    if (w.racingLine)
    {
        float* line = const_cast<float*>(w.racingLine);
        for (int s = 0; s < w.sliceCount; ++s) line[s] = laneLateral(w, w.racingLanes[s] >> 4, s, 2.0f);
    }
}

void Nfs4AiRace::addCar(Nfs3Vehicle* vehicle, const CarSpec& spec, bool computer, int driver, int trafficModel, bool police)
{
    if (m_cars.size() >= kMaxCars || m_mem.empty()) return;
    Car c{vehicle, computer, alloc(kCar), alloc(kPerf), alloc(kDriver), alloc(kWait)};
    const size_t slot = m_cars.size();
    c.grid = int(slot);
    Nfs4Rec r = rec(c.rec), p = rec(c.perf), d = rec(c.driver);
    // the performance block (carp.txt)
    p.i(0xc) = spec.gearCount;
    p.i(0x14) = spec.shiftDelayTicks;
    for (size_t g = 0; g < 8 && g < spec.velocityToRpm.size(); ++g) p.f(0x98 + 4 * uint32_t(g)) = float(spec.velocityToRpm[g]);
    p.i(0x174) = int(spec.minRpm);
    p.i(0x178) = int(spec.redlineRpm);
    p.f(0x180) = float(spec.maxSpeed);
    p.f(0x184) = float(spec.frontDriveRatio);
    p.f(0x18c) = float(spec.brakeDecel);
    p.f(0x1fc) = float(spec.lateralGripMultiplier);
    auto item = [&](int n, float dflt) { const auto it = spec.raw.find(n); return it != spec.raw.end() && !it->second.empty() ? float(it->second[0]) : dflt; };
    p.f(0x200) = item(80, 1.0f);    // understeer gradient
    p.f(0x20c) = item(33, 0.5f);    // g transfer factor
    p.f(0x210) = float(spec.turningCircleRadius);
    for (int it = 67, k = 0; it <= 74; ++it)   // AI ACC0..7
    {
        const auto e = spec.raw.find(it);
        for (size_t n = 0; e != spec.raw.end() && n < e->second.size() && k < 112; ++n, ++k) p.f(0x2a4 + 4 * uint32_t(k)) = float(e->second[n]);
    }
    d.i(0x6c) = std::max(0, std::min(driver, 31));
    c.police = police && computer;
    c.traffic = trafficModel > 0 && !c.police;
    if (c.traffic || c.police) d.i(0x14) = trafficModel;
    // the car record as the race setup leaves it (values of a race of the original)
    r.i(0) = int(slot);
    r.b(4) = 1;
    r.b(6) = 1;
    r.f(0x20) = float(spec.mass);
    r.f(0x24) = float(1.0 / spec.mass);
    r.f(0x2c) = 0.98f;
    r.f(0x80) = 1.f;
    for (int k = 0; k < 3; ++k) r.f(0x90 + 4 * uint32_t(k)) = float(spec.halfSize[k]);
    r.i(0x1d8) = computer ? 1 : 13;
    r.i(0x1e8) = int(slot);
    r.i(0x1f4) = c.grid;
    r.u(0x1f8) = c.police ? 0x22 : c.traffic ? 0x12 : computer ? 0x0b : 0x05;
    r.u(0x218) = c.driver;
    r.i(0x210) = 256;
    r.i(0x2a4) = int(slot) + 1;
    r.u(0x474) = c.perf;
    r.i(0x4e0) = int(spec.minRpm);
    r.u(0x5a8) = c.traffic || c.police ? 0x10002 : 0x10000;   // traffic and police: a new car, parked by its first brain call
    r.u(0x5b4) = c.police ? 0u : c.wait;   // racers: their pursuit record; police: the chased racer's record, set by the chase start
    r.f(0x81c) = 1.f;
    nfs4AiHornInitSlot(m_w, r);
    m_cars.push_back(c);
    m_carList.push_back(c.rec);
    if (!computer) m_humanList.push_back(c.rec);
    if (c.traffic) m_trafficList.push_back(c.rec);
    else if (c.police) m_policeList.push_back(c.rec);
    else
    {   // 444xxx: the racers are watched by the traffic (car flag 4); the AI racers in
        m_racerList.push_back(c.rec);
        r.b(0x1f8) |= 4;
        if (computer) m_aiList.push_back(c.rec);
    }
    m_w.cars = m_carList.data();
    m_w.carCount = m_w.carsInRace = int(m_carList.size());
    m_w.racers = int(m_racerList.size());
    m_w.humanCars = m_humanList.data();
    m_w.humanCount = m_w.humanSlots = int(m_humanList.size());
    m_w.aiCars = m_aiList.data();
    m_w.aiCount = int(m_aiList.size());
    m_w.watched = m_racerList.data();
    m_w.watchedCount = int(m_racerList.size());
    m_w.trafficCars = m_trafficList.data();
    m_w.trafficCount = int(m_trafficList.size());
    m_w.racerCars = m_racerList.data();
    m_w.policeCars = m_policeList.data();
    m_w.policeCount = int(m_policeList.size());
    m_w.pursuedCars = m_racerList.data();
    m_w.pursuedCount = m_policeList.empty() ? 0 : int(m_racerList.size());
    m_w.humanSlotCars = m_humanList.data();
    if (!m_humanList.empty()) m_w.leader = m_w.startFollowTarget = m_w.viewCar = m_w.pursuitTarget = m_humanList.front();
    vehicle->setComputer(computer);
    if (computer) vehicle->setForceStep([this, slot] { forceStep(slot); });
    else if (slot == 0) vehicle->setBeforeTick([this] { tick(); });
}

void Nfs4AiRace::placeOnGrid()
{   /* as measured in the original (run 122, HILLS, 8 racers): slot k on slice n - 1 - 3 (count - 1 - k), the player (slot 0) at the
       back; even slots left, odd right of the centre by half the lane width + 0.5 m (lanes 4.0 m: 2.5, 4.5 m: 2.75); on the slice's
       centre along the road, facing the slice's forward vector */
    const int n = m_w.sliceCount, count = int(m_racerList.size());   // traffic waits parked (first brain call)
    if (n < 4 * count) return;
    for (int k = 0; k < count; ++k)
    {
        if (m_cars[size_t(k)].traffic) continue;
        const int back = 3 * (count - 1 - k);
        const int slice = m_w.reverse ? back % n : (n - 1 - back % n);
        const float* sl = reinterpret_cast<const float*>(m_slices.data() + size_t(slice) * 0x54);
        const glm::vec3 centre(sl[0], sl[1], sl[2]), up(sl[3], sl[4], sl[5]);
        glm::vec3 fwd(sl[6], sl[7], sl[8]), right = glm::normalize(glm::vec3(sl[9], sl[10], sl[11]));
        float x = (k & 1) ? sl[15] * 0.5f + 0.5f : -(sl[14] * 0.5f + 0.5f);
        if (m_w.reverse) { fwd = -fwd; x = -x; }   // reverse: not measured
        m_cars[size_t(k)].vehicle->placeGame(centre + right * x, glm::normalize(fwd), glm::normalize(up));
        m_cars[size_t(k)].slice = -1;
    }
    policeSetUp();
}

void Nfs4AiRace::policeSetUp()
{
    m_w.tick = m_tick;
    nfs4AiPoliceSetUp(m_w);
    nfs4AiCarEventInit(m_w);
    nfs4AiDispatchInit(m_w);
}

void Nfs4AiRace::setRaceStarted(bool started)
{
    if (started && !m_started) m_w.raceStartTick = m_tick;
    m_started = started;
}

int Nfs4AiRace::rank(size_t slot) const
{
    return slot < m_cars.size() ? *reinterpret_cast<const int32_t*>(m_mem.data() + m_cars[slot].rec + 0x2a4) : 0;
}

void Nfs4AiRace::writeRecord(Car& c)
{
    uint8_t t[kNfs3Record] = {};
    c.vehicle->writeAiRecord(t);
    Nfs4Rec r = rec(c.rec);
    auto copy = [&](uint32_t to, uint32_t from, uint32_t n) { std::memcpy(r.r + to, t + from, n); };
    copy(0x8, 0x98, 12);    // position
    copy(0x14, 0xa4, 12);   // velocity
    copy(0x34, 0xc0, 36);   // body axes (rows right, up, forward)
    copy(0x58, 0xe4, 12);   // angular velocity
    copy(0x80, 0x10c, 4);   // the up axis against the road's normal
    r.b(5) = t[0x8b];       // in the air
    uint16_t air; std::memcpy(&air, t + 0x164, 2);
    r.w(0x1a4) = air;
    const float* v = r.velocity();
    r.f(0x19c) = std::sqrt(dot3(v, v));
}

void Nfs4AiRace::trackPosition(Car& c)
{
    Nfs4AiWorld& w = m_w;
    Nfs4Rec r = rec(c.rec);
    const int n = w.sliceCount;
    const float* pos = r.position();
    auto sv = [&](int s, uint32_t o) { return reinterpret_cast<const float*>(m_slices.data() + size_t(s) * 0x54 + o); };
    auto ahead = [&](int s) { const float* ce = sv(s, 0); const float d[3] = {pos[0] - ce[0], pos[1] - ce[1], pos[2] - ce[2]}; return dot3(d, sv(s, 0x18)); };
    if (c.slice < 0)
    {   // the nearest slice
        float best = 1e30f;
        for (int s = 0; s < n; ++s)
        {
            const float* ce = sv(s, 0);
            const float d[3] = {pos[0] - ce[0], pos[1] - ce[1], pos[2] - ce[2]};
            if (dot3(d, d) < best) { best = dot3(d, d); c.slice = s; }
        }
        if (ahead(c.slice) < 0.f) c.slice = (c.slice + n - 1) % n;
        c.lap = c.slice > n / 2 ? -1 : 0;   // on the grid behind the line: the lap starts when it is crossed
    }
    for (int k = 0; k < 64 && ahead((c.slice + 1) % n) >= 0.f; ++k) { c.slice = (c.slice + 1) % n; if (c.slice == 0) ++c.lap; }
    for (int k = 0; k < 64 && ahead(c.slice) < 0.f; ++k) { if (c.slice == 0) --c.lap; c.slice = (c.slice + n - 1) % n; }
    const int s = c.slice, s1 = (s + 1) % n;
    r.slice() = s;
    // the road basis under the car (0xa4 right, 0xb0 up, 0xbc forward) and the centre line point (0xc8), between the two slices
    const float* c0 = sv(s, 0); const float* c1 = sv(s1, 0);
    const float d01[3] = {c1[0] - c0[0], c1[1] - c0[1], c1[2] - c0[2]};
    const float rel[3] = {pos[0] - c0[0], pos[1] - c0[1], pos[2] - c0[2]};
    const float len2 = dot3(d01, d01);
    const float f = len2 > 0.f ? std::min(1.f, std::max(0.f, dot3(rel, d01) / len2)) : 0.f;
    const uint32_t from[3] = {0x24, 0x0c, 0x18};
    for (int row = 0; row < 3; ++row)
    {
        float* o = r.v(0xa4 + 12 * uint32_t(row));
        for (int k = 0; k < 3; ++k) o[k] = sv(s, from[row])[k] + (sv(s1, from[row])[k] - sv(s, from[row])[k]) * f;
        normalise(o);
    }
    for (int k = 0; k < 3; ++k) r.f(0xc8 + 4 * uint32_t(k)) = c0[k] + d01[k] * f;
    const float* right = r.v(0xa4);
    const float* fwd = r.v(0xbc);
    // the car's half width across the road
    r.f(0x214) = float(std::fabs(double(dot3(right, r.axes()))) * r.f(0x90) + std::fabs(double(dot3(right, r.axes() + 3))) * r.f(0x94)
                       + std::fabs(double(dot3(right, r.axes() + 6))) * r.f(0x98));
    // the lateral position; the lane; the headings in 1/1024 turns: the speed along the road
    const float off[3] = {pos[0] - r.f(0xc8), pos[1] - r.f(0xcc), pos[2] - r.f(0xd0)};
    r.lateralPosition() = dot3(right, off);
    r.lane() = nfs4TrackLaneAt(w, s, r.lateralPosition());
    r.i(0x208) = headingOf(r.axes()[6], r.axes()[8]);
    r.i(0xd4) = headingOf(fwd[0], fwd[2]);
    r.f(0x820) = dot3(r.velocity(), fwd);
    r.trackSpeed() = std::fabs(r.f(0x820));
    r.i(0x554) = w.reverseRaw ^ (0.f >= dot3(r.axes() + 6, sv(s, 0x18)) ? 1 : 0);
}

void Nfs4AiRace::rankCars()
{   /* as in the original's records (runs 121 / 122): car+0xf4 the progress in slices (laps * n + slice, 0 on the grid before the
       line), car+0x2a4 the rank (1 leads), car+0x1f4 the place counted from the back (count - rank) */
    const int n = m_w.sliceCount, count = int(m_racerList.size());
    std::vector<std::pair<int, size_t>> order;
    for (size_t k = 0; k < m_cars.size(); ++k)
    {
        Car& c = m_cars[k];
        if (c.traffic || c.police) continue;
        const int raw = c.lap * n + (m_w.reverse ? (n - c.slice) % n : c.slice);   // negative on the grid behind the line
        const int progress = std::max(0, raw);
        Nfs4Rec r = rec(c.rec);
        r.i(0xf4) = progress;
        if (c.lap >= m_laps && r.i(0x2ac) != 3 && r.i(0x2ac) != 4)
        {   // finished: race state 3, the tick, car+0x46f; the brain goes to state 4 (roll out, stop)
            r.i(0x2ac) = 3;
            r.i(0x220) = m_tick;
            r.b(0x46f) = 1;
            c.finishedAt = m_tick;
        }
        order.push_back({c.finishedAt > 0 ? (1 << 30) - c.finishedAt : raw, k});   // finished racers first, in their order
    }
    std::stable_sort(order.begin(), order.end(), [](const auto& a, const auto& b) { return a.first > b.first; });
    for (size_t i = 0; i < order.size(); ++i)
    {
        Nfs4Rec r = rec(m_cars[order[i].second].rec);
        r.i(0x2a4) = int(i) + 1;
        r.i(0x1f4) = count - 1 - int(i);
    }
    m_w.leader = m_cars[order.front().second].rec;
}

void Nfs4AiRace::tick()
{
    m_tick += 2;
    m_w.tick = m_tick;
    m_w.raceRunning = m_started;
    for (Car& c : m_cars) { writeRecord(c); trackPosition(c); }
    for (Car& c : m_cars) spikeTick(c);
    rankCars();
    for (Car& c : m_cars)
    {
        if (!c.computer)
        {   // the human car's task: racing, pulled over and stopped by the police (the police see the player through car+0x69c)
            m_w.resetAhead = 0;
            if (m_started) nfs4AiHumanTask(m_w, rec(c.rec));
            if (m_w.resetAhead > 0) resetCar(c, m_w.resetAhead);
            // car+0x1f8 bit 1: the car follows the AI motion while the police pull it over
            const bool aiDriven = (rec(c.rec).b(0x1f8) & 2) != 0 && !std::getenv("L4S_PULLOVER_BRAKE");
            if (aiDriven != c.aiDriven)
            {
                const size_t slot = size_t(&c - m_cars.data());
                if (aiDriven) c.vehicle->setForceStep([this, slot] { forceStep(slot); });
                else c.vehicle->setForceStep(nullptr);
                c.aiDriven = aiDriven;
            }
            continue;
        }
        m_w.resetAhead = 0;
        if (c.traffic || c.police)
        {
            Nfs4Rec r = rec(c.rec);
            c.placed = false;
            const bool done = c.police ? nfs4AiPoliceTask(m_w, r) : nfs4AiTrafficTask(m_w, r);
            c.vehicle->setActive(r.b(4) != 0);
            if (c.placed)
            {   // set the speed along the road
                uint8_t t[kNfs3Record] = {};
                std::memcpy(t + 0xa4, r.r + 0x14, 12);
                std::memcpy(t + 0xe4, r.r + 0x58, 12);
                c.vehicle->readAiMotion(t);
            }
            if (!done)
            {
                static int told = 0;
                if (told++ < 10) std::fprintf(stderr, "Nfs4AiRace: %s car %d state %d not ported\n", c.police ? "police" : "traffic", r.i(0), r.i(c.police ? 0x6bc : 0x684));
                r.i(c.police ? 0x6bc : 0x684) = 1;
            }
            continue;
        }
        if (nfs4AiRacerTask(m_w, rec(c.rec))) continue;
        if (m_w.resetAhead > 0) { resetCar(c, m_w.resetAhead); continue; }
        {   // a state the port does not have yet (turn round, pull over, wait, restart, reset): back to racing
            static int told = 0;
            if (told++ < 10) std::fprintf(stderr, "Nfs4AiRace: car %d brain state %d not ported, back to state 1\n", rec(c.rec).i(0), rec(c.rec).i(0x688));
            rec(c.rec).i(0x688) = 1;
        }
    }
    if (std::getenv("L4S_AI_TRACE") && m_tick % 64 == 0)
    {
        std::printf("nfs4ai t %d", m_tick);
        for (Car& c : m_cars)
        {
            Nfs4Rec r = rec(c.rec);
            const float* sl = reinterpret_cast<const float*>(m_slices.data() + size_t(r.slice()) * 0x54);
            std::printf(" | s%d sl %d lap %d edge %.1f/%.1f v %.1f want %.1f lat %.2f->%.2f lane %d st %d rk %d", r.i(0), r.slice(), c.lap, -double(sl[12]), double(sl[13]), double(r.trackSpeed()), double(r.desiredSpeed()),
                        double(r.lateralPosition()), double(r.lateralTarget()), r.lane(), r.i(0x688), r.i(0x2a4));
            if (c.traffic) std::printf(" T gate %d task %d shown %d wait %d", r.i(0x5bc), r.i(0x684), r.b(4), r.i(0x5dc));
            if (c.police) std::printf(" P gate %d state %d shown %d chase %x siren %d", r.i(0x5bc), r.i(0x6bc), r.b(4), r.u(0x5b0), (r.b(0x6c4) & 0x10) != 0);
            if (!c.computer)
                std::printf(" H hs %d busted %d 1f8 %x 5a9 %x 69c %x 5b4 %x v824 %.1f over %.1f", r.i(0x688), r.u(0x5b4) ? rec(r.u(0x5b4)).i(0) : -1, unsigned(r.b(0x1f8)), unsigned(r.b(0x5a9)), unsigned(r.b(0x69c)), r.u(0x5b4), double(r.f(0x824)),
                            r.u(0x5b4) ? double(rec(r.u(0x5b4)).f(0x2c)) : 0.0);
        }
        std::printf("\n");
        std::fflush(stdout);
    }
}

void Nfs4AiRace::resetCar(Car& c, int ahead)
{   /* car_user_reset: the slice ahead slices on in the race direction; put the car on a lane of it that is
       free; standing. Here: the lane middles of the slice by their distance from the car's lateral position, the first with no other
       car within 8 m (not the original's search order) */
    Nfs4Rec r = rec(c.rec);
    const int n = m_w.sliceCount;
    const int from = c.slice < 0 ? 0 : c.slice;
    const int slice = ((from + (m_w.reverse ? -ahead : ahead)) % n + n) % n;
    if (!m_w.reverse && slice < from) ++c.lap;
    if (m_w.reverse && slice > from) ++c.lap;
    const float* sl = reinterpret_cast<const float*>(m_slices.data() + size_t(slice) * 0x54);
    int32_t lanesL, lanesR; std::memcpy(&lanesL, m_slices.data() + size_t(slice) * 0x54 + 0x44, 4); std::memcpy(&lanesR, m_slices.data() + size_t(slice) * 0x54 + 0x48, 4);
    const glm::vec3 centre(sl[0], sl[1], sl[2]), up(sl[3], sl[4], sl[5]), right = glm::normalize(glm::vec3(sl[9], sl[10], sl[11]));
    glm::vec3 fwd(sl[6], sl[7], sl[8]);
    if (m_w.reverse) fwd = -fwd;
    std::vector<float> lanes;
    for (int lane = 6 - lanesL; lane <= lanesR + 7; ++lane) lanes.push_back(laneLateral(m_w, lane, slice, std::max(r.f(0x90), 1.0f) + 0.3f));
    if (lanes.empty()) lanes.push_back(0.f);
    const float now = r.lateralPosition();
    std::stable_sort(lanes.begin(), lanes.end(), [now](float a, float b) { return std::fabs(a - now) < std::fabs(b - now); });
    float x = lanes.front();
    for (float cand : lanes)
    {
        const glm::vec3 at = centre + right * cand;
        bool free = true;
        for (const Car& o : m_cars)
        {
            if (&o == &c) continue;
            const float* p = rec(o.rec).position();
            if (glm::length(glm::vec3(p[0], p[1], p[2]) - at) < 8.f) { free = false; break; }
        }
        if (free) { x = cand; break; }
    }
    c.vehicle->placeGame(centre + right * x, glm::normalize(fwd), glm::normalize(up));
    c.slice = slice;
    writeRecord(c);
    trackPosition(c);
    r.i(0x6b8) = r.i(0xf4);   // the watchdog sees progress from here
    if (std::getenv("L4S_AI_TRACE")) std::printf("nfs4ai reset car %d to slice %d lateral %.2f\n", r.i(0), slice, double(x));
}

void Nfs4AiRace::forceStep(size_t slot)
{
    Car& c = m_cars[slot];
    writeRecord(c);   // after this tick's move task
    trackPosition(c);
    Nfs4Rec r = rec(c.rec);
    m_w.resetAhead = 0;
    const bool stepped = nfs4AiStep(m_w, r);
    if (!stepped && m_w.resetAhead > 0) { resetCar(c, m_w.resetAhead); return; }
    if (!stepped)
        for (uint32_t o : {0x14u, 0x58u}) std::memset(r.r + o, 0, 12);   // a police / special mode (not ported): no motion
    uint8_t t[kNfs3Record] = {};
    c.vehicle->writeAiRecord(t);
    auto copy = [&](uint32_t to, uint32_t from, uint32_t n) { std::memcpy(t + to, r.r + from, n); };
    copy(0xa4, 0x14, 12);    // velocity
    copy(0xe4, 0x58, 12);    // angular velocity
    copy(0x4ec, 0x434, 12);  // local velocity
    copy(0x4f8, 0x440, 12);  // local angular velocity
    copy(0x590, 0x4e0, 4);   // rpm
    c.vehicle->readAiResult(t);
}

Nfs4AiRace::Car* Nfs4AiRace::carOf(Nfs4Rec r)
{
    for (Car& c : m_cars) if (m_mem.data() + c.rec == r.r) return &c;
    return nullptr;
}

void Nfs4AiRace::placeCallback(const Nfs4AiWorld& w, Nfs4Rec car, int slice, const float offset[3], int reversed)
{   // onto the slice at the offset (across, up, along), at rest; the record follows the vehicle
    auto* self = static_cast<Nfs4AiRace*>(w.host);
    Car* c = self->carOf(car);
    if (!c) return;
    // in the virtual road's frame (TR.FRD slices: centre, up, forward, right), as resetCar
    const int n = w.sliceCount;
    slice = ((slice % n) + n) % n;
    const float* sl = reinterpret_cast<const float*>(self->m_slices.data() + size_t(slice) * 0x54);
    const glm::vec3 centre(sl[0], sl[1], sl[2]), up = glm::normalize(glm::vec3(sl[3], sl[4], sl[5]));
    const glm::vec3 fwd = glm::normalize(glm::vec3(sl[6], sl[7], sl[8])), right = glm::normalize(glm::vec3(sl[9], sl[10], sl[11]));
    c->vehicle->placeGame(centre + right * offset[0] + up * offset[1] + fwd * offset[2], reversed ? -fwd : fwd, up);
    c->slice = slice;
    c->placed = true;
    self->writeRecord(*c);
    self->trackPosition(*c);
}

uint32_t Nfs4AiRace::hostCallback(const Nfs4AiWorld& w, uint32_t address, uint32_t eax, uint32_t edx, uint32_t ebx, uint32_t ecx)
{
    auto* self = static_cast<Nfs4AiRace*>(w.host);
    if (address == 0x526b10) self->placeSpikeStrip(eax, int32_t(edx), int32_t(ebx), int32_t(ecx));
    else if (address == 0x526d90) self->spike(eax).i(0) = 0;   // the strip is gone
    if (std::getenv("L4S_SPIKE_TRACE") && (address == 0x526b10 || address == 0x526d90))   // L4S_SPIKE_TRACE: spike strips laid, cleared and hit
        std::printf("SPIKE host 0x%x index %u slice %d lane %d tick %d (now %d)\n", address, eax, int32_t(edx), int32_t(ebx), int32_t(ecx), w.tick);
    return 0;
}

float Nfs4AiRace::laneOffset(int slice, int lane) const
{   // the lane's centre across the slice (lanes 7 - left count .. 6 + right count; 6 / 7 next to the centre line)
    const uint8_t* sl = m_slices.data() + size_t(slice) * 0x54;
    float f[16]; std::memcpy(f, sl, 0x40);
    int32_t left, right; std::memcpy(&left, sl + 0x44, 4); std::memcpy(&right, sl + 0x48, 4);
    float off;
    if (lane == 6 - left || lane == right + 7)   // the outer lanes: 2 m in from the lane's inner edge
        off = lane < 7 ? float(double(-(6 - lane)) * double(f[14]) + -2.0) : float(double(lane - 7) * double(f[15]) + 2.0);
    else
        off = lane < 7 ? float(double(-(6 - lane)) * double(f[14]) - double(f[14]) * 0.5) : float(double(lane - 7) * double(f[15]) + double(f[15]) * 0.5);
    if (double(f[13]) + -2.0 < double(off)) off = float(double(f[13]) + -2.0);    // inside the edges (+0x34 right, +0x30 left) by 2 m
    if (-double(f[12]) + 2.0 > double(off)) off = float(-double(f[12]) + 2.0);
    return off;
}

glm::vec3 Nfs4AiRace::spikeEnd(int slice, int lane, bool side) const
{   // the lane centre +- 0.15 of the road's width along the slice's right axis (then puts it on the road: here the slice's plane)
    const uint8_t* sl = m_slices.data() + size_t(slice) * 0x54;
    float f[16]; std::memcpy(f, sl, 0x40);
    int32_t left, right; std::memcpy(&left, sl + 0x44, 4); std::memcpy(&right, sl + 0x48, 4);
    const glm::vec3 centre(f[0], f[1], f[2]), r(f[9], f[10], f[11]);
    glm::vec3 p = centre + r * laneOffset(slice, lane);
    const float half = float((double(left) * double(f[14]) + double(right) * double(f[15])) * 0.3);
    return p + r * ((side ? half : -half) * 0.5f);
}

void Nfs4AiRace::placeSpikeStrip(uint32_t index, int slice, int lane, int tick)
{   // +4 / +0x10 the ends 0.5 m up, +0x1c end B, +0x28 end A, +0x34 slice, +0x38 lane, +0x48 the sprite's repeat, +0x4c the start tick
    const int n = m_w.sliceCount;
    if (n <= 0) return;
    slice = ((slice % n) + n) % n;
    const uint8_t* sl = m_slices.data() + size_t(slice) * 0x54;
    float f[16]; std::memcpy(f, sl, 0x40);
    int32_t left, right; std::memcpy(&left, sl + 0x44, 4); std::memcpy(&right, sl + 0x48, 4);
    const float width = float((double(left) * double(f[14]) + double(right) * double(f[15])) * 0.3);
    const glm::vec3 a = spikeEnd(slice, lane, false), b = spikeEnd(slice, lane, true);
    Nfs4Rec s = spike(index);
    auto put = [&](uint32_t o, const glm::vec3& v) { s.f(o) = v.x; s.f(o + 4) = v.y; s.f(o + 8) = v.z; };
    put(0x28, a); put(0x1c, b);
    put(4, a + glm::vec3(0.f, 0.5f, 0.f)); put(0x10, b + glm::vec3(0.f, 0.5f, 0.f));
    s.i(0) = 1;
    s.f(0x48) = float(double(width) * 4.0);
    s.i(0x34) = slice; s.i(0x38) = lane; s.i(0x4c) = tick;
}

void Nfs4AiRace::spikeTick(Car& c)
{
    Nfs4Rec r = rec(c.rec);
    const bool trace = std::getenv("L4S_SPIKE_TRACE") != nullptr;
    /* upright (car+0x80 > 0.9), on the ground, a racer the police chase (car+0x1f8 bit 0, car+0x2ac not 3 / 4,
       its pursuit record car+0x5b4 started (tick > +0x38) and fast (+0x2c > 2) or flagged (+0x30 / +0x24)) */
    bool chased = false;
    if ((r.b(0x1f8) & 1) && r.i(0x2ac) != 3 && r.i(0x2ac) != 4 && r.u(0x5b4) != 0)
    {
        Nfs4Rec p = rec(r.u(0x5b4));
        chased = m_w.tick > p.i(0x38) && (p.i(0x2c) > 0x40000000 || p.i(0x30) != 0 || p.i(0x24) != 0);
    }
    const int n = m_w.sliceCount;
    static const int test = std::getenv("L4S_SPIKE_TEST") ? std::atoi(std::getenv("L4S_SPIKE_TEST")) : 0;
    if (test > 0 && !c.computer && n > 0)
    {   /* L4S_SPIKE_TEST=<n>: a test only: strip 7 n slices ahead of the human car on its lane (once after the start), and the
           human counts as chased */
        static bool laid = false;
        if (!laid && m_started && r.slice() > 0) { laid = true; placeSpikeStrip(7, r.slice() + test, r.lane(), m_w.tick + 0x40); }
        chased = true;
    }
    if (r.f(0x80) > 0.9f && r.w(0x1a4) == 0 && chased && n > 0)
    {   // the first armed strip within a slice whose quad meets the 1 m cube around a wheel (outcodes in the car's frame)
        const glm::vec3 pos(r.f(8), r.f(0xc), r.f(0x10));
        const glm::vec3 ax[3] = {glm::vec3(r.f(0x34), r.f(0x38), r.f(0x3c)), glm::vec3(r.f(0x40), r.f(0x44), r.f(0x48)), glm::vec3(r.f(0x4c), r.f(0x50), r.f(0x54))};
        const glm::vec3 half = c.vehicle->halfSize();
        static const float at[4][2] = {{-.75f, .5f}, {.75f, .5f}, {.75f, -.5f}, {-.75f, -.5f}};   // FL FR RR RL as wheelQueries
        for (uint32_t i = 0; i < 8; ++i)
        {
            Nfs4Rec s = spike(i);
            if (s.i(0) == 0 || m_w.tick < s.i(0x4c)) continue;
            const int sl = s.i(0x34), mine = r.slice();
            if (sl != (mine - 1 + n) % n && sl != mine && sl != (mine + 1) % n) continue;
            uint32_t bits = 0;
            for (int w = 0; w < 4; ++w)
            {
                const glm::vec3 wheel = pos - ax[1] * half.y + ax[0] * (at[w][0] * half.x) + ax[2] * (at[w][1] * half.z);
                uint32_t all = 0x3f;
                for (uint32_t k = 0; k < 4; ++k)
                {
                    const glm::vec3 d = glm::vec3(s.f(4 + 12 * k), s.f(8 + 12 * k), s.f(0xc + 12 * k)) - wheel;
                    uint32_t code = 0;
                    for (int a = 0; a < 3; ++a)
                    {
                        const float v = glm::dot(d, ax[a]);
                        if (v > 0.5f) code |= 2u << (2 * a);
                        if (v < -0.5f) code |= 1u << (2 * a);
                    }
                    all &= code;
                }
                if (all == 0) bits |= 1u << w;
            }
            if (!bits) continue;
            s.i(0) = 0;
            r.b(0x5a9) |= 1;                   // punctured: the AI and the police react (402xxx)
            r.u(0xa0c) |= bits;
            if (r.u(0x5b4) != 0)
            {   // the pursuit record goes to state 2 (the bust may follow) with the deadline tick + 0x280
                Nfs4Rec p = rec(r.u(0x5b4));
                p.i(0) = 2;
                p.i(8) = m_w.tick + 0x280;
            }
            if (trace) std::printf("SPIKE hit car %d strip %u wheels 0x%x tick %d pursuit %s\n", r.i(0), i, bits, m_w.tick, r.u(0x5b4) ? "-> 2" : "none");
            break;
        }
    }
    // without the puncture flag the tyres are whole again, else count the ticks since
    if (!(r.b(0x5a9) & 1)) { r.u(0xa0c) = 0; r.i(0xa10) = 0; }
    else ++r.i(0xa10);
    c.vehicle->setFlatTyres(r.u(0xa0c), r.i(0xa10));
}

std::vector<Nfs4AiRace::SpikeStrip> Nfs4AiRace::spikeStrips()
{
    std::vector<SpikeStrip> out;
    for (uint32_t i = 0; i < 8; ++i)
    {
        Nfs4Rec s = spike(i);
        if (s.i(0) == 0) continue;
        SpikeStrip st;
        st.index = int(i);
        st.repeat = s.f(0x48);
        st.shown = m_w.tick >= s.i(0x4c) || ((s.i(0x4c) - m_w.tick) & 0x10) == 0;
        for (uint32_t k = 0; k < 4; ++k) { st.corner[k][0] = -s.f(4 + 12 * k); st.corner[k][1] = s.f(8 + 12 * k); st.corner[k][2] = s.f(0xc + 12 * k); }
        out.push_back(st);
    }
    return out;
}

std::vector<Nfs4AiRace::Prop> Nfs4AiRace::props()
{
    std::vector<Prop> out;
    const int n = m_w.sliceCount;
    if (n <= 0 || m_w.roadblocks == 0) return out;
    auto slice = [&](int s) { return reinterpret_cast<const float*>(m_slices.data() + size_t(((s % n) + n) % n) * 0x54); };
    auto put = [](float* to, const glm::vec3& v) { to[0] = -v.x; to[1] = v.y; to[2] = v.z; };   // game -> viewer: x mirrored
    for (uint32_t k = 0; k < 4; ++k)
    {   // the flares of a roadblock in place (state 1)
        Nfs4Rec slot = rec(m_w.roadblocks + 0x210 * k);
        if (slot.i(0) != 1) continue;
        const float* sl = slice(slot.i(4));
        for (uint32_t i = 0; i < 3; ++i)
        {
            Nfs4Rec flare = rec(m_w.roadblocks + 0x210 * k + 0x2c + 0x9c * i);
            if (flare.i(4) == 0) continue;
            Prop p;
            p.index = int(k * 3 + i);
            put(p.pos, glm::vec3(flare.f(0x2c), flare.f(0x30), flare.f(0x34)));
            put(p.forward, glm::normalize(glm::vec3(sl[6], sl[7], sl[8])));
            put(p.up, glm::normalize(glm::vec3(sl[3], sl[4], sl[5])));
            out.push_back(p);
        }
    }
    for (int i = 0; i < 6; ++i)
    {   // the barriers in use: on their slice at the offset across, facing along the road
        Nfs4Rec b = rec(m_propPool[i]);
        if (b.b(4) == 0) continue;
        const float* sl = slice(b.i(8));
        const glm::vec3 centre(sl[0], sl[1], sl[2]), up = glm::normalize(glm::vec3(sl[3], sl[4], sl[5]));
        glm::vec3 fwd = glm::normalize(glm::vec3(sl[6], sl[7], sl[8]));
        const glm::vec3 right = glm::normalize(glm::vec3(sl[9], sl[10], sl[11]));
        if (b.i(0x10)) fwd = -fwd;
        Prop p;
        p.barrier = true;
        p.index = i;
        put(p.pos, centre + right * b.f(0xc));
        put(p.forward, fwd);
        put(p.up, up);
        out.push_back(p);
    }
    return out;
}

void Nfs4AiRace::setConditions(bool night, bool weather)
{
    m_night = night;
    m_weather = weather;
    if (!m_mem.empty()) initGlobals();
}

std::vector<Nfs4AiRace::TrafficModel> Nfs4AiRace::trafficModels(const std::string& trackFolder, int32_t raceSeed, int firstSlot, int count)
{
    std::vector<TrafficModel> out;
    const std::filesystem::path folder(trackFolder);
    const std::filesystem::path frd = findFile(folder, "TR.FRD");
    if (frd.empty()) return out;
    std::error_code ec;
    const std::filesystem::path game = std::filesystem::canonical(frd, ec).parent_path().parent_path().parent_path().parent_path();
    const std::filesystem::path exePath = findFile(game, "nfs4.exe");
    std::vector<uint8_t> exe;
    if (exePath.empty() || !readFile(exePath, exe)) return out;
    const auto at = exeReader(exe);
    const uint8_t* names = at(0x598e15, 14);
    if (!names || std::memcmp(names, "Hills\0Germany", 14) != 0) return out;
    // the track's list (a count, then model ids); the GT tracks have none
    static const uint32_t lists[19] = {0x5b9d60, 0x5b9d48, 0x5b9d70, 0x5b9d68, 0x5b9d50, 0x5b9d58, 0x5b9d78, 0, 0, 0,
                                       0x5b9d10, 0x5b9d20, 0x5b9d30, 0x5b9d38, 0x5b9d18, 0x5b9d20, 0x5b9d30, 0x5b9d40, 0x5b9d28};
    const int track = trackNumber(folder.filename().string());
    const uint8_t* list = track >= 0 && track < 19 && lists[track] ? at(lists[track], 8) : nullptr;
    const uint8_t* shuffle = at(0x5b9ac8, 256);
    if (!list || !shuffle || list[0] == 0) return out;
    const int n = list[0];
    std::vector<uint8_t> used(size_t(n), 0);
    for (int k = 0; k < count; ++k)
    {   // from the shuffle at the race seed + slot, the next entry used least
        int h = shuffle[size_t(((int64_t(raceSeed) + firstSlot + k) % 256 + 256) % 256)] % n;
        const int start = h;
        int level = 0;
        while (used[size_t(h)] > level) { h = (h + 1) % n; if (h == start) ++level; }
        ++used[size_t(h)];
        const int id = list[1 + h];
        uint32_t ptr = 0;   // the name of model id id
        if (const uint8_t* p = at(0x5b2d80 + 4 * uint32_t(id), 4)) std::memcpy(&ptr, p, 4);
        const uint8_t* name = ptr ? at(ptr, 1) : nullptr;
        if (!name) continue;
        std::string f(reinterpret_cast<const char*>(name));
        for (char& ch : f) ch = char(std::toupper(static_cast<unsigned char>(ch)));
        out.push_back({id, f});
    }
    return out;
}

} // namespace lib4speed::physics
