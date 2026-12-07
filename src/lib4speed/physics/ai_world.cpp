#include "ai_world.h"
#include "nfs3_vehicle.h"

#include <algorithm>
#include <cstdlib>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>

namespace lib4speed::physics {

namespace {
constexpr uint32_t kRecord = 0x9ac, kPerf = 0x500, kConfig = 0x6c, kState = 0x60;
constexpr size_t kMaxCars = 8;

bool readFile(const std::string& path, std::vector<uint8_t>& out)
{
    std::ifstream in(path, std::ios::binary);
    if (!in) return false;
    out.assign(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
    return true;
}

std::string findFile(const std::string& folder, const std::string& name)
{   // the game's files are upper or lower case
    for (std::string n : {name, [&] { std::string u = name; for (char& c : u) c = char(std::toupper(static_cast<unsigned char>(c))); return u; }()})
        if (std::ifstream(folder + "/" + n)) return folder + "/" + n;
    return {};
}
}

bool AiWorld::init(const std::string& trackFolder, int trackNumber, bool reverse, std::string& error)
{
    std::vector<uint8_t> col;
    std::string colPath;
    std::error_code ec;
    for (const auto& e : std::filesystem::directory_iterator(trackFolder, ec))
    {
        std::string ext = e.path().extension().string();
        for (char& ch : ext) ch = char(std::tolower(static_cast<unsigned char>(ch)));
        if (ext == ".col") { colPath = e.path().string(); break; }
    }
    if (colPath.empty() || !readFile(colPath, col) || col.size() < 32 || std::memcmp(col.data(), "COLL", 4) != 0) { error = "no COL file in " + trackFolder; return false; }
    // the virtual road is the last extra block of the COL file: size, id 15, record count, then 36 byte records
    uint32_t blocks; std::memcpy(&blocks, col.data() + 12, 4);
    if (blocks < 2 || blocks > 5) { error = "COL block table"; return false; }
    uint32_t at; std::memcpy(&at, col.data() + 16 + 4 * (blocks - 1), 4);
    at += 16;
    if (at + 8 > col.size()) { error = "COL virtual road"; return false; }
    uint32_t size; uint16_t id, count;
    std::memcpy(&size, col.data() + at, 4); std::memcpy(&id, col.data() + at + 4, 2); std::memcpy(&count, col.data() + at + 6, 2);
    if (id != 15 || size != 8 + 36u * count || at + size > col.size()) { error = "COL virtual road block"; return false; }
    m_slices.assign(col.begin() + at + 8, col.begin() + at + size);
    m_road.slices = m_slices.data();
    m_road.count = count;
    m_road.trackId = trackNumber;
    m_road.reverse = reverse;
    const std::string speeds = findFile(trackFolder, reverse ? "speedsr.bin" : "speedsf.bin");
    if (!speeds.empty()) readFile(speeds, m_road.speeds);   // without the file: 64 m/s everywhere, lane 7
    m_road.maxPlannedSpeed = maxPlannedSpeed(m_road);
    AiTuningOptions options;
    options.reverse = reverse;
    m_road.tuning = buildAiTrackTuning(options);

    m_mem.assign(0x100 + kMaxCars * (kRecord + kPerf + kConfig + kState + 4 * 16) + 0x1000, 0);   // + rounding of every block, the shared tables
    AiRace& race = m_road.race;
    race.scratch = m_mem.data() + alloc(0xf0);
    race.hornTable = m_mem.data() + alloc(4 * 0x38);
    race.hazards = m_mem.data() + alloc(8 * 0x50);
    race.restartCounts = reinterpret_cast<int32_t*>(m_mem.data() + alloc(8 * 5 * 4));
    race.randomState = &m_random;
    race.randomLast = &m_randomLast;
    race.crtSeed = &m_crtSeed;
    race.started = false;
    race.carBySlot = [this](int slot) { return m_mem.data() + m_cars[size_t(slot)].rec; };
    m_road.record = [this](uint32_t ref) { return ref ? m_mem.data() + ref : nullptr; };
    m_road.address = [this](const uint8_t* p) { return p ? uint32_t(p - m_mem.data()) : 0u; };
    m_road.resetCar = [this](uint8_t* rec) { if (Car* c = byRecord(rec)) c->vehicle->requestReset(); };
    m_road.tumble = [this](uint8_t* rec) {
        if (Car* c = byRecord(rec)) { c->vehicle->readAiResult(rec); c->vehicle->aiTumble(); c->vehicle->writeAiRecord(rec); }
    };
    return true;
}

uint32_t AiWorld::alloc(uint32_t bytes)
{
    const uint32_t at = m_used;
    m_used += (bytes + 15) & ~15u;
    if (m_used > m_mem.size()) { std::fprintf(stderr, "AiWorld: out of record memory\n"); std::abort(); }   // the size is fixed: records are referenced by pointer
    return at;
}

AiWorld::Car* AiWorld::byRecord(const uint8_t* rec)
{
    for (Car& c : m_cars)
        if (m_mem.data() + c.rec == rec) return &c;
    return nullptr;
}

void AiWorld::addCar(Nfs3Vehicle* vehicle, const CarSpec& spec, bool computer, int driver)
{
    if (m_cars.size() >= kMaxCars || m_mem.empty()) return;
    Car c{vehicle, computer, alloc(kRecord), alloc(kPerf), alloc(kConfig), alloc(kState)};
    const size_t slot = m_cars.size();
    AiCar r{m_mem.data() + c.rec}, p{m_mem.data() + c.perf}, cfg{m_mem.data() + c.config};
    // the car's performance record: the values the AI reads, from carp.txt
    p.i(0x10) = spec.shiftDelayTicks;
    for (size_t g = 0; g < 8 && g < spec.velocityToRpm.size(); ++g) p.f(0x94 + 4 * uint32_t(g)) = float(spec.velocityToRpm[g]);
    p.i(0x1c0) = int(spec.minRpm);
    p.i(0x1c4) = int(spec.redlineRpm);
    p.f(0x1c8) = p.f(0x1cc) = float(spec.maxSpeed);
    p.f(0x1d8) = float(spec.brakeDecel);
    p.f(0x248) = float(spec.lateralGripMultiplier);
    for (int item = 67, k = 0; item <= 74; ++item)   // AI ACC0..7: acceleration (m/s^2) per m/s of speed
    {
        const auto it = spec.raw.find(item);
        for (size_t n = 0; it != spec.raw.end() && n < it->second.size() && k < 112; ++n, ++k) p.f(0x2ec + 4 * uint32_t(k)) = float(it->second[n]);
    }
    cfg.i(0x30) = std::min(std::max(driver, 0), 13);
    // the car record as the race setup leaves it
    r.slot() = int(slot);
    r.i(0x1f4) = computer ? -1 : 0;
    r.category() = computer ? 0x0b : 0x05;
    r.i(0x220) = int32_t(c.config);
    r.i(0x528) = int32_t(c.perf);
    r.i(0x628) = int32_t(c.state);
    r.f(0x7bc) = 1.f;
    r.i(0x2bc) = int(slot);
    r.b(0x89) = 1;
    m_cars.push_back(c);
    AiRace& race = m_road.race;
    race.cars.push_back(m_mem.data() + c.rec);
    race.racers.push_back(m_mem.data() + c.rec);
    race.bySlice.push_back(m_mem.data() + c.rec);
    race.byProgress.push_back(m_mem.data() + c.rec);
    (computer ? race.opponents : race.humans).push_back(m_mem.data() + c.rec);
    race.humanCount = int(race.humans.size());
    race.playerCount = race.humanCount;
    vehicle->setComputer(computer);
    if (computer)
    {
        initSlotTable(m_road, r);   // from the race setup
        vehicle->setForceStep([this, slot] { forceStep(slot); });
        vehicle->setHitReaction([this, slot](int kind, float impulse, const Nfs3Vehicle* other, const float* normal) { hitReaction(slot, kind, impulse, other, normal); });
    }
    else if (slot == 0) vehicle->setBeforeTick([this] { tick(); });
}

void AiWorld::setRaceStarted(bool started)
{
    if (started && !m_road.race.started)   // the lap clocks start with the race
        for (Car& c : m_cars) AiCar{m_mem.data() + c.rec}.i(0x238) = m_tick;
    m_road.race.started = started;
}

void AiWorld::tick()
{
    m_tick += 2;
    AiRace& race = m_road.race;
    race.tick = m_tick;
    for (Car& c : m_cars) c.vehicle->writeAiRecord(m_mem.data() + c.rec);
    for (Car& c : m_cars)
    {
        const AiCar r{m_mem.data() + c.rec};
        trackPosition(m_road, r);
        updateProgress(m_road, r);
    }
    sortCars(m_road);   // the end of the track position task
    for (uint8_t* c : race.racers)   // the race statistics task (lap times, finish, progress for the ranking), then the ranking
        if (AiCar{c}.category() & 0x0c) raceStats(m_road, AiCar{c});
    rankCars(m_road);
    for (uint8_t* h : race.humans) updateLeader(race, AiCar{h});
    for (Car& c : m_cars)
        if (c.computer) brain(m_road, AiCar{m_mem.data() + c.rec});
    static const bool trace = std::getenv("L4S_AI_TRACE") != nullptr;
    if (trace && (m_tick & 127) == 0)
    {
        std::printf("AI t %d", m_tick);
        for (Car& c : m_cars)
        {
            const AiCar r{m_mem.data() + c.rec};
            std::printf(" | s%d sl %d pr %d v %.1f want %.1f lane %d st %d rk %d lap %d fin %d t %d", r.slot(), r.slice(), r.progress(), double(r.trackSpeed()), double(r.desiredSpeed()), r.lane(), r.i(0x6e0), r.i(0x2bc), r.i(0x204), r.i(0x2c4), r.i(0x238));
        }
        std::printf("\n");
        std::fflush(stdout);
    }
}

void AiWorld::hitReaction(size_t slot, int kind, float impulse, const Nfs3Vehicle* other, const float* normal)
{
    Car& c = m_cars[slot];
    uint8_t* rec = m_mem.data() + c.rec;
    c.vehicle->writeAiRecord(rec);
    const AiCar r{rec};
    r.f(0x168) = impulse;
    r.i(0x16c) = 0;
    for (const Car& o : m_cars)
        if (o.vehicle == other) r.i(0x16c) = int32_t(o.rec);
    if (kind == 0) objectHitReaction(m_road, r);
    else if (kind == 1) wallHitReaction(m_road, r, normal);
    else if (r.i(0x16c))
    {
        objectHitReaction(m_road, r);
        carHitReaction(m_road, r);
    }
}

void AiWorld::forceStep(size_t slot)
{
    Car& c = m_cars[slot];
    uint8_t* rec = m_mem.data() + c.rec;
    c.vehicle->writeAiRecord(rec);   // after this tick's move task
    AiStep step;
    aiStep(m_road, AiCar{rec}, step);
    c.vehicle->readAiResult(rec);
}

} // namespace lib4speed::physics
