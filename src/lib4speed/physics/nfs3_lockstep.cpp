/* lib4speed physics test harness: load the complete state of the original's player car into our vehicle, run ONE tick, compare every field with the original's next tick.
 * Not used by the game. */
#include "nfs3_vehicle.h"
#include "car_memory.h"
#include "car_tick.h"
#include "lockstep.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace lib4speed {

namespace {
glm::vec3 mirrored(const glm::vec3& v) { return glm::vec3(-v.x, v.y, v.z); }
glm::vec3 vec(const physics::GameMemory& m, uint32_t a) { return glm::vec3(m.f32(a), m.f32(a + 4), m.f32(a + 8)); }

struct Tick { int n = 0, in[4] = {0, 0, 0, 0}; std::vector<std::pair<uint32_t, std::vector<uint8_t>>> blocks; };
bool readTick(std::FILE* f, Tick& t)
{
    int32_t count = 0;
    if (std::fread(&t.n, 4, 1, f) != 1 || std::fread(t.in, 4, 4, f) != 4 || std::fread(&count, 4, 1, f) != 1) return false;
    t.blocks.resize(size_t(count));
    for (auto& b : t.blocks)
    {
        uint32_t len = 0;
        if (std::fread(&b.first, 4, 1, f) != 1 || std::fread(&len, 4, 1, f) != 1 || len > 0x10000 || b.first + len > physics::kLockstepImage) return false;
        b.second.resize(len);
        if (std::fread(b.second.data(), 1, len, f) != len) return false;
    }
    return true;
}
void apply(const Tick& t, uint8_t* image) { for (const auto& b : t.blocks) std::memcpy(image + b.first, b.second.data(), b.second.size()); }
} // namespace

void Nfs3Vehicle::lockstepLoad(const physics::GameMemory& m, int n)
{
    const uint32_t car = physics::kLockstepCar;
    physics::CarParams unused = m_params;
    physics::loadCar(m, car, unused, m_world, m_state, nullptr);
    m_originG = vec(m, car + 0x98);
    for (int i = 0; i < 9; ++i) m_axes[i] = m.f32(car + 0xc0 + 4 * uint32_t(i));
    m_rotAccum = m.f32(car + 0x94); m_rotCounter = m.u8(car + 0x8c);
    viewFromAxes();
    m_pos = mirrored(m_originG) - m_up * m_half[1];
    m_quadCursor.slice = int(m.u32(car + 0x1c)); m_quadCursor.index = int(m.u32(car + 0x7c));
    for (int i = 0; i < 3; ++i) { m_planeNormal[i] = m.f32(car + 0x130 + 4 * uint32_t(i)); m_planePoint[i] = m.f32(car + 0x148 + 4 * uint32_t(i)); }
    for (int i = 0; i < 9; ++i) m_planeBasis[i] = m.f32(car + 0x124 + 4 * uint32_t(i));
    m_havePlane = true;
    m_planeQuad = m_quadCursor.slice * 1024 + m_quadCursor.index;
    m_groundGap = m.f32(car + 0x15c);
    m_airCounter = m.u16(car + 0x164);
    m_speedB8 = m.f32(car + 0xb8);
    m_gripTick = m.f32(car + 0x20c);
    m_resetTimer = m.i32(car + 0x8a0);
    m_cooldown = m.i32(car + 0x524);
    for (uint32_t i = 0; i < 4; ++i)
    {   // the wheel queries of the previous tick (sub_4299a0)
        const uint32_t q = car + 0x300 + 0x78 * i;
        m_wheelType[i] = -1;
        if (m.u32(q + 0x14) != 0 && m.u32(q + 0x18) != 0 && m_quads)
        {
            TrackQuads::Cursor c; c.slice = int(m.u32(q + 0x10)); c.index = int(m.u32(q + 0x70));
            m_wheelType[i] = m_quads->quad(c).flags & 0x3f;
        }
    }
    m_raceLaps = m.i32(0x6fd4b4);
    m_prevSlice = m.i32(car + 4);
    m_lap = m.i32(car + 0x204); m_lapBack = m.i32(car + 0x208);
    m_finished = (m.u8(car + 0x200) & 1) != 0 && m.u32(car + 0x2c4) == 3;
    m_ticks = n;
    m_tickBase = m.i32(0x7d3684) - 2 * n; m_tickStep = 2;
}

bool Nfs3Vehicle::replayLoad(const std::string& dumpFile, int n)
{
    std::FILE* f = std::fopen(dumpFile.c_str(), "rb");
    if (!f) return false;
    std::unique_ptr<uint8_t, void (*)(void*)> image(static_cast<uint8_t*>(std::calloc(1, physics::kLockstepImage)), std::free);
    Tick t;
    bool found = false;
    while (!found && readTick(f, t)) { apply(t, image.get()); found = t.n == n; }
    std::fclose(f);
    if (found) { m_knocked.clear(); lockstepLoad(physics::GameMemory{image.get()}, n); }
    return found;
}

/* the force step alone: pairs of dumps at its entry and right after it; state, world and parameters all taken from the original */
static void lockstepForce(const physics::CarParams& ours, const std::string& dumpFile)
{
    std::FILE* f = std::fopen(dumpFile.c_str(), "rb");
    if (!f) return;
    std::unique_ptr<uint8_t, void (*)(void*)> image(static_cast<uint8_t*>(std::calloc(1, physics::kLockstepImage)), std::free), after(static_cast<uint8_t*>(std::calloc(1, physics::kLockstepImage)), std::free);
    const physics::GameMemory m{image.get()}, mn{after.get()};
    const uint32_t car = physics::kLockstepCar;
    Tick a, b;
    int count = 0, bad = 0;
    std::map<std::string, int> fields;
    while (readTick(f, a) && readTick(f, b))
    {
        apply(a, image.get()); apply(b, after.get());
        physics::CarParams p = ours; physics::CarWorld w; physics::CarState c;
        physics::loadCar(m, car, p, w, c, nullptr);
        physics::stepCar(p, w, c);
        std::vector<uint8_t> out(image.get() + car, image.get() + car + 0x1000);
        std::vector<uint8_t> gravity(image.get() + 0x7a3a40, image.get() + 0x7a3a50);
        physics::storeCarState(m, car, c, w);
        bool same = true;
        for (const physics::StateField& s : physics::tickOutputFields())
            if (std::memcmp(image.get() + car + s.offset, after.get() + car + s.offset, s.size) != 0)
            {
                char label[40]; std::snprintf(label, sizeof(label), "%s@%x", s.name, s.offset);
                ++fields[label]; same = false;
                if (std::getenv("L4S_LOCKSTEP_TICK") && a.n == std::atoi(std::getenv("L4S_LOCKSTEP_TICK"))) std::printf("LF %d %-22s ours %.9g orig %.9g\n", a.n, label, double(m.f32(car + s.offset)), double(mn.f32(car + s.offset)));
            }
        std::memcpy(image.get() + car, out.data(), out.size());
        std::memcpy(image.get() + 0x7a3a40, gravity.data(), gravity.size());
        ++count; bad += !same;
        if (!same && std::getenv("L4S_LOCKSTEP_LIST")) std::printf("LFDIFF %d\n", a.n);
    }
    std::fclose(f);
    std::printf("force step: %d of %d calls differ\n", bad, count);
    for (const auto& [name, k] : fields) std::printf("  %-24s %d\n", name.c_str(), k);
}

void Nfs3Vehicle::lockstep(const std::string& dumpFile, int from, int to)
{
    if (std::getenv("L4S_LOCKSTEP_FORCE")) { lockstepForce(m_params, dumpFile); return; }
    std::FILE* f = std::fopen(dumpFile.c_str(), "rb");
    if (!f) { std::fprintf(stderr, "lockstep: cannot open %s\n", dumpFile.c_str()); return; }
    std::unique_ptr<uint8_t, void (*)(void*)> image(static_cast<uint8_t*>(std::calloc(1, physics::kLockstepImage)), std::free), next(static_cast<uint8_t*>(std::calloc(1, physics::kLockstepImage)), std::free);
    const physics::GameMemory m{image.get()}, mn{next.get()};
    const uint32_t car = physics::kLockstepCar;
    struct Stat { int count = 0, first = -1, worst = -1; double max = 0, ours = 0, orig = 0; };
    std::map<std::string, Stat> stats;
    Tick a, b;
    int ticks = 0, exact = 0;
    std::vector<std::string> differing;
    int listLeft = std::getenv("L4S_LOCKSTEP_LIST") ? std::atoi(std::getenv("L4S_LOCKSTEP_LIST")) : 0;
    const int listFrom = std::getenv("L4S_LOCKSTEP_FROM") ? std::atoi(std::getenv("L4S_LOCKSTEP_FROM")) : 1;
    const bool verbose = std::getenv("L4S_LOCKSTEP_TICK") != nullptr;
    const int only = verbose ? std::atoi(std::getenv("L4S_LOCKSTEP_TICK")) : -1;
    if (const char* pre = std::getenv("L4S_LOCKSTEP_PRE"))
    {   // compare what our tick hands to the force step with what the original's force step got (NFS3_FORCE_DUMP)
        auto records = std::make_shared<std::map<int, std::vector<uint8_t>>>();
        if (std::FILE* g = std::fopen(pre, "rb"))
        {
            std::unique_ptr<uint8_t, void (*)(void*)> img(static_cast<uint8_t*>(std::calloc(1, physics::kLockstepImage)), std::free);
            Tick t;
            while (readTick(g, t))
                if (!records->count(t.n))
                {   // the first record of a tick is the entry of the force step
                    apply(t, img.get());
                    physics::CarParams p = m_params; physics::CarWorld w{}; physics::CarState c{};
                    physics::loadCar({img.get()}, physics::kLockstepCar, p, w, c, nullptr);
                    std::vector<uint8_t> bytes(sizeof(w) + sizeof(c));
                    std::memcpy(bytes.data(), &w, sizeof(w)); std::memcpy(bytes.data() + sizeof(w), &c, sizeof(c));
                    (*records)[t.n] = bytes;
                }
            std::fclose(g);
        }
        m_beforeForce = [this, records](const physics::CarParams&, const physics::CarWorld& w, const physics::CarState& c) {
            const auto it = records->find(m_ticks);
            if (it == records->end() || !std::getenv("L4S_LOCKSTEP_TICK") || m_ticks != std::atoi(std::getenv("L4S_LOCKSTEP_TICK"))) return;
            std::vector<uint8_t> ours(sizeof(w) + sizeof(c));
            std::memcpy(ours.data(), &w, sizeof(w)); std::memcpy(ours.data() + sizeof(w), &c, sizeof(c));
            for (size_t i = 0; i + 4 <= ours.size(); i += 4)
                if (std::memcmp(&ours[i], &it->second[i], 4) != 0)
                {
                    float x, y; int u, v;
                    std::memcpy(&x, &ours[i], 4); std::memcpy(&y, &it->second[i], 4); std::memcpy(&u, &ours[i], 4); std::memcpy(&v, &it->second[i], 4);
                    std::printf("PRE %s+%zu ours %.9g (%d) orig %.9g (%d)\n", i < sizeof(w) ? "world" : "state", i < sizeof(w) ? i : i - sizeof(w), double(x), u, double(y), v);
                }
        };
    }
    /* the other cars: a NFS3_PAIR_DUMP of the same drive next to the memory dump (<name>.pairs): every record in which a later car tests against the player */
    std::multimap<int32_t, physics::CarBody> contacts;   // by the game counter
    {
        std::string pairs = dumpFile.substr(0, dumpFile.rfind('.')) + ".pairs";
        if (std::FILE* g = std::fopen(pairs.c_str(), "rb"))
        {
            int32_t head[6];
            while (std::fread(head, 4, 6, g) == 6)
            {
                std::map<uint32_t, std::vector<uint8_t>> blocks;
                for (int i = 0; i < head[5]; ++i)
                {
                    uint32_t h[2];
                    if (std::fread(h, 4, 2, g) != 2 || h[1] > 0x10000) break;
                    std::vector<uint8_t> d(h[1]);
                    if (std::fread(d.data(), 1, h[1], g) != h[1]) break;
                    blocks[h[0]] = std::move(d);
                }
                if (head[1] != 0 || uint32_t(head[3]) != car || !blocks.count(uint32_t(head[2])) || !blocks.count(0x7d3680)) continue;
                const uint8_t* d = blocks[uint32_t(head[2])].data();
                auto F = [d](size_t o) { float v; std::memcpy(&v, d + o, 4); return v; };
                auto V = [&F](size_t o) { return glm::vec3(F(o), F(o + 4), F(o + 8)); };
                physics::CarBody o;
                o.pos = V(0x98); o.vel = V(0xa4); o.angVel = V(0xe4); o.half = V(0x114);
                o.mass = F(0xb0); o.invMass = F(0xb4); o.inertiaScale = F(0x120); o.impulse = F(0x168);
                o.right = V(0xc0); o.up = V(0xcc); o.fwd = V(0xd8);
                int32_t counter; std::memcpy(&counter, blocks[0x7d3680].data() + 4, 4);
                contacts.emplace(counter, o);
            }
            std::fclose(g);
            std::printf("lockstep: %zu car pair records against the player from %s\n", contacts.size(), pairs.c_str());
        }
    }
    if (!readTick(f, a)) { std::fclose(f); return; }
    apply(a, image.get()); apply(a, next.get());
    if (std::getenv("L4S_LOCKSTEP_PARAMS"))
    {   // our parameters (from carp.txt) and the original's (from its memory), at full precision
        physics::CarParams orig = m_params; physics::CarWorld w; physics::CarState c;
        physics::loadCar(m, car, orig, w, c, nullptr);
        std::printf("== ours\n"); physics::dumpCarParams(m_params);
        std::printf("== orig\n"); physics::dumpCarParams(orig);
        std::printf("== end\n");
    }
    while (readTick(f, b))
    {
        apply(b, next.get());
        // a reset calls sub_4a08c0 a second time within the tick (sub_428d60 -> 4a0aa0): that record is not a tick of its own
        bool nested = false;
        while (mn.i32(0x7d3684) == m.i32(0x7d3684) && readTick(f, b)) { apply(b, next.get()); nested = true; }
        if (a.n >= from && a.n < to)
        {
            m_knocked.clear();
            lockstepLoad(m, a.n);
            for (auto [it, end] = contacts.equal_range(m.i32(0x7d3684)); it != end; ++it) queueCarContact(it->second);
            parityTick(b.in[0], b.in[1], b.in[2], b.in[3]);   // the controller record is read during the tick: the next dump shows the input this tick used
            ++ticks;
            bool same = true;
            differing.clear();
            auto cmp = [&](const std::string& name, double ours, double orig, double tolerance) {
                const double d = std::fabs(ours - orig);
                if (!(d > tolerance)) return;
                same = false;
                differing.push_back(name);
                Stat& s = stats[name];
                if (s.first < 0) s.first = a.n;
                ++s.count;
                if (d >= s.max) { s.max = d; s.worst = a.n; s.ours = ours; s.orig = orig; }
                if (a.n == only) std::printf("LS %d %-22s ours %.9g orig %.9g\n", a.n, name.c_str(), ours, orig);
            };
            auto cf = [&](const char* name, int i, float ours, uint32_t at) { const double o = mn.f32(at); cmp(std::string(name) + "." + std::to_string(i), ours, o, 0.0); };   // bit for bit
            for (int i = 0; i < 3; ++i)
            {
                cf("pos", i, m_originG[i], car + 0x98 + 4 * uint32_t(i));
                cf("planeNormal", i, m_planeNormal[i], car + 0x130 + 4 * uint32_t(i));
                cf("planePoint", i, m_planePoint[i], car + 0x148 + 4 * uint32_t(i));
                cf("half", i, m_half[i], car + 0x114 + 4 * uint32_t(i));
            }
            for (int i = 0; i < 9; ++i)
            {
                cf("axes", i, m_axes[i], car + 0xc0 + 4 * uint32_t(i));
                cf("planeBasis", i, m_planeBasis[i], car + 0x124 + 4 * uint32_t(i));
                const double o = m.f32(car + 0x190 + 4 * uint32_t(i));   // the frame this tick used was built at the end of the previous one
                if (!nested)   // a reset replaces the frame within the tick; the next tick checks the new one
                    cmp("frame." + std::to_string(i), m_state.matrix[i], o, 0.0);
            }
            cmp("flags188", m_underFlags, mn.u8(car + 0x188), 0.0);
            cmp("lap", m_lap, mn.i32(car + 0x204), 0.0); cmp("finished", m_finished, mn.u32(car + 0x2c4) == 3, 0.0);
            cf("rotAccum", 0, m_rotAccum, car + 0x94); cf("gap", 0, m_groundGap, car + 0x15c); cf("speedB8", 0, m_speedB8, car + 0xb8);
            cmp("rotCounter", m_rotCounter, mn.u8(car + 0x8c), 0); cmp("airCounter", m_airCounter, mn.u16(car + 0x164), 0);
            cmp("resetTimer", m_resetTimer, mn.i32(car + 0x8a0), 0); cmp("cooldown", m_cooldown, mn.i32(car + 0x524), 0);
            // every value a force tick writes, in the original's layout
            std::vector<uint8_t> out(image.get() + car, image.get() + car + 0x1000);
            std::vector<uint8_t> gravity(image.get() + 0x7a3a40, image.get() + 0x7a3a50);
            physics::storeCarState(m, car, m_state, m_world);
            std::map<std::string, int> seen;
            for (const physics::StateField& s : physics::tickOutputFields())
            {
                const uint32_t at = car + s.offset;
                char label[40]; std::snprintf(label, sizeof(label), "%s@%x", s.name, s.offset);
                if (s.size == 4 && std::string(s.name) != "int") cf(label, 0, m.f32(at), at);
                else if (s.size == 4) cmp(label, m.i32(at), mn.i32(at), 0);
                else if (s.size == 2) cmp(label, m.u16(at), mn.u16(at), 0);
                else cmp(label, m.u8(at), mn.u8(at), 0);
            }
            std::memcpy(image.get() + car, out.data(), out.size());
            std::memcpy(image.get() + 0x7a3a40, gravity.data(), gravity.size());
            exact += same;
            if (!same && listLeft > 0 && a.n >= listFrom)
            {
                --listLeft;
                std::printf("DIFF %d:", a.n);
                for (const std::string& d : differing) std::printf(" %s", d.c_str());
                std::printf("\n");
            }
        }
        a = b;
        apply(a, image.get());
    }
    std::fclose(f);
    std::printf("lockstep: %d ticks, %d identical (bit for bit)\n", ticks, exact);
    std::vector<std::pair<std::string, Stat>> list(stats.begin(), stats.end());
    std::sort(list.begin(), list.end(), [](const auto& x, const auto& y) { return x.second.first != y.second.first ? x.second.first < y.second.first : x.second.count > y.second.count; });
    for (const auto& [name, s] : list)
        std::printf("  %-24s differs in %4d ticks, first %4d, worst %.3g at %d (ours %.9g, orig %.9g)\n", name.c_str(), s.count, s.first, s.max, s.worst, s.ours, s.orig);
}

} // namespace lib4speed
