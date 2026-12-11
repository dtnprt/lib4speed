#include "particles.h"
#include "physics/original_data.h"

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace lib4speed {

namespace {


constexpr uint32_t kParticleFlag = 0x0200u;   // vertex flag: a particle quad (textured, vertex colour with alpha)
constexpr uint32_t kAdditiveFlag = 0x8000u;

} // namespace

float Particles::TypeView::f(int o) const { float v; std::memcpy(&v, b + o, 4); return v; }
int32_t Particles::TypeView::i(int o) const { int32_t v; std::memcpy(&v, b + o, 4); return v; }

Particles::TypeView Particles::typeOf(int t) const
{
    if (m_types.empty()) return {physics::originalData().particleTypes[std::min(std::max(t, 0), 13)]};
    return {m_types[size_t(std::min(std::max(t, 0), int(m_types.size()) - 1))].data()};
}

bool Particles::setNfs4Types(const std::string& trackFolder)
{
    namespace fs = std::filesystem;
    std::error_code ec;
    const fs::path game = fs::canonical(fs::path(trackFolder), ec).parent_path().parent_path().parent_path();
    fs::path exe;
    for (const auto& e : fs::directory_iterator(game, ec))
    {
        std::string n = e.path().filename().string();
        for (char& ch : n) ch = char(std::tolower(static_cast<unsigned char>(ch)));
        if (n == "nfs4.exe") exe = e.path();
    }
    if (exe.empty()) return false;
    std::ifstream f(exe, std::ios::binary);
    std::vector<uint8_t> img((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    if (img.size() < 0x400) return false;
    uint32_t pe; std::memcpy(&pe, img.data() + 0x3c, 4);
    if (size_t(pe) + 0x200 > img.size() || std::memcmp(img.data() + pe, "PE\0\0", 4) != 0) return false;
    uint16_t sections, optSize; std::memcpy(&sections, img.data() + pe + 6, 2); std::memcpy(&optSize, img.data() + pe + 20, 2);
    uint32_t imageBase; std::memcpy(&imageBase, img.data() + pe + 24 + 28, 4);
    auto at = [&](uint32_t address, size_t bytes) -> const uint8_t* {
        for (uint16_t s = 0; s < sections; ++s)
        {
            const uint8_t* hd = img.data() + pe + 24 + optSize + 40 * s;
            uint32_t va, rawSize, raw; std::memcpy(&va, hd + 12, 4); std::memcpy(&rawSize, hd + 16, 4); std::memcpy(&raw, hd + 20, 4);
            va += imageBase;
            if (raw != 0 && address >= va && address + bytes <= va + rawSize && raw + (address - va) + bytes <= img.size()) return img.data() + raw + (address - va);
        }
        return nullptr;
    };
    const uint8_t* names = at(0x598e15, 14);   // the track names: the nfs4.exe these addresses were taken from
    const uint8_t* table = at(0x5bf310, size_t(kParticleTypes) * 0x90);
    if (!names || std::memcmp(names, "Hills\0Germany", 14) != 0 || !table) return false;
    m_types.assign(size_t(kParticleTypes), {});
    for (int t = 0; t < kParticleTypes; ++t) std::memcpy(m_types[size_t(t)].data(), table + 0x90 * size_t(t) + 4, 0x80);
    return true;
}

float Particles::random()
{
    m_rng = m_rng * 1664525u + 1013904223u;
    return float(m_rng >> 8) * (1.f / 16777216.f);   // 0..1
}

void Particles::reserve(Scene& scene)
{
    m_enabled = false;
    for (int t = 0; t < typeCount(); ++t) if (typeOf(t).i(4) > 0) m_enabled = true;   // without the game's table there is nothing to throw
    std::memcpy(m_layer, scene.particleLayer, sizeof(m_layer));
    std::memcpy(m_uvMax, scene.particleUv, sizeof(m_uvMax));
    m_shadowLayer = scene.shadowLayer;
    m_shadowUv[0] = scene.shadowUv[0]; m_shadowUv[1] = scene.shadowUv[1];
    if (m_shadowLayer) m_enabled = true;
    m_first = uint32_t(scene.vertices.size());
    Vertex blank{};
    m_vertices.assign(size_t(kPool + kShadows) * 6, blank);
    scene.vertices.insert(scene.vertices.end(), m_vertices.begin(), m_vertices.end());
    DrawRange r;
    r.first = m_first;
    r.count = uint32_t(kPool + kShadows) * 6;
    r.always = true;
    scene.ranges.push_back(r);
}

void Particles::clear()
{
    for (Particle& p : m_pool) p.life = 0;
    m_dirty = true;
}

Particles::Particle* Particles::spawn(int type, const glm::vec3& pos, float scale, const glm::vec3& dir, const glm::vec3& side, const glm::vec3& halfVel, int tick)
{

    const TypeView T = typeOf(type);
    const int half = tick;   // >> 1: the 32 Hz tick
    const int rate = T.i(8);
    const bool odd = half % (2 * rate + 2) == 0;
    if (detail == 2 || (detail == 1 && odd)) return nullptr;
    if (half % (rate + 1) != 0) return nullptr;   // the type's rate: every (rate + 1)th tick
    // a free slot, else the one with the least life left
    Particle* p = nullptr;
    for (Particle& c : m_pool)
    {
        if (c.life == 0) { p = &c; break; }
        if (!p || c.life < p->life) p = &c;
    }
    p->type = type;
    p->life = p->maxLife = std::max(1, T.i(4));
    p->odd = odd;
    p->pos = p->prev = pos;
    const float spread = T.f(0x1c);
    const float up = T.f(0x10) * ((random() - 0.5f) * spread + 1.f);
    const float along = T.f(0x14) * ((random() - 0.5f) * spread + 1.f);
    const float across = T.f(0x18) * ((random() - 0.5f) * spread + 1.f);
    p->vel = dir * (along * scale) + side * (across * scale) + halfVel * T.f(0x34);
    p->vel.y += up * scale;
    p->size0 = p->size = T.f(0x40) + random() * (T.f(0x40) * T.f(0x48));
    p->grow = T.f(0x44) * scale;
    p->angle = random();
    p->spin = T.f(0x30) * scale;
    p->swirl = random();
    p->swirlSpeed = T.f(0x20);
    p->swirlRadius = T.f(0x24);
    p->swirlGrow = T.f(0x28);
    for (int k = 0; k < 4; ++k)
    {
        p->colour[k] = T.u8(0x4c + k);
        if (const uint8_t r = T.u8(0x54 + k)) p->colour[k] = uint8_t(p->colour[k] - uint8_t(std::lrint(random() * float(r))));
    }
    if (p->vel == glm::vec3(0.f)) p->life = 0;
    m_dirty = true;
    return p;
}

void Particles::emitWheel(int type, const glm::vec3& pos, const glm::vec3& carVel, const glm::vec3& right, bool leftSide, float speed, int tick, bool raining)
{

    if (!m_enabled || type <= 0 || type >= typeCount()) return;
    if (type == 10 && raining) return;
    const TypeView T = typeOf(type);
    float scale = 1.f;
    if (T.f(0xc) != 0.f) scale = std::min(std::fabs(speed) / T.f(0xc), 1.f);
    const float len = glm::length(carVel);
    const glm::vec3 dir = len > 0.f ? carVel / len : glm::vec3(0.f);
    const glm::vec3 side = leftSide ? -right : right;
    const float sign = leftSide ? -1.f : 1.f;
    for (int n = 0; n < T.i(0); ++n)
        if (Particle* p = spawn(type, pos, scale, dir, side, carVel * 0.5f, tick))
            p->spin *= sign;
}

void Particles::emitAt(int type, const glm::vec3& pos, int tick, bool raining)
{
    // scale 1, no direction, no car velocity: only the type's upward speed moves it
    if (!m_enabled || type <= 0 || type >= typeCount()) return;
    if (type == 10 && raining) return;   // & 1
    const float sign = (random() < 0.5f) ? 1.f : -1.f;   // rand & 1
    if (Particle* p = spawn(type, pos, 1.f, glm::vec3(0.f), glm::vec3(0.f), glm::vec3(0.f), tick)) p->spin *= sign;
}

void Particles::emitSparks(const glm::vec3& pos, const glm::vec3& carPos, const glm::vec3& carVel, float speed, int tick)
{

    constexpr int kSparks = 3;
    if (!m_enabled || kSparks >= typeCount()) return;
    const TypeView T = typeOf(kSparks);
    int count = T.i(0);
    if (speed < 20.f) count = int(std::lrint(float(count) * speed / 20.f));
    const float vl = glm::length(carVel);
    const glm::vec3 dir = vl > 0.f ? carVel / vl : glm::vec3(0.f);
    glm::vec3 away = pos - carPos;
    if (glm::length(away) > 0.f) away = glm::normalize(away);
    for (int n = 0; n < count; ++n)
    {
        // the car's velocity with +-3 m/s on every axis goes in as the inherited velocity (times the type's 0.5)
        const glm::vec3 vel = carVel + glm::vec3(random() * 6.f - 3.f, random() * 6.f - 3.f, random() * 6.f - 3.f);
        const float scale = random() * 0.25f + 0.75f;
        Particle* p = spawn(kSparks, pos, scale, dir, away, vel, tick);
        if (!p) continue;
        m_rng = m_rng * 1664525u + 1013904223u;
        p->life -= int((m_rng >> 8) % uint32_t(std::max(1, p->life / 2)));   // rand % (life / 2)
    }
}

void Particles::step(float dt)
{
    if (!m_enabled) return;
    m_clock += std::min(dt, 0.25f);
    while (m_clock >= 1.f / 64.f)
    {
        m_clock -= 1.f / 64.f;
        ++m_ticks;
        const bool full = (m_ticks & 1) != 0;   // everything but the motion every other tick
        for (Particle& p : m_pool)
        {
            if (p.life == 0) continue;
            p.prev = p.pos;
            if (full)
            {
                const TypeView T = typeOf(p.type);
                const float drag = T.f(0x38);
                const float age = float(p.maxLife - p.life) / float(p.maxLife);
                if (p.swirlSpeed != 0.f)
                {   // a drift in a circle that widens
                    p.vel.x += std::cos(p.swirl) * p.swirlRadius;
                    p.vel.z += std::sin(p.swirl) * p.swirlRadius;
                    p.swirlGrow *= drag;
                    p.swirlSpeed *= drag;
                    p.swirlRadius += p.swirlGrow;
                    p.swirl += p.swirlSpeed;
                }
                if (p.spin != 0.f)
                {
                    if (T.i(0x3c) != 0)
                    {   // flutter: turns back beyond a quarter radian
                        const float a = std::fabs(p.spin);
                        if (p.angle > 0.25f) p.spin = -a;
                        else if (p.angle < -0.25f) p.spin = a;
                    }
                    p.angle += p.spin;
                    p.spin *= drag;
                }
                p.size = p.grow * age + p.size0;
                if ((m_ticks & 2) != 0 && T.i(0x50) != 0)
                    for (int k = 0; k < 4; ++k)
                        p.colour[k] = uint8_t(T.u8(0x4c + k) - uint8_t(std::lrint(float(T.u8(0x50 + k)) * age)));
                p.vel.x *= drag;
                p.vel.z *= drag;
                p.vel.y = (p.vel.y + T.f(0x2c)) * drag;
                --p.life;
                if (p.colour[3] == 0) p.life = 0;
            }
            p.pos += p.vel * (1.f / 64.f);
        }
        m_dirty = true;
    }
}

void Particles::upload(Backend& backend, const glm::vec3& camPos, const glm::vec3& camRight, const glm::vec3& camUp, bool night)
{
    if (!m_enabled || !m_dirty) return;
    m_dirty = false;
    Vertex blank{};
    for (int i = 0; i < kPool; ++i)
    {
        const Particle& p = m_pool[size_t(i)];
        Vertex* q = &m_vertices[size_t(i) * 6];
        const int sheet = night && m_layer[1][p.type] ? 1 : 0;
        const TypeView T = typeOf(p.type);
        if (p.life == 0 || !m_layer[sheet][p.type] || (detail == 1 && p.odd) || glm::distance(p.pos, camPos) > std::max(T.f(0x60), 1.f))
        {
            for (int k = 0; k < 6; ++k) q[k] = blank;
            continue;
        }
        const float u = m_uvMax[sheet][p.type][0], v = m_uvMax[sheet][p.type][1];
        const uint32_t flags = kParticleFlag | ((T.i(0x58) & 1) ? kAdditiveFlag : 0u);
        glm::vec3 c[4];
        if (T.u8(0x5c) && glm::distance(p.prev, p.pos) > 1e-4f)
        {   // a streak from where it was a tick before (sparks)
            const glm::vec3 d = p.pos - p.prev;
            glm::vec3 w = glm::cross(d, p.pos - camPos);
            // NFS4 draws streaks on the screen with a half width of 0.5..1 pixel: at least half a pixel here
            const float half = std::max(p.size, 0.5f * pixelPerDistance * glm::distance(p.pos, camPos));
            w = glm::length(w) > 1e-6f ? glm::normalize(w) * half : camUp * half;
            const glm::vec3 tail = p.pos - d * 3.f;
            c[0] = tail - w; c[1] = tail + w; c[2] = p.pos + w; c[3] = p.pos - w;
        }
        else
        {
            const float cs = std::cos(p.angle), sn = std::sin(p.angle);
            const glm::vec3 r = (camRight * cs + camUp * sn) * p.size, up = (camUp * cs - camRight * sn) * p.size;
            c[0] = p.pos - r - up; c[1] = p.pos + r - up; c[2] = p.pos + r + up; c[3] = p.pos - r + up;
        }
        const float uv[4][2] = {{0.f, v}, {u, v}, {u, 0.f}, {0.f, 0.f}};
        auto vtx = [&](int k) {
            Vertex x{};
            x.pos[0] = c[k].x; x.pos[1] = c[k].y; x.pos[2] = c[k].z;
            x.uv[0] = uv[k][0]; x.uv[1] = uv[k][1];
            x.shade[0] = float(p.colour[2]) / 255.f;   // B G R A -> r g b a
            x.shade[1] = float(p.colour[1]) / 255.f;
            x.shade[2] = float(p.colour[0]) / 255.f;
            x.shade[3] = float(p.colour[3]) / 255.f;
            x.normal[1] = 1.f;
            x.layer = (flags << 16) | (m_layer[sheet][p.type] & 0xFFFFu);
            if (std::getenv("L4S_PARTICLE_DEBUG")) { x.layer = kParticleFlag << 16; x.shade[0] = 1.f; x.shade[1] = x.shade[2] = 0.f; x.shade[3] = 1.f; }
            return x;
        };
        q[0] = vtx(0); q[1] = vtx(1); q[2] = vtx(2); q[3] = vtx(0); q[4] = vtx(2); q[5] = vtx(3);
    }
    for (int i = 0; i < kShadows; ++i)
    {   // the car shadows after the particles
        Vertex* q = &m_vertices[size_t(kPool + i) * 6];
        if (size_t(i) >= m_shadows.size() || !m_shadowLayer) { for (int k = 0; k < 6; ++k) q[k] = blank; continue; }
        const Shadow& s = m_shadows[size_t(i)];
        const glm::vec3 base = s.centre + s.normal * 0.04f;   // just above the road
        const glm::vec3 c[4] = {base - s.right * s.halfX - s.forward * s.halfZ, base + s.right * s.halfX - s.forward * s.halfZ,
                                base + s.right * s.halfX + s.forward * s.halfZ, base - s.right * s.halfX + s.forward * s.halfZ};
        const float u = m_shadowUv[0], v = m_shadowUv[1];
        const float uv[4][2] = {{0.f, v}, {u, v}, {u, 0.f}, {0.f, 0.f}};
        auto vtx = [&](int k) {
            Vertex x{};
            x.pos[0] = c[k].x; x.pos[1] = c[k].y; x.pos[2] = c[k].z;
            x.uv[0] = uv[k][0]; x.uv[1] = uv[k][1];
            x.shade[0] = x.shade[1] = x.shade[2] = 1.f; x.shade[3] = s.alpha;
            x.normal[1] = 1.f;
            x.layer = ((kParticleFlag | 0x2000u) << 16) | (m_shadowLayer & 0xFFFFu);   // 0x2000: a shadow (fog fades it)
            return x;
        };
        q[0] = vtx(0); q[1] = vtx(1); q[2] = vtx(2); q[3] = vtx(0); q[4] = vtx(2); q[5] = vtx(3);
    }
    backend.updateVertices(m_first, m_vertices.data(), uint32_t(m_vertices.size()));
    if (std::getenv("L4S_PARTICLE_TRACE") && (m_ticks & 63) == 0)
    {
        int live = 0, drawn = 0;
        for (int i = 0; i < kPool; ++i) { live += m_pool[size_t(i)].life != 0; drawn += m_vertices[size_t(i) * 6].layer != 0; }
        std::printf("PARTICLES live %d drawn %d layer1 %u enabled %d cam %.1f %.1f %.1f shadows %zu layer %u\n", live, drawn, m_layer[0][1], int(m_enabled), double(camPos.x), double(camPos.y), double(camPos.z), m_shadows.size(), m_shadowLayer);
        for (size_t si = 0; si < m_shadows.size(); ++si) std::printf("  shadow %zu at %.2f %.2f %.2f half %.2f %.2f alpha %.2f\n", si, double(m_shadows[si].centre.x), double(m_shadows[si].centre.y), double(m_shadows[si].centre.z), double(m_shadows[si].halfX), double(m_shadows[si].halfZ), double(m_shadows[si].alpha));
        for (const Particle& p : m_pool) if (p.life) { std::printf("  first type %d pos %.1f %.1f %.1f size %.2f col %02x%02x%02x%02x life %d\n", p.type, double(p.pos.x), double(p.pos.y), double(p.pos.z), double(p.size), p.colour[0], p.colour[1], p.colour[2], p.colour[3], p.life); break; }
    }
}

} // namespace lib4speed
