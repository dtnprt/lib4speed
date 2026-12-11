/* lib4speed: particles like NFS III's (dust, gravel, spray, tyre smoke, sparks). The types come from the original's table (14 records
 * 0x80 bytes in nfs3.exe, physics::OriginalData::particleTypes), the sprites SP01..SP13 (night SN01..SN13) from gamedata/render/pc/sfx.fsh.
 * Simulation like the original: a pool of 600 (a free one or the one closest to its end), creates one,
 * throws them from a wheel, moves them at 64 Hz (drag, gravity, swirl, spin, growth and colour fade every other tick).
 * Drawn as camera facing quads (half size = the particle's size in metres, additive for the types with flag 1, streaks
 * from the previous position for the types with the streak flag). Coordinates: the viewer's (y up).
 * NFS4 (nfs4.exe) is the same system: its 16 type records (table, 0x90 bytes) are NFS III's with one
 * leading int (the type's own number) and 12 more bytes at the end, every field 4 bytes further on; setNfs4Types takes them. */
#pragma once
#include "backend.h"
#include "scene.h"

#include <glm/glm.hpp>

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace lib4speed {

class Particles {
public:
    static constexpr int kPool = 600;
    /* reserves the vertex pool in the scene (before the upload) */
    void reserve(Scene& scene);
    /* NFS4: the type table of nfs4.exe found in the game folder above DATA/TRACKS/<name>; false (NFS III types stay) without it */
    bool setNfs4Types(const std::string& trackFolder);
    bool enabled() const { return m_enabled; }
    /* a wheel throws particles of `type` at `pos`; carVel = the car's velocity, right = the car's right axis,
       leftSide = wheel 0 or 3 (the side direction and the spin turn round), rear = wheel 2 or 3, speed = car+0xb8, tick = the car's 32 Hz tick */
    /* front: NFS4 (with the NFS4 types) throws half as much from the front wheels, from a tick further back */
    void emitWheel(int type, const glm::vec3& pos, const glm::vec3& carVel, const glm::vec3& right, bool leftSide, float speed, int tick, bool raining, bool front = false);
    /* NFS4: one particle of `type` at `pos` (wall, object and car hits); the spin turns a random way. Type 10 not in the rain */
    void emitAt(int type, const glm::vec3& pos, int tick, bool raining);
    /* NFS4: the spark shower of a hit at `pos`: type 3, its count (fewer below 20 m/s), along the car's velocity and away
       from the car's centre, inheriting the car's velocity +-3 m/s, a random scale 0.75..1 and the life cut by up to a half */
    void emitSparks(const glm::vec3& pos, const glm::vec3& carPos, const glm::vec3& carVel, float speed, int tick);
    /* NFS4 car shadows: one textured quad per car on the ground, drawn with the particles (alpha blended) */
    struct Shadow { glm::vec3 centre, right, forward, normal; float halfX, halfZ, alpha; };
    static constexpr int kShadows = 16;
    void setShadows(const std::vector<Shadow>& shadows) { m_shadows = shadows; if (m_shadows.size() > size_t(kShadows)) m_shadows.resize(kShadows); m_dirty = true; }
    /* NFS4 police spike strips: an upright quad (corners: top A, top B, B, A) with the spike sprite repeated `repeat`
       times from A to B; drawn like the shadows. Each spike is its own quad (the sprite sits in a padded texture layer) */
    struct Strip { glm::vec3 corner[4]; float repeat; };
    static constexpr int kSpikes = 160;
    void setSpikeStrips(const std::vector<Strip>& strips) { m_strips = strips; m_dirty = true; }
    /* advances to `dt` seconds later (64 Hz steps like the original) */
    void step(float dt);
    /* writes the quads facing the camera and uploads them */
    void upload(Backend& backend, const glm::vec3& camPos, const glm::vec3& camRight, const glm::vec3& camUp, bool night);
    void clear();
    int detail = 0;   // 0 all, 1 half, 2 none
    float pixelPerDistance = 0.f;   // the height of a screen pixel at 1 m (2 tan(fov / 2) / pixels); 0: no minimum width

private:
    struct Particle {
        int life = 0, type = 0, maxLife = 1;
        glm::vec3 pos{0.f}, vel{0.f}, prev{0.f};
        float size = 0.f, size0 = 0.f, grow = 0.f;
        float angle = 0.f, spin = 0.f;
        float swirl = 0.f, swirlSpeed = 0.f, swirlRadius = 0.f, swirlGrow = 0.f;
        uint8_t colour[4] = {};   // B G R A like the original
        bool odd = false;         // +0x7d: skipped at the half detail
    };
    Particle* spawn(int type, const glm::vec3& pos, float scale, const glm::vec3& dir, const glm::vec3& side, const glm::vec3& halfVel, int tick);
    float random();
    std::vector<Particle> m_pool = std::vector<Particle>(kPool);
    std::vector<Vertex> m_vertices;
    uint32_t m_first = 0;
    bool m_enabled = false, m_dirty = false;
    float m_clock = 0.f;
    uint32_t m_ticks = 0;     // the 64 Hz counter
    uint32_t m_rng = 0x1234567u;
    uint32_t m_layer[2][kParticleTypes] = {};   // texture layers of SPnn / SNnn (0 = none)
    float m_uvMax[2][kParticleTypes][2] = {};
    std::vector<std::array<uint8_t, 0x80>> m_types;
    std::vector<Shadow> m_shadows;
    std::vector<Strip> m_strips;
    uint32_t m_spikeLayer = 0;
    float m_spikeUv[2] = {};
    uint32_t m_shadowLayer = 0;
    float m_shadowUv[2] = {};   // the type records in NFS III's layout; empty: NFS III's from nfs3.exe
    struct TypeView { const uint8_t* b; float f(int o) const; int32_t i(int o) const; uint8_t u8(int o) const { return b[o]; } };
    TypeView typeOf(int t) const;
    int typeCount() const { return m_types.empty() ? 14 : int(m_types.size()); }
};

} // namespace lib4speed
