/* lib4speed: particles like NFS III's (dust, gravel, spray, tyre smoke, sparks). The types come from the original's table (14 records
 * 0x80 bytes in nfs3.exe, physics::OriginalData::particleTypes), the sprites SP01..SP13 (night SN01..SN13) from gamedata/render/pc/sfx.fsh.
 * Simulation like the original: a pool of 600 (a free one or the one closest to its end), creates one,
 * throws them from a wheel, moves them at 64 Hz (drag, gravity, swirl, spin, growth and colour fade every other tick).
 * Drawn as camera facing quads (half size = the particle's size in metres, additive for the types with flag 1, streaks
 * from the previous position for the types with the streak flag). Coordinates: the viewer's (y up). */
#pragma once
#include "backend.h"
#include "scene.h"

#include <glm/glm.hpp>

#include <cstdint>
#include <vector>

namespace lib4speed {

class Particles {
public:
    static constexpr int kPool = 600;
    /* reserves the vertex pool in the scene (before the upload) */
    void reserve(Scene& scene);
    bool enabled() const { return m_enabled; }
    /* a wheel throws particles of `type` at `pos`; carVel = the car's velocity, right = the car's right axis,
       leftSide = wheel 0 or 3 (the side direction and the spin turn round), rear = wheel 2 or 3, speed = car+0xb8, tick = the car's 32 Hz tick */
    void emitWheel(int type, const glm::vec3& pos, const glm::vec3& carVel, const glm::vec3& right, bool leftSide, float speed, int tick, bool raining);
    /* advances to `dt` seconds later (64 Hz steps like the original) */
    void step(float dt);
    /* writes the quads facing the camera and uploads them */
    void upload(Backend& backend, const glm::vec3& camPos, const glm::vec3& camRight, const glm::vec3& camUp, bool night);
    void clear();
    int detail = 0;   // 0 all, 1 half, 2 none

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
    uint32_t m_layer[2][14] = {};   // texture layers of SPnn / SNnn (0 = none)
    float m_uvMax[2][14][2] = {};
};

} // namespace lib4speed
