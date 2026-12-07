/* lib4speed: tyre marks. A ring pool of translucent quads appended to the scene; the application feeds the four tyre contact points every frame and uploads the changed vertices. */
#pragma once
#include "backend.h"
#include "scene.h"

#include <glm/glm.hpp>

#include <vector>

namespace lib4speed {

class SkidMarks {
public:
    /* reserves the pool in the scene (before the upload) */
    void reserve(Scene& scene, uint32_t quads = 6000);
    /* one tyre: contact point, ground normal, whether it marks the road and how strongly (0..1) */
    void feed(int wheel, const glm::vec3& contact, const glm::vec3& up, bool marking, float strength, float width);
    /* uploads what changed since the last call */
    void upload(Backend& backend);
    void clear();

private:
    struct Wheel { glm::vec3 last{0.f}; glm::vec3 lastSide{0.f}; bool valid = false; float lastStrength = 0.f; };
    Wheel m_wheel[4];
    std::vector<Vertex> m_pool;
    uint32_t m_first = 0, m_quads = 0, m_next = 0;
    uint32_t m_dirtyFrom = 0, m_dirtyTo = 0;
    void emit(const glm::vec3& a0, const glm::vec3& a1, const glm::vec3& b0, const glm::vec3& b1, const glm::vec3& up, float s0, float s1);
};

} // namespace lib4speed
