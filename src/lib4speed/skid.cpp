#include "skid.h"

#include <algorithm>
#include <cmath>

namespace lib4speed {

void SkidMarks::reserve(Scene& scene, uint32_t quads)
{
    m_quads = quads;
    m_first = uint32_t(scene.vertices.size());
    Vertex blank{};
    blank.layer = 0x0100u << 16;
    m_pool.assign(size_t(quads) * 6, blank);
    scene.vertices.insert(scene.vertices.end(), m_pool.begin(), m_pool.end());
    DrawRange r;
    r.first = m_first;
    r.count = quads * 6;
    r.always = true;
    r.model = 0;
    scene.ranges.push_back(r);
    m_next = 0;
    m_dirtyFrom = m_dirtyTo = 0;
}

void SkidMarks::clear()
{
    Vertex blank{};
    blank.layer = 0x0100u << 16;
    std::fill(m_pool.begin(), m_pool.end(), blank);
    m_dirtyFrom = 0; m_dirtyTo = uint32_t(m_pool.size());
    for (Wheel& w : m_wheel) w.valid = false;
}

void SkidMarks::emit(const glm::vec3& a0, const glm::vec3& a1, const glm::vec3& b0, const glm::vec3& b1, const glm::vec3& up, float s0, float s1)
{
    if (m_quads == 0) return;
    const uint32_t base = m_next * 6;
    auto vtx = [&](const glm::vec3& p, float a) {
        Vertex v{};
        v.pos[0] = p.x; v.pos[1] = p.y; v.pos[2] = p.z;
        v.shade[0] = v.shade[1] = v.shade[2] = 0.f; v.shade[3] = a;
        v.normal[0] = up.x; v.normal[1] = up.y; v.normal[2] = up.z;
        v.layer = 0x0100u << 16;
        return v;
    };
    const Vertex q[6] = {vtx(a0, s0), vtx(a1, s0), vtx(b0, s1), vtx(a1, s0), vtx(b1, s1), vtx(b0, s1)};
    for (int i = 0; i < 6; ++i) m_pool[base + uint32_t(i)] = q[i];
    if (m_dirtyTo == m_dirtyFrom) { m_dirtyFrom = base; m_dirtyTo = base + 6; }
    else { m_dirtyFrom = std::min(m_dirtyFrom, base); m_dirtyTo = std::max(m_dirtyTo, base + 6); }
    m_next = (m_next + 1) % m_quads;
}

void SkidMarks::feed(int wheel, const glm::vec3& contact, const glm::vec3& up, bool marking, float strength, float width)
{
    Wheel& w = m_wheel[wheel & 3];
    if (!marking) { w.valid = false; return; }
    const glm::vec3 p = contact + up * 0.025f;
    if (!w.valid) { w.last = p; w.valid = true; w.lastSide = glm::vec3(0.f); w.lastStrength = strength; return; }
    const glm::vec3 d = p - w.last;
    const float len = glm::length(d);
    if (len < 0.3f) return;
    if (len > 4.f) { w.last = p; w.lastSide = glm::vec3(0.f); return; }   // teleport / respawn: no strip across the gap
    glm::vec3 side = glm::cross(up, d / len) * (width * 0.5f);
    if (glm::dot(w.lastSide, w.lastSide) < 1e-8f) w.lastSide = side;
    emit(w.last - w.lastSide, w.last + w.lastSide, p - side, p + side, up, w.lastStrength, strength);
    w.last = p; w.lastSide = side; w.lastStrength = strength;
}

void SkidMarks::upload(Backend& backend)
{
    if (m_dirtyTo > m_dirtyFrom)
    {
        backend.updateVertices(m_first + m_dirtyFrom, m_pool.data() + m_dirtyFrom, m_dirtyTo - m_dirtyFrom);
        m_dirtyFrom = m_dirtyTo = 0;
    }
}

} // namespace lib4speed
