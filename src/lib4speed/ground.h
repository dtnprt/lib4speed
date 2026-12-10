/* lib4speed: the drivable surface of a track (triangles of the road and terrain polygons) with a height lookup, so cars can drive up the hills beside the road. */
#pragma once
#include <glm/glm.hpp>
#include <cstdint>
#include <vector>

namespace lib4speed {

class Ground {
public:
    void build(const std::vector<float>& triangles, const std::vector<float>& normals = {}, const std::vector<uint8_t>& surfaces = {}, const std::vector<float>& origins = {});   // normals: 3 floats per triangle, 0 0 0 = compute from the vertices
    bool empty() const { return m_tris.empty(); }
    /* height of the surface under (x, z): the highest surface that is at most `stepUp` above `yHint` (so a car does not jump onto a bridge or a tunnel roof above it); false when there is none */
    bool query(float x, float z, float yHint, float stepUp, float& y, glm::vec3& normal, int* surface = nullptr, glm::vec3* origin = nullptr, glm::vec3* geo = nullptr) const;   // origin: the plane's point of the polygon (only with a stored normal)   // geo: the triangle's geometric normal (up); surface: the polygon's type (0..63) or -1 when unknown
    size_t triangleCount() const { return m_tris.size() / 9; }
    /* NFS4: the road kind per triangle (car+0x1d8: HS polyVroadData flags[4] & 0x1f, 255 = unknown), and the kind of the surface query() would pick (-1: none) */
    void setRoadKinds(const std::vector<uint8_t>& kinds) { m_kind = kinds.size() * 9 == m_tris.size() ? kinds : std::vector<uint8_t>(); }
    int roadKind(float x, float z, float yHint, float stepUp) const;
    /* debug: prints the triangles that have a vertex within r of (x, z) (viewer coordinates) */
    void dumpNear(float x, float z, float r) const;

private:
    float cellOf(float v) const { return v; }
    std::vector<float> m_tris, m_normals;
    std::vector<uint8_t> m_surface, m_kind;
    std::vector<float> m_origins;
    float m_minX = 0, m_minZ = 0, m_cell = 8.f;
    int m_nx = 0, m_nz = 0;
    std::vector<std::vector<unsigned>> m_grid;
};

} // namespace lib4speed
