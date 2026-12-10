#include "ground.h"

#include <algorithm>
#include <cmath>

namespace lib4speed {

void Ground::build(const std::vector<float>& triangles, const std::vector<float>& normals, const std::vector<uint8_t>& surfaces, const std::vector<float>& origins)
{
    m_tris = triangles;
    m_origins = origins.size() * 3 == triangles.size() ? origins : std::vector<float>();
    m_surface = surfaces.size() * 9 == triangles.size() ? surfaces : std::vector<uint8_t>();
    m_normals = normals.size() * 3 == triangles.size() ? normals : std::vector<float>();   // 3 floats per triangle = 9 floats per triangle / 3
    const size_t n = m_tris.size() / 9;
    if (!n)
        return;
    float minX = 1e30f, minZ = 1e30f, maxX = -1e30f, maxZ = -1e30f;
    for (size_t i = 0; i < n * 3; ++i)
    {
        minX = std::min(minX, m_tris[i * 3]); maxX = std::max(maxX, m_tris[i * 3]);
        minZ = std::min(minZ, m_tris[i * 3 + 2]); maxZ = std::max(maxZ, m_tris[i * 3 + 2]);
    }
    m_minX = minX; m_minZ = minZ;
    m_nx = int((maxX - minX) / m_cell) + 1;
    m_nz = int((maxZ - minZ) / m_cell) + 1;
    m_grid.assign(size_t(m_nx) * size_t(m_nz), {});
    for (size_t t = 0; t < n; ++t)
    {
        const float* v = &m_tris[t * 9];
        const float x0 = std::min({v[0], v[3], v[6]}), x1 = std::max({v[0], v[3], v[6]});
        const float z0 = std::min({v[2], v[5], v[8]}), z1 = std::max({v[2], v[5], v[8]});
        const int cx0 = std::max(0, int((x0 - m_minX) / m_cell)), cx1 = std::min(m_nx - 1, int((x1 - m_minX) / m_cell));
        const int cz0 = std::max(0, int((z0 - m_minZ) / m_cell)), cz1 = std::min(m_nz - 1, int((z1 - m_minZ) / m_cell));
        for (int cz = cz0; cz <= cz1; ++cz)
            for (int cx = cx0; cx <= cx1; ++cx)
                m_grid[size_t(cz) * size_t(m_nx) + size_t(cx)].push_back(unsigned(t));
    }
}

int Ground::roadKind(float x, float z, float yHint, float stepUp) const
{   // the same triangle choice as query(): the highest one under (x, z) at most stepUp above yHint
    if (m_grid.empty() || m_kind.empty())
        return -1;
    const int cx = int(std::floor((x - m_minX) / m_cell)), cz = int(std::floor((z - m_minZ) / m_cell));
    if (cx < 0 || cz < 0 || cx >= m_nx || cz >= m_nz)
        return -1;
    int kind = -1;
    float best = -1e30f;
    for (unsigned t : m_grid[size_t(cz) * size_t(m_nx) + size_t(cx)])
    {
        const float* v = &m_tris[size_t(t) * 9];
        const float d = (v[5] - v[8]) * (v[0] - v[6]) + (v[6] - v[3]) * (v[2] - v[8]);
        if (std::fabs(d) < 1e-9f)
            continue;
        const float a = ((v[5] - v[8]) * (x - v[6]) + (v[6] - v[3]) * (z - v[8])) / d;
        const float b = ((v[8] - v[2]) * (x - v[6]) + (v[0] - v[6]) * (z - v[8])) / d;
        const float c = 1.f - a - b;
        if (a < -1e-4f || b < -1e-4f || c < -1e-4f)
            continue;
        const float h = a * v[1] + b * v[4] + c * v[7];
        if (h > yHint + stepUp || h <= best)
            continue;
        best = h;
        kind = m_kind[size_t(t)] != 255 ? int(m_kind[size_t(t)]) : -1;
    }
    return kind;
}

bool Ground::query(float x, float z, float yHint, float stepUp, float& y, glm::vec3& normal, int* surface, glm::vec3* origin, glm::vec3* geo) const
{
    if (m_grid.empty())
        return false;
    const int cx = int(std::floor((x - m_minX) / m_cell)), cz = int(std::floor((z - m_minZ) / m_cell));
    if (cx < 0 || cz < 0 || cx >= m_nx || cz >= m_nz)
        return false;
    bool found = false;
    float best = -1e30f;
    for (unsigned t : m_grid[size_t(cz) * size_t(m_nx) + size_t(cx)])
    {
        const float* v = &m_tris[size_t(t) * 9];
        // barycentric coordinates in the xz plane
        const float d = (v[5] - v[8]) * (v[0] - v[6]) + (v[6] - v[3]) * (v[2] - v[8]);
        if (std::fabs(d) < 1e-9f)
            continue;
        const float a = ((v[5] - v[8]) * (x - v[6]) + (v[6] - v[3]) * (z - v[8])) / d;
        const float b = ((v[8] - v[2]) * (x - v[6]) + (v[0] - v[6]) * (z - v[8])) / d;
        const float c = 1.f - a - b;
        if (a < -1e-4f || b < -1e-4f || c < -1e-4f)
            continue;
        const float h = a * v[1] + b * v[4] + c * v[7];
        if (h > yHint + stepUp || h <= best)
            continue;
        best = h;
        found = true;
        if (origin) { if (!m_origins.empty() && (m_normals.empty() || m_normals[size_t(t) * 3] != 0.f || m_normals[size_t(t) * 3 + 1] != 0.f || m_normals[size_t(t) * 3 + 2] != 0.f)) *origin = glm::vec3(m_origins[size_t(t) * 3], m_origins[size_t(t) * 3 + 1], m_origins[size_t(t) * 3 + 2]); else *origin = glm::vec3(x, h, z); }
        if (surface) *surface = (!m_surface.empty() && m_surface[size_t(t)] != 255) ? int(m_surface[size_t(t)]) : -1;
        const glm::vec3 e1(v[3] - v[0], v[4] - v[1], v[5] - v[2]), e2(v[6] - v[0], v[7] - v[1], v[8] - v[2]);
        glm::vec3 n = glm::cross(e2, e1);
        if (geo && glm::length(n) > 1e-9f) { const glm::vec3 gn = glm::normalize(n); *geo = gn.y < 0.f ? -gn : gn; }
        if (!m_normals.empty() && (m_normals[size_t(t) * 3] != 0.f || m_normals[size_t(t) * 3 + 1] != 0.f || m_normals[size_t(t) * 3 + 2] != 0.f))
            normal = glm::vec3(m_normals[size_t(t) * 3], m_normals[size_t(t) * 3 + 1], m_normals[size_t(t) * 3 + 2]);   // the original's stored plane normal
        else if (glm::length(n) > 1e-9f)
        {
            n = glm::normalize(n);
            normal = n.y < 0.f ? -n : n;
        }
    }
    if (found)
        y = best;
    return found;
}

} // namespace lib4speed

#include <cstdio>
namespace lib4speed {
void Ground::dumpNear(float x, float z, float r) const
{
    for (size_t t = 0; t + 8 < m_tris.size(); t += 9)
    {
        bool near = false;
        for (int k = 0; k < 3; ++k)
            if (std::fabs(m_tris[t + 3 * size_t(k)] - x) < r && std::fabs(m_tris[t + 3 * size_t(k) + 2] - z) < r) near = true;
        if (near)
            std::printf("TRI %zu  %.4f %.4f %.4f | %.4f %.4f %.4f | %.4f %.4f %.4f\n", t / 9, double(m_tris[t]), double(m_tris[t + 1]), double(m_tris[t + 2]), double(m_tris[t + 3]), double(m_tris[t + 4]), double(m_tris[t + 5]), double(m_tris[t + 6]), double(m_tris[t + 7]), double(m_tris[t + 8]));
    }
}
} // namespace lib4speed
