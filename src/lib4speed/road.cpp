#include "road.h"

#include <algorithm>
#include <cmath>

namespace lib4speed {

void Road::set(std::vector<RoadPoint> points)
{
    m_points = std::move(points);
    m_loop = m_points.size() > 8 && glm::distance(m_points.front().position, m_points.back().position) < 25.f;
}

RoadSample Road::query(const glm::vec3& p, int hint) const
{
    RoadSample s;
    const int n = int(m_points.size());
    if (n == 0)
        return s;
    const auto wrap = [&](int i) { return m_loop ? ((i % n) + n) % n : std::min(std::max(i, 0), n - 1); };
    const auto d2 = [&](int i) { const glm::vec3 d = m_points[size_t(i)].position - p; return d.x * d.x + d.z * d.z; };
    int best = wrap(hint);
    float bestD = d2(best);
    for (int k = -24; k <= 24; ++k)   // local search first
    {
        const int i = wrap(hint + k);
        const float d = d2(i);
        if (d < bestD) { bestD = d; best = i; }
    }
    if (bestD > 60.f * 60.f)   // lost (respawn, jump): global search
        for (int i = 0; i < n; ++i)
        {
            const float d = d2(i);
            if (d < bestD) { bestD = d; best = i; }
        }
    // the segment: between `best` and the neighbour on the side of the point
    const RoadPoint& pb = m_points[size_t(best)];
    int a = best, b = wrap(best + 1);
    const glm::vec3 toP = p - pb.position;
    if (glm::dot(toP, pb.forward) < 0.f)
    {
        b = best;
        a = wrap(best - 1);
    }
    const RoadPoint& pa = m_points[size_t(a)];
    const RoadPoint& pn = m_points[size_t(b)];
    const glm::vec3 seg = pn.position - pa.position;
    const float len2 = std::max(glm::dot(seg, seg), 1e-4f);
    s.t = std::min(std::max(glm::dot(p - pa.position, seg) / len2, 0.f), 1.f);
    s.index = a;
    s.centre = glm::mix(pa.position, pn.position, s.t);
    s.forward = glm::normalize(glm::mix(pa.forward, pn.forward, s.t));
    s.up = glm::normalize(glm::mix(pa.up, pn.up, s.t));
    s.left = glm::normalize(glm::cross(s.up, s.forward));
    s.distLeft = glm::mix(pa.distLeft, pn.distLeft, s.t);
    s.distRight = glm::mix(pa.distRight, pn.distRight, s.t);
    s.lateral = glm::dot(p - s.centre, s.left);
    // the road plane through the centre point with the interpolated normal
    s.groundY = s.up.y > 0.2f ? s.centre.y - (s.up.x * (p.x - s.centre.x) + s.up.z * (p.z - s.centre.z)) / s.up.y : s.centre.y;
    return s;
}

} // namespace lib4speed
