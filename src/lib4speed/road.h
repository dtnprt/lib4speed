/* lib4speed: the virtual road of an NFS III track (one point every ~6 m with height, normal, direction and the distance to the walls) as ground and boundary for the cars. */
#pragma once
#include <glm/glm.hpp>
#include <vector>

namespace lib4speed {

struct RoadPoint {
    glm::vec3 position, forward, up;
    float distLeft = 20, distRight = 20;   // distance from the centre line to the left / right wall
};

struct RoadSample {
    int index = 0;            // the road point before the car
    float t = 0;              // 0..1 towards the next point
    glm::vec3 centre, forward, up, left;
    float distLeft = 20, distRight = 20;
    float lateral = 0;        // signed distance of the query point from the centre line, positive = left
    float groundY = 0;        // road height under the query point
};

class Road {
public:
    void set(std::vector<RoadPoint> points);
    bool empty() const { return m_points.empty(); }
    size_t size() const { return m_points.size(); }
    bool loop() const { return m_loop; }
    const RoadPoint& point(size_t i) const { return m_points[i % m_points.size()]; }
    /* finds the road around `p` (searching near `hint` first); the result's index is a good hint for the next call */
    RoadSample query(const glm::vec3& p, int hint) const;

private:
    std::vector<RoadPoint> m_points;
    bool m_loop = false;
};

} // namespace lib4speed
