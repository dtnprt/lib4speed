#include "rigid_contact.h"
#include "x87.h"

#include <algorithm>
#include <cmath>

namespace lib4speed::physics {

float applyImpulse(ContactBody& b, glm::vec3 J, const glm::vec3& r, float scale)
{
    if (b.mass * 5.f < glm::length(J))
        J *= 0.75f;                                  // [0x5537ac]
    glm::vec3 rh = r;
    const float lenR = glm::length(rh);
    normaliseX(&rh.x);
    float a = -glm::dot(J, rh) * scale * b.invMass;   // the linear part: along the impulse direction, scaled by the radial component
    if (a > 0.f)
    {
        const float lenJ = glm::length(J);
        glm::vec3 jh = J;
        normaliseX(&jh.x);
        if (lenJ > 0.f) b.vel += jh * a;
    }
    else
        a = 0.f;
    float t = 0.f;
    if (lenR != 0.f)
    {
        glm::vec3 torque = glm::cross(rh, J);
        const float len = glm::length(torque);
        torque *= mulK((1.f / b.inertiaScale) * scale, 0.159154958) * b.invMass;   // 1 / (2 pi m k): the lifter showed k / 1.0 (a swapped fdivr); measured: dw = 3.9e-5 * (r x J) = 1 / (2 pi * 1472 * 2.7637)
        b.angVel += torque;
        t = len * b.invMass * scale;
    }
    for (int i = 0; i < 3; ++i) b.angVel[i] = std::min(1.8f, std::max(-1.8f, b.angVel[i]));   // sub_42e720, [0x5537b0]
    return a + t;
}

void scrape(ContactBody& b, const glm::vec3& n)
{
    auto local = [&b](const glm::vec3& v) { return glm::vec3(glm::dot(v, b.right), glm::dot(v, b.up), glm::dot(v, b.fwd)); };
    auto world = [&b](const glm::vec3& v) { return b.right * v.x + b.up * v.y + b.fwd * v.z; };
    const glm::vec3 nl = local(n);
    const glm::vec3 vl = local(b.vel);
    const glm::vec3 vn = nl * glm::dot(vl, nl);
    glm::vec3 vt = vl - vn;
    const bool floor = double(glm::dot(b.up, n)) > 0.9;               // [0x5373cc]
    for (int i = 0; i < 3; ++i)
        if (std::fabs(vt[i]) > 22.f)                            // [0x5537b8]
            vt[i] = floor && i == 2 ? mulK(vt[i], 0.975) : vt[i] * 0.958f;   // [0x5373d4] (double), [0x5537b4]
    b.vel = world(vt + vn);
    const glm::vec3 wl = local(b.angVel);
    const glm::vec3 wn = nl * glm::dot(wl, nl);
    b.angVel = world(wl - wn + wn * 0.958f);
}

bool cornerContact(ContactBody& b, const glm::vec3& corner, const glm::vec3& n, const glm::vec3& planePoint)
{
    const float pen = glm::dot(corner - planePoint, n);
    if (pen < 0.f) b.pos += n * (-pen);
    const glm::vec3 r = corner - b.pos;
    const glm::vec3 vp = glm::cross(b.angVel * 6.28318453f, r) + b.vel;   // 2 pi as the original has it, 0x40c90fd9
    const glm::vec3 P = vp * b.mass;
    const float pn = glm::dot(P, n);
    if (!(pn < 0.f)) return false;
    b.impulse = applyImpulse(b, n * (-pn), r, 1.f);
    if (b.impulse != 0.f) scrape(b, n);
    return true;
}

} // namespace lib4speed::physics
