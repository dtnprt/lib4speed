/* lib4speed physics: the original's rigid body contact response, ported from sub_42ee10 (corner against a plane), sub_42e820 (impulse), sub_42e9c0 (scraping damping after the impulse) and sub_42e720 (angular velocity clamp).
 * Game coordinates; velocities in m/s, angular velocity in turns/s (the original multiplies by 2 pi where it needs radians). */
#pragma once
#include <glm/glm.hpp>

namespace lib4speed::physics {

struct ContactBody {
    glm::vec3 pos{0.f};        // car+0x98
    glm::vec3 vel{0.f};        // car+0xa4
    glm::vec3 angVel{0.f};     // car+0xe4 (turns/s)
    float mass = 1472.f;       // car+0xb0
    float invMass = 1.f / 1472.f;   // car+0xb4
    float inertiaScale = 2.7637694f;   // car+0x120: radius of the body box, sqrt of the squared half sizes (default: Corvette); the impulse response divides by mass * this
    float impulse = 0.f;       // car+0x168: the last impulse (sum of the linear and the angular part)
    glm::vec3 right{1.f, 0.f, 0.f}, up{0.f, 1.f, 0.f}, fwd{0.f, 0.f, 1.f};   // the body axes (car+0xc0)
};

/* sub_42e820 + sub_42e720: applies the impulse J at the lever arm r (from the centre to the contact point); returns the sum of the linear and the angular part */
float applyImpulse(ContactBody& b, glm::vec3 J, const glm::vec3& r, float scale = 1.f);

/* sub_42e9c0: after a hit on the plane n, fast sliding components of the velocity (above 22 m/s, in body axes) and the rotation about n are damped */
void scrape(ContactBody& b, const glm::vec3& n);

/* sub_42ee10: pushes the body out of the plane (n, planePoint) when the corner is behind it, then removes the approach speed of the corner with an impulse; false when the corner moves away */
bool cornerContact(ContactBody& b, const glm::vec3& corner, const glm::vec3& n, const glm::vec3& planePoint);

} // namespace lib4speed::physics
