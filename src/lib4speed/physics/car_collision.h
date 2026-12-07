/* lib4speed physics: car against car, ported from the original: (box test), (loop), (detection with and the four tests
 *, normal of the corner cases, separation) and (the two impulses). Game coordinates. */
#pragma once
#include "rigid_contact.h"

namespace lib4speed::physics {

struct CarBody : ContactBody {
    glm::vec3 half{1.f};       // car+0x114: half sizes of the body box
};

struct PairContact {
    glm::vec3 point{0.f};
    glm::vec3 normal{0.f};
    int kind = 0;              // 1: a face centre of b inside a, 2: of a inside b, 3: a corner of b inside a, 4: of a inside b
};

struct PairHit {               // what the response writes per car
    bool hit = false;          // an impulse was applied: car+0x16c = the other car, +0x170 = 0x50005, +0x178 = the contact point, +0x168 = body.impulse
    bool strong = false;       // impulse above 5: car+0x164 (airborne counter) goes up by one
    bool tried = false;        // the response ran the impulse for this car (car+0x168 is written even when it is zero)
};

struct PairResult {
    bool touched = false;
    PairContact contact;
    PairHit a, b;
};

/* the cheap test before the exact one */
bool carsNear(const CarBody& a, const CarBody& b);

/* a is the car whose collision task runs, b one that was processed before it in this tick */
PairResult collideCars(CarBody& a, CarBody& b);

} // namespace lib4speed::physics
