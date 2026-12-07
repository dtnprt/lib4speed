/* lib4speed physics: car against car, ported from the original: sub_4310c0 (box test), sub_430c80 (loop), sub_42fee0 (detection with sub_42f550 and the four tests
 * sub_42dd60 / 42e010 / 42e2c0 / 42e4f0, normal of the corner cases sub_42f8c0, separation sub_42fe10) and sub_42f280 (the two impulses). Game coordinates. */
#pragma once
#include "rigid_contact.h"

namespace lib4speed::physics {

struct CarBody : ContactBody {
    glm::vec3 half{1.f};       // car+0x114: half sizes of the body box
};

struct PairContact {
    glm::vec3 point{0.f};      // 0x5efe84
    glm::vec3 normal{0.f};     // 0x5efe78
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

/* sub_4310c0: the cheap test before the exact one */
bool carsNear(const CarBody& a, const CarBody& b);

/* sub_430c80: a is the car whose collision task runs, b one that was processed before it in this tick */
PairResult collideCars(CarBody& a, CarBody& b);

} // namespace lib4speed::physics
