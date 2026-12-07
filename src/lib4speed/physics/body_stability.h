/* lib4speed physics: yaw rate and low speed damping of an NFS III car body (the "stability" step of the tick).
 * Clean port of sub_4aea88, checked against the original by orig/compare_body.cpp. */
#pragma once
#include <cstdint>

namespace lib4speed::physics {

struct BodyStability {
    // inputs
    float throttle01 = 0, brake01 = 0;     // car+0x5f0, 0x5ec
    int steer = 0;                         // car+0x51c
    float vx = 0, vz = 0;                  // car+0x4ec, 0x4f4: local velocity across / along
    float vy = 0;                          // car+0x4f0
    float slipRatio = 0;                   // car+0x5b0
    uint8_t gear = 2;                      // car+0x50b
    float yawFactor = 1.f;                 // perf+0x258
    // in/out
    float yawRate = 0;                     // car+0x4fc (angular velocity about the vertical axis in the car frame)
    float worldVelocity[3] = {0, 0, 0};    // car+0xa4.. scaled at low speed
};

void stabilizeBody(BodyStability& b);

} // namespace lib4speed::physics
