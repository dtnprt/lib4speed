/* lib4speed physics: the small handling aids of the NFS III tick (damping of the lateral velocity, standstill rules, countersteer torque, pitch/roll terms).
 * Clean ports of sub_4aeffc, 4af140, 4ae79b, 4ae85b, 4ae98b, 4ae5c2, 4ae68e and 4ad2e1, checked against the original by orig/compare_assists.cpp. */
#pragma once
#include <cstdint>

namespace lib4speed::physics {

struct AssistState {
    // car
    uint16_t airborne = 0;                  // car+0x164
    uint8_t throttleByte = 0, brakeByte = 0;   // car+0x508, 0x509
    float throttle01 = 0, brake01 = 0;      // car+0x5f0, 0x5ec
    float vx = 0, vz = 0;                   // car+0x4ec, 0x4f4 local velocity across / along
    uint8_t gear = 2;                       // car+0x50b
    int steer = 0;                          // car+0x51c
    float slipRatio = 0;                    // car+0x5b0
    uint8_t overRev = 0;                    // car+0x50d
    int surface = 0;                        // car+0x160
    int clutchSlip = 0;                     // car+0x594
    float velocity[3] = {0, 0, 0};          // car+0xa4 world velocity
    float angularVelocity[3] = {0, 0, 0};   // car+0xe4
    float pitchRoll = 0;                    // car+0x5bc
    float torqueArm = 0;                    // car+0x4e8
    float torqueArm2 = 0;                   // car+0x4e4 (cleared by the scale step)
    // performance block and race
    float gripScale = 1.f;                  // perf+0x248
    float steerScale = 1.f;                 // perf+0x23c
    float driverGrip = 1.f;                 // driver+0x58
    int playerCount = 1, gameMode = 0;      // 0x6fd3b0, 0x6fd3b8
    float tilt = 0;                         // global 0x7a3a48
};

void lowSpeedBrake(AssistState& s);          // sub_4aeffc
void neutralDamping(AssistState& s);         // sub_4af140
void standstillTurnStop(AssistState& s);     // sub_4ae79b
void lateralDamping(AssistState& s);         // sub_4ae85b
void overRevDrag(AssistState& s);            // sub_4ae98b
void pitchRollTerm(AssistState& s);          // sub_4ae5c2
void torqueArmScale(AssistState& s);         // sub_4ae68e
float steeringTorque(const AssistState& s);  // sub_4ad2e1

} // namespace lib4speed::physics
