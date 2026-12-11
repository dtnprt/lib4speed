/* lib4speed physics: the small handling aids of the NFS III tick (damping of the lateral velocity, standstill rules, countersteer torque, pitch/roll terms).
 * Clean ports, checked against the original by orig/compare_assists.cpp. */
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
    float wheelDamage[4] = {0, 0, 0, 0};    // NFS4 car+0x568..0x574 (the parts behind the panels; flat tyres: at least 0.8)
    // performance block and race
    float gripScale = 1.f;                  // perf+0x248
    float steerScale = 1.f;                 // perf+0x23c
    float driverGrip = 1.f;                 // driver+0x58
    int playerCount = 1, gameMode = 0;
    float tilt = 0;                         // global
};

void lowSpeedBrake(AssistState& s);
void neutralDamping(AssistState& s);
void standstillTurnStop(AssistState& s);
void lateralDamping(AssistState& s);
void overRevDrag(AssistState& s);
void pitchRollTerm(AssistState& s);
void torqueArmScale(AssistState& s);
float steeringTorque(const AssistState& s);

} // namespace lib4speed::physics
