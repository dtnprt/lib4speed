/* lib4speed physics: one 32 Hz tick of an NFS III car (the force step), assembled from the physics modules.
 * Clean port and its helpers: wheel slip velocities from the body motion, the drive and brake forces per wheel,
 * the tyre forces, the body acceleration and angular acceleration, the damping aids. The ground is an input of the tick (per wheel surface grip, ground contact), not part of it.
 * Checked against the original by orig/compare_tick.cpp. */
#pragma once
#include "body_stability.h"
#include "car_assists.h"
#include "engine_drive.h"
#include "pedal_gear.h"
#include "tyre.h"

#include <array>
#include <cstdint>

namespace lib4speed::physics {

struct CarParams {
    EngineData engine;
    PedalGearData pedalGear;
    // performance block
    float driveSplitFront = 0;      // perf+0x1d0 share of the drive force on the front axle
    float maxBrake = 0;             // perf+0x1d8
    float brakeBias = 0;            // perf+0x1dc front share of the brake force (+0.05 while over-revving)
    float weightTransfer = 0;       // perf+0x234
    float steerScale = 1;           // perf+0x23c
    float gripScale = 1;            // perf+0x248
    float stiffness = 0;            // perf+0x24c
    float rollFactor = 0;           // perf+0x254
    float yawFactor = 0;            // perf+0x258
    bool absOn = false;             // perf+0x1d4
    float massA = 0, massB = 0;     // car+0xb0, car+0x100 (their product scales the yaw torques)
    float yawTorqueScale = 1;       // NFS4 multiplies the body yaw torque by 4 (car_physics_tick), NFS3 by 1
    bool nfs4WheelGrip = false;     // NFS4 speed dependent wheel grip: stiffness * (1 - damage / 2), arcade factor on all wheels, rear (v*k)*1.5 (1.75 with the air brake out)
    float bodyDamage = 0;           // NFS4 car+0x578 (grows in crashes)
    float wheelDamage[4] = {0, 0, 0, 0};   // NFS4 car+0x568..0x574 (the steering)
    float understeer = 1;           // NFS4 perf+0x200 (carp.txt 80): front lateral tyre force * u, rear / u
    bool keepRearSlideOverRev = false;   // NFS4 tyre force: rear slide kept while over-revving unless the force > 10
    bool nfs4Friction = false;      // NFS4 friction circle with per car tables (see TyreCar)
    std::array<float, 3> gripLoss{};    // NFS4 car+0x538
    float slideCapValue = 0;        // NFS4 car+0x544
    bool exactPlanarSpeed = false;  // NFS4: sqrt(vz^2 + vx^2); NFS3: the approximation hypotApprox
    bool airBrake = false;          // NFS4: air brake out: car type perf+0x254 == 1 and the brake pedal car+0x54c > 0.15
    float driverGrip = 1;           // driver+0x58
    float driverSkill = 1;          // driver+0x54
    // race
    int playerCount = 1, gameMode = 0;
    int arcadeRace = 0;
    uint8_t raceOptionFlags = 0;
    int tick = 0x400;
};

/* what the world tells the car this tick */
struct CarWorld {
    float gripTick = 1.f;                         // car+0x20c, from the surface table
    std::array<float, 4> wheelSurfaceGrip{1.f, 1.f, 1.f, 1.f};   // the surface table value under each wheel
    float contact = 1.f;                          // car+0x134: how much of the car rests on the ground
    int flag524 = 0, flag184 = 0;                 // car+0x524, 0x184: the car is frozen / in a special state
    int surface = 0;                              // car+0x160: the weather on the road (0 dry, 1, 2), not the polygon type
    uint16_t airborne = 0;                        // car+0x164
};

struct CarState {
    float matrix[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};    // car+0x190: rows right, up, forward
    float velocity[3] = {0, 0, 0};                    // car+0xa4 world
    float angularVelocity[3] = {0, 0, 0};             // car+0xe4 world
    float localVelocity[3] = {0, 0, 0};               // car+0x4ec
    float localAngular[3] = {0, 0, 0};                // car+0x4f8
    float force[3] = {0, 0, 0};                       // car+0x4e0 (local force sums; [1] cleared)
    float acceleration[3] = {0, 0, 0};                // car+0x2e8 world
    float angularAcceleration[3] = {0, 0, 0};         // car+0x2f4 world
    float planarSpeed = 0;                            // car+0x5a4
    float slipRatio = 0;                              // car+0x5b0
    float pitchRoll = 0;                              // car+0x5bc
    float slideFront = 0, slideRear = 0;              // car+0x5c0, 0x5c4
    std::array<float, 4> wheelGrip{};                 // car+0x5c8..0x5d4
    std::array<float, 4> wheelLoad{};                 // car+0x5d8..0x5e4
    int slideEvents = 0;                              // car+0x59c
    int clutchCounter = 0;                            // car+0x514
    int carState = 0;                                 // car+0x2e4
    float gravityLocal[3] = {0, 0, 0};                // global: gravity in the car frame
    // controls, gears and engine
    PedalGearState pedalGear;
    EngineState engine;
};

void stepCar(const CarParams& p, const CarWorld& w, CarState& c);

// helpers exposed for the tests
float hypotApprox(float a, float b);
float yawTorqueTerm(const CarParams& p, const CarState& c, const CarWorld& w);
void wheelLoads(const CarParams& p, const CarWorld& w, CarState& c);

} // namespace lib4speed::physics
