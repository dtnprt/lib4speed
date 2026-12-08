/* lib4speed physics: engine, clutch and automatic gearbox of an NFS III car (the drive force of the tick).
 * Clean port (engine rpm state machine and drive force), (torque curve lookup), (automatic transmission) and (gear cap of AI cars),
 * checked against the original by orig/compare_engine.cpp. All arithmetic is single precision like the race's x87 (precision control 24 bit). */
#pragma once
#include <array>
#include <cstdint>

namespace lib4speed::physics {

/* per car data, from carp.txt and the car setup (see orig/README.md for the offsets they come from) */
struct EngineData {
    int idleRpm = 900;                      // carp.txt "engine minimum rpm"
    int redlineRpm = 6000;                  // carp.txt "engine redline in rpm"
    float maxSpeed = 78.23f;                // carp.txt "maximum velocity of car"
    int gearCount = 6;                      // number of gears incl. reverse and neutral (automatic table)
    int shiftDelay = 6;                     // carp.txt "gear shift delay (ticks)"
    int engineType = 0;                     // perf+0x29c = carp.txt item 47 (8 = slow-shift engine, F355)
    std::array<float, 41> torqueCurve{};    // carp.txt "torque curve": Nm per 256 rpm (NFS3, 41 points) or per 500 rpm (NFS4, 21 points)
    float torqueRpmScale = 0.00390625f;     // rpm -> curve index: NFS3 1/256, NFS4 0.002 (perf+0x118)
    float torqueMaxIndex = 40.0f;           // last curve index: NFS3 40, NFS4 20
    bool ownClutchSlipRate = false;         // false: the game table (originalData().clutchSlipRate, NFS3); true: clutchSlipRate below (NFS4)
    std::array<int, 8> clutchSlipRate{};    // rpm drop per tick while the clutch slips, per gear (target rpm >= 2000)
    int clutchSlipLowRate = 200;            // the same below 2000 rpm target: NFS3 200, NFS4 125
    float dragDamage = 0.f;                 // NFS4 car+0x578: drag * (1 + 0.5 * value) (exact no-op at 0, NFS3)
    int coastWindow = 0x7d;                 // |target - wheel rpm| below this (and target < redline - 300): no drive force; NFS3 125, NFS4 500
    int rpmFollowStep = 0xc8;               // rpm step towards the wheel rpm while accelerating with a gap > 200 / < -300: NFS3 200, NFS4 40
    std::array<float, 8> rpmPerSpeed{};     // "velocity to rpm ratio": engine rpm per m/s in each gear (negative in reverse)
    std::array<int, 8> shiftBlipUp{};       // "shift blip in rpm" (integers)
    std::array<int, 8> shiftBlipBrake{};    // "brake blip in rpm" (integers)
    float engineBrake = 0.f;                // perf+0x250: scale of the negative torque when the engine brakes
    std::array<float, 16> speedPerRpm{};    // car+0x54c[i]: speed (m/s) per rpm in gear i, derived from the gear ratios when the car is set up
    std::array<float, 8> torqueFactor{};    // car+0x56c[gear]: torque to acceleration factor per gear
    float dragCoefficient = 0.f;            // car+0x58c
    float driverSkill = 1.f;                // driver+0x54
    bool humanDriven = true;                // automatic gearbox logic of the player (else the simple gear cap of AI cars)
    int playerCount = 1;                    // race table: number of local players
    int gameMode = 0;                       // race mode (1 and 2 use the fixed drag factor)
    int airborneRpmBoost = 0;               // perf+0x1c: added to the target rpm while the car is in the air
    int soundVariant = 0;
};

struct EngineState {
    int rpm = 900;                          // car+0x590
    uint8_t gear = 1;                       // car+0x50b: 0 reverse, 1 neutral, 2.. forward
    uint8_t previousGear = 1;               // car+0x50a
    uint8_t shiftUp = 0;                    // car+0x50c: 1 while shifting up
    int16_t shiftTimer = 0;                 // car+0x510
    int clutchSlip = 0;                     // car+0x594
    int rpmCut = 0;                         // car+0x598
    int clutchCounter = 0;                  // car+0x514
    uint8_t overRev = 0;                    // car+0x50d
};

struct EngineInput {
    float throttle01 = 0;                   // car+0x5f0
    uint8_t throttleByte = 0;               // car+0x508 (smoothed)
    uint8_t brakeByte = 0;                  // car+0x509 (smoothed)
    uint8_t requestedGear = 2;              // car+0x506
    float forwardSpeed = 0;                 // car+0x4f4: local velocity along the car
    float planarSpeed = 0;                  // car+0x5a4: signed speed in the ground plane (negative reversing)
    float slipRatio = 0;                    // car+0x5b0: lateral / forward speed
    uint16_t airborne = 0;                  // car+0x164
    int surface = 0;                        // car+0x160
};

float engineTorqueAtRpm(const EngineData& d, int rpm);

/* the drive force of this tick in m/s^2 (negative: braking); updates the engine state (rpm, gear, clutch) */
float stepEngine(const EngineData& d, const EngineInput& in, EngineState& s);

} // namespace lib4speed::physics
