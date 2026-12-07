/* lib4speed physics: the force of one tyre of an NFS III car (friction circle, slide metric, grip falloff).
 * Clean port of sub_4aca4f (wheel force), sub_4ac3af (friction circle), sub_4ac094 (slide handler), sub_4abd9c/4ac027/4ac994/4ac9dd (grip helpers) and sub_496bf0 (rotation),
 * checked against the original by orig/compare_tyre.cpp. Angles are in turns (1.0 = a full circle) with the game's own 2*pi of 6.283184714. */
#pragma once
#include <cstdint>

namespace lib4speed::physics {

struct Wheel {
    float demand = 0;       // +0x00 wanted force along the wheel (drive or brake)
    float limit = 0;        // +0x04 friction limit of the tyre (load times grip)
    float grip = 0;         // +0x08
    float steerTurns = 0;   // +0x0c steering angle of the wheel in turns
    float slipU = 0;        // +0x10 slip velocity across the wheel
    float slipV = 0;        // +0x18 slip velocity along the wheel
    float forceX = 0;       // +0x1c resulting force across
    float forceY = 0;       // +0x20 (always 0)
    float forceZ = 0;       // +0x24 resulting force along
    float slide = 0;        // +0x2c slide measure (feeds the skid marks and sound)
    int front = 0;          // +0x28 nonzero for front wheels
};

struct TyreCar {
    // car
    int surface = 0;            // car+0x160: 1 gravel/grass type, 2 another loose surface, 0 tarmac
    float throttle01 = 0;       // car+0x5f0
    uint8_t gear = 2;           // car+0x50b
    uint8_t overRev = 0;        // car+0x50d
    float forwardSpeed = 0;     // car+0x4f4
    int steer = 0;              // car+0x51c smoothed steering, -128..127
    float slipRatio = 0;        // car+0x5b0
    int clutchSlip = 0;         // car+0x594
    int slideEvents = 0;        // car+0x59c (counts wheel slides)
    int clutchCounter = 0;      // car+0x514
    float slideFront = 0;       // car+0x5c0
    float slideRear = 0;        // car+0x5c4
    float gripTick = 1.f;       // car+0x20c
    int rpm = 0;                // car+0x590
    // performance block
    float gripScale = 1.f;      // perf+0x248
    float limitCap = 1.f;       // perf+0x23c
    bool absOn = false;         // perf+0x1d4
    int redline = 6000;         // perf+0x1c4
    // driver and race
    float driverGrip = 1.f;     // driver+0x58
    int tick = 0;               // 0x7d3684
    int flag6fd4a4 = 0;         // race flag 0x6fd4a4
    uint8_t flags6fd4fc = 0;    // race flags 0x6fd4fc (bit 0x20: arcade handling)
    int playerCount = 1;        // 0x6fd3b0
    int gameMode = 0;           // 0x6fd3b8
};

/* the turn based helpers of the original (angles in turns) */
double sinTurns(float turns);                // sub_4ea930 (returns the unrounded x87 value)
float atan2Turns(float y, float x);          // sub_4ea9c0 (argument order as found by the comparison)
float tyreGrip(const TyreCar& car);          // sub_4abd9c: grip loss factor by surface and driver
int slideCap(const TyreCar& car);            // sub_4ac027
float gripCurve(float x);                    // sub_4ac994
float clutchGripFactor(const TyreCar& car);  // sub_4ac9dd

void rotateTurns(float x, float z, float turns, float& outX, float& outZ);   // sub_496bf0
void slideHandler(TyreCar& car, Wheel& w);        // sub_4ac094
void frictionCircle(TyreCar& car, Wheel& w);      // sub_4ac3af
void wheelForce(TyreCar& car, Wheel& w);          // sub_4aca4f

} // namespace lib4speed::physics
