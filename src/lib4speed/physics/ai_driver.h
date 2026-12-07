/* lib4speed physics: the computer driver of the racing opponents, ported from the original.
 * The opponents do not run the player's force step: their category bit 0x02 sends the physics dispatcher to an AI dynamics step that
 * follows a target point on the virtual road with a desired speed. Position, ground contact, walls and car against car stay the shared
 * car tasks (Nfs3Vehicle). The port works on the original's car record layout (AiCar), so it is checked against the original byte for byte
 * (orig/compare_ai.cpp); the names of the fields say what they mean. */
#pragma once
#include <cstdint>
#include <cstring>

namespace lib4speed::physics {

/* the virtual road the AI reads: one 36 byte record per slice (centre x, y, z in 16.16; forward direction bytes at +0x14 / +0x16 in 1/128;
 * byte +0x13: the lanes on the left (high nibble) and on the right (low nibble) of the road centre) */
struct AiRoad
{
    const uint8_t* slices = nullptr;
    int count = 0;
    int trackId = 0;          // the track number (two Hometown special cases)
    bool reverse = false;     // the race runs the track backwards
    const uint8_t* slice(int i) const { return slices + 36 * i; }
    int32_t centre(int i, int axis) const { int32_t v; std::memcpy(&v, slice(i) + 4 * axis, 4); return v; }
    int lanesLeft(int i) const { return slice(i)[0x13] >> 4; }
    int lanesRight(int i) const { return slice(i)[0x13] & 15; }
};

/* the car record of the original (0x9ac bytes), seen by the AI */
struct AiCar
{
    uint8_t* r;
    float& f(uint32_t o) const { return *reinterpret_cast<float*>(r + o); }
    int32_t& i(uint32_t o) const { return *reinterpret_cast<int32_t*>(r + o); }
    uint8_t& b(uint32_t o) const { return r[o]; }
    float* v(uint32_t o) const { return reinterpret_cast<float*>(r + o); }

    int32_t& slice() const { return i(0x1c); }               // the road slice the car is on
    float* position() const { return v(0x98); }
    float* velocity() const { return v(0xa4); }
    float* axes() const { return v(0xc0); }                  // body axes, rows right, up, forward
    float* angularVelocity() const { return v(0xe4); }
    float* roadBasis() const { return v(0x124); }            // the basis of the road polygon under the car
    float* accel() const { return v(0x2e8); }                // world acceleration of this step
    float* angularAccel() const { return v(0x2f4); }         // local angular acceleration
    float* force() const { return v(0x4e0); }                // local acceleration the AI asks for
    uint8_t& aiFlags() const { return b(0x621); }             // 0x10 drives against the race direction, 0x08 / 0x20 / 0x80 target modes
    int32_t& lane() const { return i(0x638); }               // the lane the car keeps (0..13, 6 / 7 next to the centre)
    float& lateralTarget() const { return f(0x7b4); }        // where the lateral offset goes
    float& trackSpeed() const { return f(0x7c4); }           // |speed along the road|
    float& lateralOffset() const { return f(0x7c8); }        // offset of the target point from the road centre (m, along the road basis right row)
    int32_t& backing() const { return i(0x7d4); }            // 1: the car backs up (looks behind)
};

/* the per step values the AI functions share (the original keeps them in globals) */
struct AiStep
{
    float dt = 0.03125f;        // 1/32 s
    int substeps = 1;           // velocity damping is applied this many times
    float damping = 0;          // velocity factor of a damped step, 0: none
    float gravity[3] = {0, 0, 0};   // gravity in the road basis
    float heading = 0;          // the car's heading (turns, 0..1]
    float targetHeading = 0;    // the direction to the target point (turns, [0, 1))
    float headingError = 0;     // heading - target, folded to [-0.5, 0.5]
};

int sliceDelta(const AiRoad& road, int a, int b);                       // a - b wrapped to half the road length
int sliceAhead(const AiRoad& road, const AiCar& car, int n);             // n slices ahead in the car's direction
int lookaheadSlice(const AiRoad& road, const AiCar& car, float k, int lo, int hi);   // round(track speed * k / 6) slices ahead, within [lo, hi]
float sliceDirectionDot(const AiRoad& road, int a, int b);               // dot of the two slices' forward directions (x, z)
bool laneBlocked(const AiRoad& road, const AiCar& car);                  // the lane and both neighbours are outside the slice's lanes
int racingLineSlice(const AiRoad& road, const AiCar& car);               // the slice the car aims at: ahead while the road runs straight on
void targetOnRacingLine(const AiRoad& road, const AiCar& car, float out[3]);   // target point relative to the car
void targetSliceCentre(const AiRoad& road, const AiCar& car, float out[3]);
void approachLateralTarget(const AiCar& car, float rate);              // the lateral offset moves towards its target by at most `rate`
void integrateVelocity(const AiCar& car, const AiStep& step);           // accelerations of the step into the velocities

} // namespace lib4speed::physics
