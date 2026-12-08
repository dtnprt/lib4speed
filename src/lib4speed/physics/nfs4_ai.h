/* lib4speed physics: the motion step of NFS4's computer driven cars (opponents, traffic, police), ported from the original.
 * NFS4 sends a car with category bit 0x02 (car+0x1f8) to its own dynamics instead of the force step of a human car: it turns the
 * target the AI's brain picked (lateral offset, desired speed) into local accelerations, yaw and simulated engine rpm. The port
 * works on the original's records (car 0xad4 bytes, performance block, the virtual road of 0x54 byte slices), so it can be checked
 * against the original word by word (src/nfs4hp/ai_bridge.cpp, NFS4_AI=shadow). Addresses of the game's globals are not part of
 * the port: the caller fills Nfs4AiWorld.
 * Arithmetic follows the original's x87 code: intermediate values in double, rounded to float where the original stores them. */
#pragma once
#include <cstdint>
#include <cstring>

namespace lib4speed::physics {

/* a record seen through raw offsets */
struct Nfs4Rec
{
    uint8_t* r = nullptr;
    float& f(uint32_t o) const { return *reinterpret_cast<float*>(r + o); }
    int32_t& i(uint32_t o) const { return *reinterpret_cast<int32_t*>(r + o); }
    uint32_t& u(uint32_t o) const { return *reinterpret_cast<uint32_t*>(r + o); }
    uint16_t& w(uint32_t o) const { return *reinterpret_cast<uint16_t*>(r + o); }
    uint8_t& b(uint32_t o) const { return r[o]; }
    float* v(uint32_t o) const { return reinterpret_cast<float*>(r + o); }

    // car record fields of the AI (NFS3 offsets in brackets)
    int32_t& slice() const { return i(0xf8); }               // the road slice the car is on
    float* velocity() const { return v(0x14); }
    float* axes() const { return v(0x34); }                  // body axes, rows right, up, forward
    float* angularVelocity() const { return v(0x58); }
    float* localForce() const { return v(0x428); }           // local acceleration the AI asks for (0x4e0)
    float* localVelocity() const { return v(0x434); }        // (0x4f0)
    float* localAngular() const { return v(0x440); }
    int32_t& rpm() const { return i(0x4e0); }                // (0x590)
    float& desiredSpeed() const { return f(0x804); }         // (0x7b0)
    float& lateralTarget() const { return f(0x808); }        // where the lateral offset goes (0x7b4)
    float& lateralPosition() const { return f(0x818); }      // the car's offset from the road centre (0x7b8)
    float& trackSpeed() const { return f(0x824); }           // |speed along the road| (0x7c4)
    float& lateralOffset() const { return f(0x828); }        // offset of the target point from the road centre (0x7c8)
    int32_t& backingUntil() const { return i(0x830); }       // (0x7d0)
    int32_t& backing() const { return i(0x834); }            // 1: the car backs up (0x7d4)
    uint8_t& aiFlags() const { return b(0x5a8); }            // 0x04 no motion, 0x40 backing is timed, 0x80 special mode (0x620)
    uint32_t perfAddress() const { return u(0x474); }        // the performance block (0x528)
};

/* the AI step's shared values (globals of the original, one set for all cars) */
struct Nfs4AiStepGlobals
{
    float* dt = nullptr;              // time step of the integration
    int32_t* substeps = nullptr;      // how often the damping is applied
    float* headingError = nullptr;    // heading minus target direction (turns)
    float* damping = nullptr;         // velocity factor per substep (0: none)
    float* accel = nullptr;           // 3 floats: an extra acceleration in the frame at car+0xa4 (the modes' road frame)
};

/* what the motion step reads and writes outside the car record */
struct Nfs4AiWorld
{
    uint8_t* mem = nullptr;           // the game's address space: address a is mem + a (records reference each other by address)
    int32_t tick = 0;                 // race tick (64 Hz)
    bool raceRunning = true;          // false during the count down: the cars stand
    const uint8_t* slices = nullptr;  // the virtual road, 0x54 bytes per slice
    int sliceCount = 0;
    int trackId = 0;                  // the track number (per track section speeds)
    const float* racingLine = nullptr;   // per slice: the lateral offset of the racing line; null: the centre (0)
    const float* surfaceGrip = nullptr;  // [grip index car+0x1d8][surface car+0xe0], rows of 3
    Nfs4AiStepGlobals g;
    Nfs4Rec rec(uint32_t address) const { return Nfs4Rec{mem + address}; }
};

/* the parts, named after what they do (the original's functions in brackets) */
float nfs4AiSectionSpeed(const Nfs4AiWorld& w, int slice);                      // speed the AI expects on this part of the track
float nfs4AiSurfaceGrip(const Nfs4AiWorld& w, Nfs4Rec car);                     // grip of the surface under the car
void nfs4AiEngineRpmAndGear(const Nfs4AiWorld& w, Nfs4Rec car);                 // simulated rpm and gear
void nfs4AiApproachLateralTarget(const Nfs4AiWorld& w, Nfs4Rec car, float rate);   // lateral offset towards its target
void nfs4AiSetBacking(const Nfs4AiWorld& w, Nfs4Rec car, int mode, int ticks);  // 0 start backing (for ticks), 1 stop, 2 toggle
void nfs4AiBackingTimeout(const Nfs4AiWorld& w, Nfs4Rec car);                   // stops backing up when its time is over
void nfs4AiIntegrate(const Nfs4AiWorld& w, Nfs4Rec car);                        // accelerations into velocities

/* one motion step of a computer driven car; false: a part not ported yet would run (the caller lets the original run) */
bool nfs4AiStep(const Nfs4AiWorld& w, Nfs4Rec car);

}
