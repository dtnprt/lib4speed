/* lib4speed physics: bridge between the original game's memory image (the recompiled nfs3hp or a snapshot) and the ported physics.
 * Used by the test harness only (swapping ported functions into the running recompiled game, shadow comparison, replay of snapshots); the engine itself never reads game memory. */
#pragma once
#include "car_tick.h"

#include <cstdint>
#include <functional>
#include <vector>

namespace lib4speed::physics {

struct CarParams;
/* prints every per car value of CarParams as "PF <name> <values>" lines (parity: the original's memory against our loading of carp.txt) */
void dumpCarParams(const CarParams& p);

struct GameMemory {
    uint8_t* base = nullptr;                              // guest address 0 maps to base
    uint32_t& u32(uint32_t a) const { return *reinterpret_cast<uint32_t*>(base + a); }
    int32_t& i32(uint32_t a) const { return *reinterpret_cast<int32_t*>(base + a); }
    uint16_t& u16(uint32_t a) const { return *reinterpret_cast<uint16_t*>(base + a); }
    uint8_t& u8(uint32_t a) const { return *reinterpret_cast<uint8_t*>(base + a); }
    float& f32(uint32_t a) const { return *reinterpret_cast<float*>(base + a); }
};

/* surfaceIndexOfWheel(car, wheel) returns the table index the original's sub_429b40 gives (nullptr: 1.0 everywhere) */
using SurfaceIndexFn = std::function<uint32_t(uint32_t car, int wheel)>;

/* reads parameters, world inputs and state of one car from the memory image */
void loadCar(const GameMemory& m, uint32_t car, CarParams& p, CarWorld& w, CarState& c, const SurfaceIndexFn& surfaceIndex);
/* writes the state a tick produces back (everything stepCar may change) */
void storeCarState(const GameMemory& m, uint32_t car, const CarState& c, const CarWorld& w);

/* the memory words/bytes that stepCar changes, for comparing the original's result with ours: returns a list of (name, address, size) */
struct StateField { const char* name; uint32_t offset; uint8_t size; };   // offset from the car; global fields have offset >= 0x400000 (absolute)
const std::vector<StateField>& tickOutputFields();

} // namespace lib4speed::physics
