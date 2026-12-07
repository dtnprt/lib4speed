/* lib4speed physics test harness: single tick comparison against dumps of the original's car memory (NFS3_MEM_DUMP).
 * Dump format, repeated per tick: int32 n, int32 input[4] (steer, throttle, brake, buttons), int32 blocks, then per block uint32 address, uint32 length, bytes. */
#pragma once
#include <cstdint>
namespace lib4speed::physics {
constexpr uint32_t kLockstepCar = 0x5e1120;       // the player's car record in the original
constexpr uint32_t kLockstepImage = 0x2000000;    // size of the sparse memory image a dump is loaded into
}
