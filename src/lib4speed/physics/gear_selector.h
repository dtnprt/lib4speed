/* lib4speed physics: the gear state machine of an NFS III car: reverse / neutral / drive requests and the pedal swap in reverse.
 * Clean port of the original's selector (sub_4a97cb), checked against it by orig/compare_gear_selector.cpp. The shift itself (transition delay, forward gear choice)
 * is in gearbox.h. */
#pragma once
#include <cstdint>

namespace lib4speed::physics {

enum GearStateId : uint8_t { GearReverse = 0, GearNeutral = 1, GearFirstForward = 2 };

struct SelectorState {
    uint8_t state = GearNeutral;       // current: 0 reverse, 1 neutral, 2.. forward gear index (car+0x50b)
    uint8_t requested = GearNeutral;   // car+0x506
    uint8_t pending = 0;               // car+0x507: a reverse/forward change was requested and waits for the pedals
    uint8_t throttleTarget = 0, brakeTarget = 0;    // raw pedals (car+0x504, 0x505): swapped while the reverse request is pending
    uint8_t throttle = 0;              // smoothed throttle byte (car+0x508)
    uint8_t brake = 0;                 // smoothed brake byte (car+0x509): the selector locks it at 255 in neutral
    float localVelocity[3] = {0, 0, 0};   // car+0x4ec..0x4f4 (x lateral, y, z forward), m/s; zeroed when the car goes to neutral
    int rpm = 0;                       // car+0x590
};

struct SelectorParams {
    bool slotActive = true;            // this car is a driven (player) car: its slot entry in the race table is 1
    bool wrecked = false;              // flags bit 0 and car state 3: the car is out of the race
    bool raceStarted = true;
    int tick = 0x23c;                  // physics tick counter; the selector works from 0x23c on
    int idleRpm = 900;                 // carp.txt "engine minimum rpm"
};

/* returns the pending flag */
int stepGearSelector(const SelectorParams& p, SelectorState& s);

} // namespace lib4speed::physics
