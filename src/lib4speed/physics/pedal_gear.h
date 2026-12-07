/* lib4speed physics: the per tick pedal/steering update and gear change of a car (sub_4a9bc4 of the original).
 * Combines the control smoothing (car_controls) and the gear selector (gear_selector) with the gear change itself: the shift delay, the choice of the first forward gear by speed.
 * Checked against the original by orig/compare_pedal_gear.cpp. */
#pragma once
#include "car_controls.h"
#include "gear_selector.h"

#include <array>
#include <cstdint>

namespace lib4speed::physics {

struct PedalGearData {
    ControlParams controls;
    SelectorParams selector;
    int redline = 6000;
    int gearCount = 6;                      // perf+8
    int shiftDelay = 6;                     // perf+0x10
    std::array<float, 16> speedPerRpm{};    // car+0x54c[i]
    bool humanDriven = true;                // slot entry == 1
    bool wrecked = false;                   // flags bit 0 and state 3
    int raceStartedFlag = 1;                // 0x7d3680
    int tick = 0x400;                       // 0x7d3684
};

struct PedalGearState {
    ControlState controls;
    SelectorState selector;
    uint8_t previousGear = 1;               // car+0x50a
    uint8_t shiftUp = 0;                    // car+0x50c
    uint16_t shiftTimer = 0;                // car+0x510
    uint8_t overRev = 0;                    // car+0x50d: the handbrake flag (input button bit 4; also set by the gear and engine code to hold the rear wheels)
    uint16_t airborne = 0;                  // car+0x164
    float forwardSpeed = 0;                 // car+0x4f4
    float velocity[3] = {0, 0, 0};          // car+0xa4 (damped when the car is wrecked)
    float angularVelocity[3] = {0, 0, 0};   // car+0xe4
    int carState = 0;                       // car+0x2e4 (2: throttle cut)
};

void stepPedalsAndGears(const PedalGearData& d, PedalGearState& s);

} // namespace lib4speed::physics
