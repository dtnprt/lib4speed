/* lib4speed physics: the pedal and steering response of an NFS III car.
 * The driver's raw inputs (throttle and brake bytes 0..255, steering -128..127) are not applied directly: the car follows them with limited rates.
 * The rates come from the car's data (carp.txt: "brake increasing/decreasing curve" per speed bucket, "turn in ramp", "turn out ramp").
 * Clean port of the original's pedal/steering smoothing (sub_4a9bc4), checked against the original by orig/compare_controls.cpp. */
#pragma once
#include <array>
#include <cstdint>

namespace lib4speed::physics {

struct ControlParams {
    std::array<float, 8> brakeIncrease{};   // carp.txt "brake increasing curve": byte per tick, indexed by brake byte / 32
    std::array<float, 8> brakeDecrease{};   // carp.txt "brake decreasing curve"
    float turnIn = 16.f;                    // carp.txt "turn in ramp": steering units per tick towards the target
    float turnOut = 32.f;                   // carp.txt "turn out ramp": steering units per tick back to the centre
    bool smoothSteering = true;             // the controller's steering smoothing (power steering) is on
    bool smoothBrake = true;                // the controller's brake smoothing is on
    int throttleIncrease = 16;              // bytes per tick (fixed in the original)
    int throttleDecrease = 16;              // bytes per tick, plus the driver boost
    int throttleDecreaseBoost = 0;          // lrint((driver skill - 1) * 60) for AI drivers faster than 1.0, else 0
    bool raceStarted = true;                // before the start the brake is held at 255
    bool engineOff = false;                 // the throttle response is cut (car state 2 = wrecked/finished)
};

struct ControlState {
    uint8_t throttleTarget = 0, brakeTarget = 0;   // raw input bytes
    int steerTarget = 0;                           // raw steering, -128..127
    uint8_t throttle = 0, brake = 0;               // what the car follows
    int steer = 0;
    // derived, 0..1
    float throttle01 = 0, brake01 = 0, steerMagnitude = 0;
};

/* one tick (the original runs it at 32 Hz): the three parts the car tick runs at different points */
void smoothPedals(const ControlParams& p, ControlState& s);     // throttle and brake follow their targets
void smoothSteering(const ControlParams& p, ControlState& s);   // steering follows its target
void finishControls(const ControlParams& p, ControlState& s);   // brake held before the start, throttle cut, derived 0..1 values
void stepControls(const ControlParams& p, ControlState& s);     // all three

} // namespace lib4speed::physics
