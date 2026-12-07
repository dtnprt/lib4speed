#include "car_controls.h"

#include <algorithm>
#include <cmath>

namespace lib4speed::physics {

namespace {
// round to nearest even like the x87 `fistp` the original uses
int rounded(float v) { return int(std::nearbyint(double(v))); }

// moves v towards target by at most limit
int approach(int v, int target, int limit)
{
    const int d = target - v;
    return d >= 0 ? v + std::min(limit, d) : v - std::min(limit, -d);
}
} // namespace

void smoothPedals(const ControlParams& p, ControlState& s)
{
    // throttle: fixed rates, the original ignores the carp.txt "gas curves" here
    {
        const int d = int(s.throttleTarget) - int(s.throttle);
        s.throttle = uint8_t(d >= 0 ? s.throttle + std::min(p.throttleIncrease, d) : s.throttle - std::min(p.throttleDecrease + p.throttleDecreaseBoost, -d));
    }
    // brake: rate from the carp.txt curves, indexed by the current brake byte / 32
    if (p.smoothBrake)
    {
        const int bucket = s.brake >> 5;
        const int d = int(s.brakeTarget) - int(s.brake);
        const int limit = rounded(d >= 0 ? p.brakeIncrease[size_t(bucket)] : p.brakeDecrease[size_t(bucket)]);
        s.brake = uint8_t(approach(s.brake, s.brakeTarget, limit));
    }
    else
        s.brake = s.brakeTarget;
}

void smoothSteering(const ControlParams& p, ControlState& s)
{
    // steering: towards zero at the turn out rate when the target is zero or on the other side of the centre, else towards the target at the turn in rate
    if (p.smoothSteering)
    {
        const bool backToCentre = (s.steerTarget >= 0 && s.steer < 0) || (s.steerTarget <= 0 && s.steer > 0);
        s.steer = backToCentre ? approach(s.steer, 0, rounded(p.turnOut)) : approach(s.steer, s.steerTarget, rounded(p.turnIn));
    }
    else
        s.steer = s.steerTarget;
}

void finishControls(const ControlParams& p, ControlState& s)
{
    if (!p.raceStarted)
        s.brake = 0xff;
    if (p.engineOff)
        s.throttle = 0;
    s.throttle01 = std::min(1.f, float(s.throttle) / 255.f);
    s.brake01 = std::min(1.f, float(s.brake) / 255.f);
    s.steerMagnitude = float(std::abs(s.steer + 1)) * 0.0078125f;
}

void stepControls(const ControlParams& p, ControlState& s)
{
    smoothPedals(p, s);
    smoothSteering(p, s);
    finishControls(p, s);
}

} // namespace lib4speed::physics
