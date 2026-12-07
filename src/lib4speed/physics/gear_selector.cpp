#include "gear_selector.h"

#include <cmath>
#include <utility>

namespace lib4speed::physics {

int stepGearSelector(const SelectorParams& p, SelectorState& s)
{
    if (!p.slotActive || p.wrecked || !p.raceStarted || p.tick < 0x23c)
    {
        s.pending = 0;
        return 0;
    }
    if (s.state != GearReverse)
        s.pending = 0;
    if (s.requested != s.state)
    {
        s.pending = 0;   // the change is carried out by the gearbox; nothing else here
        return 0;
    }
    // |car+0x4ec..0x4f4|: the length of the local velocity vector, in single precision steps like the original's x87
    volatile float sq = s.localVelocity[0] * s.localVelocity[0];
    sq = sq + s.localVelocity[1] * s.localVelocity[1];
    sq = sq + s.localVelocity[2] * s.localVelocity[2];
    const float speed = std::sqrt(float(sq));
    const bool stopped = speed < 0.5f;
    bool decided = false;
    // stopped, brake pressed hard, no throttle, in drive or neutral: reverse is requested (and waits for the pedal swap)
    if (stopped && s.brakeTarget > 0x80 && s.throttle == 0 && (s.state == GearFirstForward || s.state == GearNeutral) && s.pending == 0)
    {
        s.requested = GearReverse;
        s.pending = 1;
        decided = true;
    }
    // stopped, throttle pressed in reverse (swapped pedal) or neutral, no throttle yet applied: forward
    if (!decided && stopped && ((s.throttleTarget > 0x80 && s.state == GearReverse) || (s.throttleTarget != 0 && s.state == GearNeutral)) && s.throttle == 0
        && ((s.state == GearReverse && s.pending != 0) || (s.state == GearNeutral && s.pending == 0)))
    {
        s.requested = GearFirstForward;
        s.pending = 0;
        decided = true;
    }
    // throttle pressed in neutral: forward, at any speed
    if (!decided && s.throttleTarget != 0 && s.state == GearNeutral && s.throttle == 0)
    {
        s.requested = GearFirstForward;
        s.pending = 0;
        decided = true;
    }
    // standing, idling, no pedal: neutral with the brake locked
    if (!decided && stopped && s.throttle == 0 && s.pending == 0 && s.throttleTarget < 8 && (s.state == GearReverse || s.state == GearFirstForward) && p.idleRpm + 50 > s.rpm)
    {
        s.requested = GearNeutral;
        s.pending = 0;
        s.brake = 0xff;
        s.localVelocity[0] = s.localVelocity[1] = s.localVelocity[2] = 0.f;
    }
    // in reverse the pedals are swapped while the change is pending
    if (s.pending != 0 && s.state == GearReverse)
        std::swap(s.throttleTarget, s.brakeTarget);
    return s.pending;
}

} // namespace lib4speed::physics
