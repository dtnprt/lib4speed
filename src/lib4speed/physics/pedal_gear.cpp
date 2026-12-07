#include "pedal_gear.h"

#include <cmath>

namespace lib4speed::physics {

void stepPedalsAndGears(const PedalGearData& d, PedalGearState& s)
{
    SelectorParams sp = d.selector;
    sp.slotActive = d.humanDriven;
    sp.wrecked = d.wrecked;
    sp.raceStarted = d.raceStartedFlag != 0;
    sp.tick = d.tick;
    SelectorState& sel = s.selector;
    ControlState& c = s.controls;
    // the selector works on the raw pedals and the smoothed throttle, and may swap the pedals
    sel.throttleTarget = c.throttleTarget; sel.brakeTarget = c.brakeTarget; sel.throttle = c.throttle; sel.brake = c.brake;
    sel.localVelocity[2] = s.forwardSpeed;
    stepGearSelector(sp, sel);
    s.forwardSpeed = sel.localVelocity[2];
    c.throttleTarget = sel.throttleTarget; c.brakeTarget = sel.brakeTarget; c.brake = sel.brake;

    ControlParams cp = d.controls;
    cp.raceStarted = d.raceStartedFlag != 0;
    cp.engineOff = s.carState == 2;
    if (d.wrecked)
    {
        // a wrecked car: everything released, neutral, brakes on, the motion damped
        c.steer = 0;
        c.throttle = 0;
        s.shiftUp = 0;
        c.throttleTarget = 0;
        sel.requested = GearNeutral;
        sel.state = GearNeutral;
        s.overRev = 1;
        c.brake = 0xff;
        if (s.airborne == 0)
            for (int i = 0; i < 3; ++i)
            {
                s.velocity[i] = s.velocity[i] * 0.980000019f;
                s.angularVelocity[i] = s.angularVelocity[i] * 0.980000019f;
            }
        finishControls(cp, c);
        return;
    }
    smoothPedals(cp, c);
    if (s.shiftTimer > 0)
        --s.shiftTimer;
    if (d.raceStartedFlag != 0)
    {
        if (d.humanDriven && d.tick < 0x23c)
            sel.requested = GearFirstForward;
        if (sel.requested != sel.state)
        {
            if (d.humanDriven)
            {
                if (sel.requested < 2)
                {
                    s.shiftUp = 0;
                    s.previousGear = sel.state;
                    sel.state = sel.requested;
                    s.shiftTimer = uint16_t(d.shiftDelay);
                }
                else if (sel.requested == 2 && sel.state < 2)
                {
                    s.previousGear = sel.state;
                    int gear = 2;
                    for (int i = 2; i < d.gearCount; ++i)
                        if (float(double(d.redline) * double(d.speedPerRpm[size_t(i)])) < s.forwardSpeed)
                            gear = i;
                    s.shiftUp = 0;
                    sel.state = uint8_t(gear);
                    s.shiftTimer = uint16_t(d.shiftDelay);
                }
            }
            else
            {
                s.shiftUp = (sel.state > sel.requested && sel.requested > 1) ? 1 : 0;
                s.previousGear = sel.state;
                sel.state = sel.requested;
                s.shiftTimer = uint16_t(d.shiftDelay);
            }
        }
    }
    smoothSteering(cp, c);
    finishControls(cp, c);
}

} // namespace lib4speed::physics
