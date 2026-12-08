#include "engine_drive.h"
#include "original_data.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>

namespace lib4speed::physics {

namespace {


inline int clampInt(int v, int lo, int hi) { return std::max(lo, std::min(hi, v)); }
inline float fabsf_(float v) { return std::fabs(v); }

// the original compares float bit patterns as signed integers in several places
inline int32_t bits(float v) { int32_t i; std::memcpy(&i, &v, 4); return i; }

} // namespace

float engineTorqueAtRpm(const EngineData& d, int rpm)
{
    float x = float(rpm) * d.torqueRpmScale;
    if (bits(x) > bits(d.torqueMaxIndex))
        x = d.torqueMaxIndex;
    else if (!(0.0f <= x))
        x = 0.0f;
    const float f = std::floor(x);
    if ((bits(std::fabs(x - f)) & 0x7fffffff) == 0)
        return d.torqueCurve[size_t(int(std::nearbyint(double(x))))];
    const int i = int(std::nearbyint(double(f)));
    const float lo = d.torqueCurve[size_t(i)], hi = d.torqueCurve[size_t(i + 1)];
    const float slope = hi - lo;
    const float intercept = lo - float(i) * slope;
    return slope * x + intercept;
}

namespace {

void shiftTo(const EngineData& d, EngineState& s, int gear, int up)
{
    s.shiftUp = uint8_t(up);
    s.previousGear = s.gear;
    s.gear = uint8_t(gear);
    s.shiftTimer = int16_t(d.shiftDelay);
}


void autoTransmission(const EngineData& d, const EngineInput& in, EngineState& s)
{
    const int redline = d.redlineRpm;
    const int m10 = redline - redline / 6;
    const int mc = redline - (redline >> 3);
    if (s.gear < 2)
        return;
    const float slip = fabsf_(in.slipRatio);
    const int topLimited = (float(redline) * d.speedPerRpm[size_t(d.gearCount - 2)] <= d.maxSpeed) ? 0 : 1;
    const int gearUp = s.gear < d.gearCount - 1 - topLimited ? s.gear + 1 : s.gear;
    const int gearDown = s.gear > 2 ? s.gear - 1 : s.gear;
    const int gearDown2 = s.gear > 3 ? s.gear - 2 : s.gear;
    auto rpmIn = [&](int g) { return int(std::nearbyint(double(in.planarSpeed * d.rpmPerSpeed[size_t(g)]))); };
    const int rpmNow = rpmIn(s.gear), rpmUp = rpmIn(gearUp), rpmDown = rpmIn(gearDown), rpmDown2 = rpmIn(gearDown2);
    (void)rpmNow;
    const int half = (redline - (redline >> 31)) >> 1;
    const bool fullPath = bits(in.throttle01) > bits(0.9f) || std::abs(rpmNow) > redline;
    if (fullPath)
    {
        if (rpmNow > mc && s.gear < d.gearCount - 1 - topLimited)
        {
            if (s.gear != gearUp)
                shiftTo(d, s, gearUp, 0);
            return;
        }
        // downshift by two
        if ((half > rpmDown2 && gearDown2 == 2 && bits(slip) < bits(0.05f)) || (rpmDown2 < m10 && gearDown2 > 2 && bits(slip) < bits(0.05f)))
        {
            if (s.gear != gearDown2)
            {
                shiftTo(d, s, gearDown2, 1);
                return;
            }
        }
        // downshift by one
        if ((half > rpmDown && gearDown == 2 && double(slip) < 0.05) || (rpmDown < m10 && gearDown > 2 && bits(slip) < bits(0.05f)))
        {
            if (s.gear != gearDown)
                shiftTo(d, s, gearDown, 1);
        }
        return;
    }
    // part throttle: only downshifts
    if ((half > rpmDown && gearDown == 2) || (rpmDown < m10 && gearDown > 2 && bits(slip) < bits(0.1f)))
        if (s.gear != gearDown)
            shiftTo(d, s, gearDown, 1);
}

// AI cars never use gears above 4 at a speed the engine cannot reach
void gearCap(const EngineData& d, const EngineInput& in, EngineState& s)
{
    if (!(float(d.redlineRpm) * d.speedPerRpm[2] <= in.forwardSpeed) && s.gear > 4)
    {
        s.gear = 4;
        s.previousGear = 3;
    }
}

} // namespace

float stepEngine(const EngineData& d, const EngineInput& in, EngineState& s)
{
    const int redline = d.redlineRpm, idle = d.idleRpm;
    const int m10 = redline / 6;
    bool over = false;   // the engine is above the redline at the start of the tick
    if (s.rpm > redline)
    {
        over = true;
        if (!(redline / 3 + redline >= s.rpm))
            s.overRev = 1;
        s.rpm = redline;
    }
    // drag: cubic in the forward speed, with a fixed scale in multiplayer and race modes 1 and 2, else scaled by the driver's skill
    float scale;
    if (d.playerCount > 1 || d.gameMode == 1 || d.gameMode == 2)
    {
        const uint32_t b = 0x3e7aedcb;
        std::memcpy(&scale, &b, 4);
    }
    else
    {
        scale = (1.0f + d.driverSkill) / 3.0f;
        scale = scale * 0.367571592f;
    }
    const float dragBase = (d.dragDamage * 0.5f + 1.0f) * d.dragCoefficient;
    float drag = dragBase * in.forwardSpeed * in.forwardSpeed * in.forwardSpeed * scale;
    if (fabsf_(in.forwardSpeed) > d.maxSpeed)
    {
        float over2 = fabsf_(in.forwardSpeed) - d.maxSpeed;
        over2 = over2 * over2;
        over2 = over2 * 0.00999999978f;
        drag = drag + over2;
    }
    // the rpm the throttle asks for
    int target;
    {
        const float t = float(redline) * in.throttle01;
        const float want = double(idle) >= double(t) ? float(idle) : t;
        target = std::min(redline, int(std::trunc(want)));
    }
    auto limitTorque = [&](float t) {
        if (s.gear == 2) return bits(t) <= bits(10.0f) ? t : 10.0f;
        if (s.gear == 0) return double(t) <= -6.0 ? -6.0f : t;
        return bits(t) <= bits(8.0f) ? t : 8.0f;
    };
    float m1c = 0.f;
    const bool freeRev = s.gear == 1 || s.shiftTimer != 0 || in.airborne != 0;
    if (freeRev)
    {
        if (in.airborne != 0)
            target += d.airborneRpmBoost;
        if (!(s.rpm >= target || s.shiftTimer != 0))
        {
            s.rpm += 250;
            s.rpm = std::max(std::min(s.rpm, target), idle);
        }
        else if (s.shiftTimer != 0)
        {
            if (s.shiftUp != 0)   // downshift (the original's flag is 1 for a downshift): the engine blips
            {
                if (0.0f < in.throttle01)
                    s.rpm += in.brakeByte > 0x40 ? d.shiftBlipBrake[in.requestedGear] : d.shiftBlipUp[in.requestedGear];
                s.rpm = std::max(std::min(s.rpm, redline), idle);
            }
            else   // upshift: the rpm follows the table of the engine type
            {
                int step = 0;
                step += d.engineType == 8 ? -0x19 : (d.shiftDelay <= 4 ? -0x4b : -0x32);
                if (over)
                    step <<= 1;
                s.rpm -= step;
                s.rpm = std::max(s.rpm, idle);
            }
        }
        else if (!(s.rpm < target))
        {
            s.rpm -= 0x96;
            s.rpm = std::max(std::max(s.rpm, target), idle);   // decays towards the target, never below it
        }
        s.rpmCut = 0;
        s.clutchSlip = 0;
    }
    else
    {
        // the gearbox decides first
        if (d.humanDriven)
            autoTransmission(d, in, s);
        else
            gearCap(d, in, s);
        int wheelRpm = int(std::nearbyint(double(in.forwardSpeed * d.rpmPerSpeed[s.gear])));
        wheelRpm = std::abs(wheelRpm);
        m1c = engineTorqueAtRpm(d, over ? redline : s.rpm) * d.torqueFactor[s.gear];
        m1c = limitTorque(m1c);
        int diff = target - wheelRpm;
        if (std::abs(diff) < d.coastWindow && redline - 0x12c > target)
            diff = 0;
        const int slipRpm = s.rpm - wheelRpm;
        s.clutchSlip = 0;
        s.rpmCut = 0;
        const bool slipping = (slipRpm > m10 && s.shiftTimer == 0 && s.gear <= 4)
                              || (s.gear > 1 && double(in.planarSpeed) < -0.3 && in.throttleByte > 8)
                              || (s.gear == 0 && bits(in.planarSpeed) > bits(0.3f) && in.throttleByte > 8);
        if (slipping)
        {
            s.clutchSlip = 1;
            const int rate = target >= 2000 ? (d.ownClutchSlipRate ? d.clutchSlipRate[s.gear] : originalData().clutchSlipRate[s.gear]) : d.clutchSlipLowRate;
            s.rpm -= std::min(slipRpm, rate);
        }
        else if (diff < 0)
        {
            // the engine is held back by the wheels: engine braking
            m1c = (-m1c) * d.engineBrake;
            if (s.gear > 1 && 0.0f > in.forwardSpeed)
                m1c = 0.0f <= m1c ? m1c : -m1c;
            else if (s.gear < 1 && 0.0f < in.forwardSpeed)
                m1c = -(0.0f <= m1c ? m1c : -m1c);
            const int limit = int(std::trunc(d.speedPerRpm[s.gear] * 8.0f * 10240.0f));
            s.rpm += std::min(-slipRpm, limit);
            if (!over)
                s.rpm = std::max(std::max(s.rpm, target), idle);
            else
                s.rpm = redline;
            const float limitSpeed = float(redline) * d.speedPerRpm[s.gear] * 1.15f;
            const float speed = fabsf_(in.forwardSpeed);
            if (speed > limitSpeed && s.gear > 1)
            {
                s.clutchSlip = 1;
                const float md4 = float(redline) * d.speedPerRpm[s.gear];
                m1c = (md4 / fabsf_(in.forwardSpeed)) * m1c;
                s.overRev = 1;
                s.clutchCounter = std::min(s.clutchCounter + (in.surface == 1 ? 3 : in.surface == 2 ? 4 : 1), 0x180);
            }
            else if (s.overRev == 0)
                s.clutchCounter = 0;
        }
        else if (diff == 0)
        {
            s.rpm = std::max(wheelRpm, idle);
            m1c = drag;
        }
        else
        {
            if (slipRpm > 0xc8)
                s.rpm -= d.rpmFollowStep;
            else if (slipRpm < -300)
                s.rpm += d.rpmFollowStep;
            else
                s.rpm = std::max(wheelRpm, idle);
            s.rpm = std::max(std::min(s.rpm, target), idle);
            m1c = m1c * in.throttle01;
            float boost = fabsf_(in.slipRatio) * 0.600000024f + 1.0f;
            boost = 1.5f <= boost ? 1.5f : boost;
            m1c = m1c * boost;
        }
        if (s.rpm < idle)
        {
            s.clutchSlip = 0;
            m1c = engineTorqueAtRpm(d, idle) * d.torqueFactor[s.gear];
            s.rpm = idle;
            m1c = limitTorque(m1c);
        }
    }
    // the force of this tick
    if (in.airborne != 0)
        return 0.0f > in.forwardSpeed ? drag : (-drag) * 0.5f;
    if (0.0f <= in.forwardSpeed)
        return m1c - drag;
    return drag * 2.0f + m1c;
}

} // namespace lib4speed::physics
