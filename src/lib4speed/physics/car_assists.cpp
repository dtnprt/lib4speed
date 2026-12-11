#include "x87.h"
#include "car_assists.h"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace lib4speed::physics {

namespace {
inline int32_t bits(float v) { int32_t i; std::memcpy(&i, &v, 4); return i; }
inline float fromBits(uint32_t b) { float f; std::memcpy(&f, &b, 4); return f; }
inline float absf(float v) { return std::fabs(v); }
void scale3(float v[3], float f) { for (int i = 0; i < 3; ++i) v[i] = v[i] * f; }
bool looseSurface(int s) { return s == 1 || s == 2; }
bool fixedFeel(const AssistState& s) { return s.playerCount > 1 || s.gameMode == 1 || s.gameMode == 2; }
} // namespace

void lowSpeedBrake(AssistState& s)
{
    if (s.airborne != 0 || s.throttleByte >= 0x20 || s.brakeByte >= 0x20)
        return;
    const float a = absf(s.vz);
    bool scale = false;
    if (0.0f < a && bits(a) < bits(4.0f) && s.gear < 1)
        scale = true;
    else if (bits(a) < bits(5.0f) && s.gear > 1)
        scale = true;
    if (scale)
    {
        scale3(s.velocity, 0.800000012f);
        scale3(s.angularVelocity, 0.800000012f);
    }
}

void neutralDamping(AssistState& s)
{
    if (s.gear != 1 || bits(absf(s.tilt)) >= bits(0.5f))
        return;
    const float f = (bits(absf(s.vz)) >= bits(20.0f) && std::abs(s.steer) <= 0x20) ? fromBits(0x3f7f7cee) : fromBits(0x3f7d70a4);
    scale3(s.velocity, f);
    scale3(s.angularVelocity, f);
}

void standstillTurnStop(AssistState& s)
{
    if (bits(s.throttle01) >= bits(0.5f) && bits(s.brake01) >= bits(0.75f) && std::abs(s.steer) > 0x40 && bits(absf(s.vz)) <= bits(5.0f))
        scale3(s.velocity, 0.0f);
}

void lateralDamping(AssistState& s)
{
    const float a = absf(s.vx);
    float f;
    if (bits(a) <= bits(1.0f))
        f = fromBits(0x3f666666);
    else if (bits(a) > bits(2.0f))
        f = fromBits(0x3f7d70a4);
    else
    {
        f = (a + -1.0f) * 0.0900000036f;
        f = f + 0.899999976f;
        if (bits(f) < 0x3f666666)
            f = fromBits(0x3f666666);
        else
            f = bits(f) <= 0x3f7d70a4 ? f : fromBits(0x3f7d70a4);
    }
    s.vx = s.vx * f;
}

void overRevDrag(AssistState& s)
{
    if (s.overRev == 0)
        return;
    if (bits(absf(s.vz)) > bits(1.0f))
        s.vz = s.vz * (looseSurface(s.surface) ? 0.998499990f : 0.999499977f);
    else if (bits(absf(s.vz)) < bits(1.0f) && s.gear == 1)
        s.vz = s.vz * 0.5f;
}

void pitchRollTerm(AssistState& s)
{
    float& x = s.pitchRoll;
    if (0.0f > x)
    {
        x = x * 0.75f;
        if (looseSurface(s.surface))
            x = x * 1.10000002f;
    }
    else if (0.0f < x)
    {
        if (s.clutchSlip == 1)
            x = x * 0.5f;
        if (looseSurface(s.surface))
            x = x * 0.899999976f;
    }
}

void torqueArmScale(AssistState& s)
{
    s.torqueArm = s.torqueArm / s.gripScale;
    if (!(looseSurface(s.surface) || fixedFeel(s)))
    {
        if (bits(s.driverGrip) > bits(1.0f) && s.gear <= 3)
            s.torqueArm = ((s.driverGrip * 0.100000001f) + 1.0f) * s.torqueArm;
        else if (bits(s.driverGrip) < bits(1.0f))
            s.torqueArm = (((s.driverGrip + -1.0f) * 0.100000001f) + 1.0f) * s.torqueArm;
    }
    s.torqueArm2 = 0.f;
}

float steeringTorque(const AssistState& s)
{
    if (s.airborne != 0)
        return 0.0f;
    float mc = float(double(s.steer) + 0.0);
    // NFS4: damaged wheels weaken the steering, to the right by parts 1 + 3, to the left by 0 + 2 (zero in NFS III)
    if (0.0f < mc) mc = float((1.0 - (double(s.wheelDamage[1]) + double(s.wheelDamage[3])) * 0.5 * 0.25) * double(mc));
    else if (0.0f > mc) mc = float((1.0 - (double(s.wheelDamage[0]) + double(s.wheelDamage[2])) * 0.5 * 0.25) * double(mc));
    const float vzAbs = absf(s.vz);
    if (s.overRev != 0 && 0.0f < vzAbs)
    {
        if ((0.0f > s.slipRatio && 0.0f < mc) || (0.0f < s.slipRatio && 0.0f > mc))
        {
            float f = 0.850000024f - vzAbs * 0.00559999980f;
            f = bits(f) <= 0x3f0ccccd ? fromBits(0x3f0ccccd) : f;
            mc = mc * f;
        }
    }
    else if (bits(s.vz) > bits(26.7f))
    {
        if ((bits(s.slipRatio) > bits(0.05f) && 0.0f < mc) || (double(s.slipRatio) < -0.05 && 0.0f > mc))
        {
            const float f = absf(s.slipRatio) * 2.0f;
            if (bits(f) < bits(1.0f))
                mc = mc * f;
        }
    }
    else if (bits(s.vz) > bits(13.4f))
    {
        if ((bits(s.slipRatio) > bits(0.15f) && 0.0f < mc) || (double(s.slipRatio) < -0.15 && 0.0f > mc))
        {
            const float f = absf(s.slipRatio) * 2.0f;
            if (bits(f) < bits(1.0f))
                mc = mc * f;
        }
    }
    if (bits(vzAbs) > bits(40.0f))
    {
        float f = mulK(vzAbs, 0.015);
        f = bits(f) <= bits(1.0f) ? 1.0f : f;
        f = bits(f) <= bits(1.5f) ? f : 1.5f;
        mc = mc / f;
    }
    mc = mc * 0.0078125f;
    mc = ((s.steerScale * 1.5f) / 360.0f) * mc;
    return mc;
}

} // namespace lib4speed::physics
