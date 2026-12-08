#include "tyre.h"
#include "x87.h"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace lib4speed::physics {

namespace {
inline int32_t bits(float v) { int32_t i; std::memcpy(&i, &v, 4); return i; }
inline float fromBits(uint32_t b) { float f; std::memcpy(&f, &b, 4); return f; }
inline float absf(float v) { return std::fabs(v); }
constexpr double kTwoPi = 6.283184714;        // the game's 2*pi
constexpr double kInvTwoPi = 0.159154958;

bool fixedFeel(const TyreCar& c) { return c.playerCount > 1 || c.gameMode == 1 || c.gameMode == 2; }

// the driver grip value as the original uses it: 1.0 in multiplayer and race modes 1 and 2
float driverValue(const TyreCar& c) { return fixedFeel(c) ? 1.0f : c.driverGrip; }

} // namespace

// rotates (x, z) by an angle in turns
void rotateTurns(float x, float z, float turns, float& outX, float& outZ)
{
    const float arg = mulK(turns, kTwoPi);   // the product is rounded to single precision before fsin/fcos
    const double s = std::sin(double(arg)), c = std::cos(double(arg));
    const float t1 = float(double(x) * c);
    const float t2 = float(z * s);
    outX = float(double(t1) - double(t2));
    const float t3 = float(s * double(x));
    const float t4 = float(c * double(z));
    outZ = float(double(t3) + double(t4));
}


double sinTurns(float turns) { return std::sin(double(mulK(turns, kTwoPi))); }   // the result stays unrounded like st0 after fsin

float atan2Turns(float y, float x)
{
    return float(std::atan2(double(y), double(x)) * kInvTwoPi);   // fpatan stays unrounded, the multiplication rounds to single
}

float tyreGrip(const TyreCar& c)
{
    if (c.nfs4Friction)
        return c.gripLoss[size_t(c.surface >= 0 && c.surface < 3 ? c.surface : 0)];
    const float m = driverValue(c);
    const float k = -0.800000012f;
    auto curve = [&](float base, float scale, float floor_) {
        float x = base - (m + k) * scale;
        x = x <= floor_ ? floor_ : x;
        return 1.0f / x;
    };
    if (c.raceOptionFlags & 0x20)
    {
        if (c.surface == 2) return curve(12.f, 24.f, 4.f) * 3.0f;
        if (c.surface == 1) return curve(16.f, 32.f, 6.f) * 3.0f;
        return curve(28.f, 40.f, 16.f);
    }
    if (c.surface == 2) return curve(16.f, 24.f, 4.f);
    if (c.surface == 1) return curve(24.f, 32.f, 6.f);
    return curve(28.f, 40.f, 16.f);
}

void nfs4TyreTables(const TyreCar& c, std::array<float, 3>& gripLoss, float& slideCapValue)
{
    // the x87 chain is not rounded until the store: (m - 0.8) * scale, base - that, floor, 1 / x
    const double m = double(driverValue(c));
    auto curve = [&](double base, double scale, double floor_) {
        double x = base - (m + double(-0.800000012f)) * scale;
        x = x >= floor_ ? x : floor_;
        return float(1.0 / x);
    };
    gripLoss[0] = curve(28.0, 40.0, 16.0);
    gripLoss[1] = float(double(curve(16.0, 32.0, 6.0)) * 3.0);
    gripLoss[2] = float(double(curve(12.0, 24.0, 4.0)) * 3.0);
    slideCapValue = float(12.0 - m * 4.0);
}

int slideCap(const TyreCar& c)
{
    const float m = driverValue(c);
    const float x = 12.0f - m * 4.0f;
    return int(std::trunc(x));
}

float gripCurve(float t)
{
    // 1 - 0.8 / (exp((t - 0.5) * -12.56636) + 1)
    const float a = float(double(t) + -0.5);
    const float b = float(double(a) * -12.56636);   // both steps round to single precision
    const float e = expGame(double(b));
    const float d = float(double(e) + 1.0);
    const float q = float(0.8 / double(d));
    return float(1.0 - double(q));
}

float clutchGripFactor(const TyreCar& c)
{
    float r = 1.0f;
    if (c.clutchCounter > 0)
    {
        const float x = float(double(c.clutchCounter) / 384.0);
        r = gripCurve(x);
        r = r * 0.75f;
    }
    return r;
}

void slideHandler(TyreCar& car, Wheel& w)
{
    car.slideEvents += w.front ? 1 : 2;
    w.slide = w.front ? car.slideFront : car.slideRear;
    const float m10 = w.limit * w.grip;
    const float a = absf(w.slipU), b = absf(w.slipV);
    float m1c = car.nfs4Friction ? float(std::sqrt(double(w.slipV) * double(w.slipV) + double(w.slipU) * double(w.slipU)))   // NFS4
                                 : (a <= b ? a * 0.25f + b : b * 0.25f + a);
    if (m1c > m10)
    {
        float scale = fixedFeel(car) ? fromBits(0x3f333333) : 0.949999988f - driverValue(car) * 0.25f;
        scale = bits(scale) <= bits(0.5f) ? 0.5f : scale;
        w.slide = (w.slide * scale) + ((m1c - m10) * scale);
    }
    else
        w.slide = 0.f;
    const float cap = car.nfs4Friction ? car.slideCapValue : float(slideCap(car));
    w.slide = w.slide <= cap ? w.slide : cap;
    const float g = tyreGrip(car);
    const float m14 = m10 - m10 * g;
    float ratio = absf(m1c) > absf(m14) ? absf(m14 / m1c) : 0.75f;
    float m48 = w.slipU * ratio;
    w.forceX = clutchGripFactor(car) * m48;
    w.forceZ = w.demand * ratio;
    if (car.gear == 1)
    {
        w.forceX = w.forceX * 0.0500000007f;
        w.forceZ = w.forceZ * 0.0500000007f;
    }
    if (w.front)
        car.slideFront = w.slide;
    else
        car.slideRear = w.slide;
}

void frictionCircle(TyreCar& car, Wheel& w)
{
    const float a = absf(w.forceX), b = absf(w.forceZ);
    const float m44 = car.nfs4Friction ? float(std::sqrt(double(w.forceZ) * double(w.forceZ) + double(w.forceX) * double(w.forceX)))
                                       : (a <= b ? b + a * 0.25f : a + b * 0.25f);
    w.slide = w.front ? car.slideFront : car.slideRear;
    float m40 = w.limit;
    const float g = tyreGrip(car);
    m40 = m40 - g * m40;
    const float m38 = tyreGrip(car);
    w.slide = 0.f;
    if (m44 > m40)
    {
        if (car.arcadeRace != 0 && w.front == 0 && bits(car.slipRatio) > bits(0.15f))
        {
            // rear wheel of a car that is sliding sideways: shrink the force onto the circle
            const float ratio = (bits(m44) & 0x7fffffff) != 0 ? m40 / m44 : 1.0f;
            w.slide = (car.tick % 4) != 0 ? m40 * 2.0f : 0.f;
            if (car.gear > 2)
                w.forceX = w.forceX * ratio;
            w.forceZ = w.forceZ * ratio;
        }
        else
        {
            if (absf(car.forwardSpeed) > 5.0f || car.clutchSlip != 0)
                w.slide = m44 - m40;
            const float over = (m44 - m40) * m38;
            const float inside = m40 * m38;
            float m3c = inside <= over ? inside : over;
            if (car.surface == 1)
                m3c = m3c * 1.5f;
            else if (car.surface == 2)
                m3c = m3c * 2.0f;
            const float m2c = m40 - m3c;
            float ratio = (absf(m44) > m2c && (bits(m44) & 0x7fffffff) != 0) ? m2c / absf(m44) : 1.0f;
            float scale = fixedFeel(car) ? fromBits(0x3f333333) : 0.949999988f - driverValue(car) * 0.25f;
            scale = bits(scale) <= bits(0.5f) ? 0.5f : scale;
            w.slide = (w.slide * scale) + ((m44 - m40) * scale);
            if (w.front == 0 && car.gear == 2 && bits(car.gripTick) >= bits(0.95f) && !(bits(car.throttle01) < bits(0.85f)) && float(car.rpm) >= float(car.redline) * 0.850000024f)
            {
                w.forceX = w.forceX * ratio;
                if (car.arcadeRace != 0)
                    w.forceZ = w.forceZ * ratio;
                else
                    w.forceZ = (ratio * 0.5f) * w.forceZ;
            }
        }
    }
    if (w.front == 0 && car.clutchSlip == 1)
    {
        w.slide = m44;
        if (car.gear >= 2 && car.gear <= 3 && !car.nfs4Friction)
            w.slide = w.slide * 4.0f;
    }
    const float cap = car.nfs4Friction ? car.slideCapValue : float(slideCap(car));
    w.slide = w.slide <= cap ? w.slide : cap;
}

void wheelForce(TyreCar& car, Wheel& w)
{
    bool limited = false;
    w.slide = 0.f;
    float m10 = w.limit;
    m10 = m10 - tyreGrip(car) * m10;
    if ((bits(w.steerTurns) & 0x7fffffff) != 0)
    {
        float x, z;
        rotateTurns(w.slipU, w.slipV, w.steerTurns, x, z);
        w.slipU = x;
        w.slipV = z;
    }
    // a demand against the wheel's motion is limited to that motion
    if (w.demand < 0.f && w.slipV < 0.f)
    {
        if (bits(car.throttle01) <= bits(0.25f) || car.gear != 0)
        {
            w.demand = w.demand <= w.slipV ? w.slipV : w.demand;
            limited = true;
        }
    }
    else if (w.demand > 0.f && w.slipV > 0.f)
    {
        if (bits(car.throttle01) <= bits(0.25f) || car.gear <= 1)
        {
            w.demand = w.demand <= w.slipV ? w.demand : w.slipV;
            limited = true;
        }
    }
    w.demand = car.gripScale * w.demand;
    if (car.overRev != 0)
        car.clutchCounter = std::min(car.clutchCounter + (car.surface == 1 ? 3 : car.surface == 2 ? 4 : 1), 0x180);
    else
        car.clutchCounter = 0;
    if ((car.overRev != 0 && w.front == 0) || (car.overRev != 0 && w.front != 0 && limited && absf(w.demand) > w.limit))
    {
        slideHandler(car, w);
        return;
    }
    if (limited && absf(w.demand) > w.limit && car.overRev == 0 && car.absOn)
    {
        if (w.demand > w.limit)
            w.demand = w.limit;
        else if (-w.limit > w.demand)
            w.demand = -w.limit;
        w.slide = (car.tick % 4) == 0 ? 3.0f : 0.f;
    }
    // lateral demand from the slip angle
    const float angle = atan2Turns(w.slipU, absf(w.slipV));
    float lim;
    if (car.gear != 0)
    {
        const double s = sinTurns(angle * 0.5f);
        const float t = float(s * double(m10));
        const float v = t * 4.0f;
        lim = 0.0f <= v ? v : -v;
    }
    else
    {
        const double s = sinTurns(angle * 0.5f);
        const float t = float(s * double(m10));
        const float v = t * 2.0f;
        lim = 0.0f <= v ? v : -v;
    }
    lim = (car.limitCap * 2.0f) >= lim ? lim : car.limitCap * 2.0f;
    if (bits(absf(car.throttle01)) < bits(0.02f) && bits(absf(car.forwardSpeed)) < bits(13.4f) && std::abs(car.steer) >= 0x7f)
        lim = lim * 0.25f;
    else if (bits(absf(car.throttle01)) < bits(0.015f) && bits(absf(car.forwardSpeed)) < bits(13.4f))
        lim = lim * 0.25f;
    // clamp the lateral slip velocity to the limit and scale it into a force
    float u = w.slipU;
    float clamped = u < 0.f ? ((-lim) >= u ? -lim : u) : (u <= lim ? u : lim);
    if (w.front)
    {
        if (car.overRev != 0 && bits(absf(car.forwardSpeed)) < bits(0.5f))
            clamped = 0.f;
        w.forceX = (clamped * 0.800000012f) * car.understeer;   // * 1 is exact (NFS3)
    }
    else
        w.forceX = (clamped * 1.39999998f) / car.understeer;
    w.forceY = 0.f;
    w.forceZ = w.demand;
    frictionCircle(car, w);
    if ((bits(w.steerTurns) & 0x7fffffff) != 0)
    {
        float x, z;
        rotateTurns(w.forceX, w.forceZ, w.steerTurns, x, z);
        w.forceX = x;
        w.forceZ = z;
    }
    if (w.front)
        car.slideFront = w.slide;
    else if (!car.keepRearSlideOverRev || car.overRev == 0
             || std::fabs(std::sqrt(double(w.forceZ) * double(w.forceZ) + double(w.forceX) * double(w.forceX))) > 10.0)
        car.slideRear = w.slide;
}

} // namespace lib4speed::physics
