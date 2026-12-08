/* lib4speed physics: NFS4's AI motion step (see nfs4_ai.h). Ported part by part; each part is checked in the shadow comparison. */
#include "nfs4_ai.h"
#include <cmath>

namespace lib4speed::physics {

namespace {

inline float fromBits(uint32_t b) { float f; std::memcpy(&f, &b, 4); return f; }
inline int truncInt(double x) { return int(std::trunc(x)); }        // the original's __CHP then fistp
inline int roundInt(double x) { return int(std::nearbyint(x)); }    // fistp in the default rounding mode

// out = v * M (row vector times the 3x3 matrix of rows m[0..2], m[3..5], m[6..8]), sums in double as the x87 code
inline void vecMat(const float* v, const float* m, float* out)
{
    double r[3];
    for (int j = 0; j < 3; ++j) r[j] = (double(v[0]) * m[j] + double(v[1]) * m[3 + j]) + double(v[2]) * m[6 + j];
    for (int j = 0; j < 3; ++j) out[j] = float(r[j]);
}

}

float nfs4AiSectionSpeed(const Nfs4AiWorld& w, int s)
{
    // per track: the slices of slow (or fast) parts; the values are the original's floats
    const float k15 = fromBits(0x415e3958), k27 = fromBits(0x41de3958), k22 = fromBits(0x41b1c77a), k18 = fromBits(0x41907213);
    const float k111 = fromBits(0x42df83d7), k22b = fromBits(0x41b2cfdf), k13 = fromBits(0x4156930c), k24 = fromBits(0x41c4b176);
    const float k31 = fromBits(0x41fa5639), k29 = fromBits(0x41e874a2), k15b = fromBits(0x417a5639), k8 = fromBits(0x410f0cb3);
    const float other = fromBits(0x41a0ee49);
    // in (lo, hi]: `in`, else `out`
    auto between = [&](int lo, int hi, float in, float out) { return s > lo && s <= hi ? in : out; };
    switch (uint32_t(w.trackId))
    {
    case 0: return between(0x7e, 0x2a3, k15, k22);
    case 1:
        if (s > 0x273) return k15;
        if (s > 0x189) return k27;
        if (s > 0x146) return k15;
        return s > 0x1a ? k27 : k15;
    case 2: return k15;
    case 3: case 5: return k22;
    case 4: return between(8, 0xec, k15, k22);
    case 6: return k18;
    case 7: case 8: case 9: return k111;
    case 10: return between(0x1e8, 0x276, k13, k22b);
    case 11:
        if (s > 0x3e8) return k24;
        if (s > 0x316) return k31;
        return s > 0xaa ? k29 : k24;
    case 12: case 15: case 16: return k22b;
    case 13: return between(0x528, 0x56e, k15, k22);
    case 14: return between(0x127, 0x153, k8, k22b);
    case 17: return between(0x60d, 0x65e, k15, k22);
    case 18: return between(0x190, 0x3e8, k15b, other);
    default: return other;
    }
}

float nfs4AiSurfaceGrip(const Nfs4AiWorld& w, Nfs4Rec car)
{
    float g = w.surfaceGrip[3 * car.i(0x1d8) + car.i(0xe0)];
    if (car.i(0x4dc) != 0) g = float((1.0 + double(g)) * 0.5);
    return g;
}

void nfs4AiEngineRpmAndGear(const Nfs4AiWorld& w, Nfs4Rec car)
{
    const Nfs4Rec p = w.rec(car.perfAddress());
    const int redline = p.i(0x178);
    const double want = std::fabs(double(car.desiredSpeed()));
    float shown, target;   // rpm while shifting, rpm the gear choice aims at
    if (want <= double(nfs4AiSectionSpeed(w, car.slice())) + 10.0)
    {
        shown = float(double(redline) * 0.2);
        target = float(double(redline) * 0.5);
    }
    else
    {
        shown = float(double(redline) * 0.4);
        target = want <= double(car.trackSpeed()) + 20.0 ? float(double(redline) * 0.8) : float(redline - 200);
    }
    int32_t& shiftTicks = car.i(0x5d8);
    int newRpm = 0;
    if (shiftTicks > 0)
    {
        shiftTicks -= *w.g.substeps;
        newRpm = truncInt(shown);
    }
    else
    {
        int gear = -1;   // the original compares a leftover stack value when no gear qualifies
        if (car.backing() == 1)
        {
            gear = 0;
            newRpm = truncInt(float(-double(p.f(0x98)) * double(car.trackSpeed())));
        }
        else
        {
            float best = 100000.0f;
            for (int k = 2; k < p.i(0xc); ++k)
            {
                const float r = float(double(p.f(0x98 + 4 * uint32_t(k))) * double(car.trackSpeed()));
                const float d = float(std::fabs(double(r) - double(target)));
                if (d >= best) continue;
                best = d;
                gear = k;
                newRpm = truncInt(r);
            }
        }
        if (newRpm < p.i(0x174)) newRpm = p.i(0x174);
        if (gear >= 0 && car.b(0x453) != uint8_t(gear))
        {
            shiftTicks = p.i(0x14);
            car.b(0x453) = uint8_t(gear);
            car.b(0x44e) = uint8_t(gear);
        }
    }
    int32_t& rpm = car.rpm();
    if (newRpm > rpm) rpm += (newRpm - rpm) >> 3;
    else if (newRpm < rpm) rpm -= (rpm - newRpm) >> 3;
}

void nfs4AiApproachLateralTarget(const Nfs4AiWorld& w, Nfs4Rec car, float rate)
{
    float& off = car.lateralOffset();
    const float target = car.lateralTarget();
    if (car.b(0x5a9) & 0x80)
    {   // on the racing line: the target is the line itself and the offset jumps to it
        car.lateralTarget() = w.racingLine ? w.racingLine[car.slice()] : 0.0f;
        off = car.lateralTarget();
        return;
    }
    if (off == target) return;
    if (!(off >= target))
    {
        off = float(double(off) + double(rate));
        if (off > target) off = target;
    }
    else
    {
        off = float(double(off) - double(rate));
        if (off < target) off = target;
    }
}

void nfs4AiSetBacking(const Nfs4AiWorld& w, Nfs4Rec car, int mode, int ticks)
{
    auto start = [&] {
        car.backing() = 1;
        if (ticks != 0)
        {
            car.backingUntil() = w.tick + ticks;
            car.aiFlags() |= 0x40;
        }
        else car.aiFlags() &= 0xbf;
    };
    if (mode == 0) start();
    else if (mode == 1)
    {
        car.backing() = 0;
        car.aiFlags() &= 0xbf;
    }
    else if (car.backing() == 1)
    {   // toggle while backing: stop, unless a timed backing has not run out yet
        car.backing() = 0;
        if ((car.aiFlags() & 0x40) && w.tick < car.backingUntil()) car.backing() = 1;
    }
    else start();
}

void nfs4AiBackingTimeout(const Nfs4AiWorld& w, Nfs4Rec car)
{
    if (car.backing() != 1) return;
    if ((car.aiFlags() & 0x40) && w.tick > car.backingUntil()) nfs4AiSetBacking(w, car, 1, 0);
    else car.lateralOffset() = 0;
}

void nfs4AiIntegrate(const Nfs4AiWorld& w, Nfs4Rec car)
{
    const float* m = car.axes();
    float worldAccel[3], extra[3];
    vecMat(car.localForce(), m, worldAccel);
    vecMat(w.g.accel, car.v(0xa4), extra);
    float* a = car.v(0x2d0);   // world acceleration of this step
    for (int k = 0; k < 3; ++k) a[k] = float(double(worldAccel[k]) + double(extra[k]));
    float* aa = car.v(0x2dc);  // angular acceleration, local in, world out
    float t[3];
    vecMat(aa, m, t);
    for (int k = 0; k < 3; ++k) aa[k] = t[k];
    const double dt = double(*w.g.dt);
    float* v = car.velocity();
    float* om = car.angularVelocity();
    for (int k = 0; k < 3; ++k) v[k] = float(double(a[k]) * dt + double(v[k]));
    for (int k = 0; k < 3; ++k) om[k] = float(double(aa[k]) * dt + double(om[k]));
    uint32_t dbits; std::memcpy(&dbits, w.g.damping, 4);
    if (dbits & 0x7fffffff)
        for (int n = 0; n < *w.g.substeps; ++n)
            for (int k = 0; k < 3; ++k) v[k] = float(double(v[k]) * double(*w.g.damping));
    if (!(car.b(0x1f9) & 2))
    {   // the steering shown on the car: heading error * -12 in 1/255 steps, within +-127
        const int x = roundInt(double(*w.g.headingError) * -12.0 * 65536.0);
        int s = (x * 255) >> 16;
        if (s < -127) s = -127;
        if (s > 127) s = 127;
        car.i(0x464) = s;
    }
}

bool nfs4AiStep(const Nfs4AiWorld& w, Nfs4Rec car)
{
    (void)w; (void)car;
    return false;   // the dispatcher's motion modes are not ported yet
}

}
