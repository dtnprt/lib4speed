/* lib4speed physics: NFS4's AI motion step (see nfs4_ai.h). Ported part by part; each part is checked in the shadow comparison. */
#include "nfs4_ai.h"
#include <cmath>
#include <cstdlib>
#include <initializer_list>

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

namespace {

const uint8_t* sliceRec(const Nfs4AiWorld& w, int s) { return w.slices + 0x54 * s; }
float sliceF(const Nfs4AiWorld& w, int s, uint32_t off) { float f; std::memcpy(&f, sliceRec(w, s) + off, 4); return f; }
int32_t sliceI(const Nfs4AiWorld& w, int s, uint32_t off) { int32_t v; std::memcpy(&v, sliceRec(w, s) + off, 4); return v; }
int lanesLeft(const Nfs4AiWorld& w, int s) { return sliceI(w, s, 0x44); }
int lanesRight(const Nfs4AiWorld& w, int s) { return sliceI(w, s, 0x48); }
bool onRoad(const Nfs4AiWorld& w, int s, int lane) { return lane >= 6 - lanesLeft(w, s) && lane <= lanesRight(w, s) + 7; }

// +1 when the car drives in the direction of the slice numbers (AI flag 0x02 of car+0x5a9: against the race direction)
int roadDirection(const Nfs4AiWorld& w, Nfs4Rec car) { return ((car.b(0x5a9) & 2) != 0) != w.reverse ? -1 : 1; }

// s + n wrapped once, the way the original does it (by the sign of n)
int wrapAdd(const Nfs4AiWorld& w, int s, int n)
{
    const int t = s + n;
    if (n >= 0) return t >= w.sliceCount ? t - w.sliceCount : t;
    return t < 0 ? t + w.sliceCount : t;
}

float racingLineAt(const Nfs4AiWorld& w, int s) { return w.racingLine ? w.racingLine[s] : 0.0f; }
int racingLaneAt(const Nfs4AiWorld& w, int s) { return w.racingLanes ? w.racingLanes[s] >> 4 : 7; }

// out = slice centre + road right * k - car position (each step rounded to float like the original's vector temporaries)
void pointOnSlice(const Nfs4AiWorld& w, Nfs4Rec car, int s, double k, float out[3])
{
    const float* right = car.roadRight();
    for (int j = 0; j < 3; ++j)
    {
        const float side = float(double(right[j]) * k);
        const float p = sliceF(w, s, 4 * uint32_t(j)) + side;
        out[j] = p - car.position()[j];
    }
}

void targetSliceCentre(const Nfs4AiWorld& w, Nfs4Rec car, float out[3])
{
    for (int j = 0; j < 3; ++j) out[j] = sliceF(w, car.slice(), 4 * uint32_t(j)) - car.position()[j];
}

void targetFollowedCar(const Nfs4AiWorld& w, Nfs4Rec car, float out[3])
{   // straight at the followed car, take over its lateral position
    const Nfs4Rec f = w.rec(car.followed());
    for (int j = 0; j < 3; ++j) out[j] = f.position()[j] - car.position()[j];
    car.lateralOffset() = f.lateralPosition();
}

void targetAheadOfFollowedCar(const Nfs4AiWorld& w, Nfs4Rec car, float out[3])
{   // at where the followed car is in 0.4 s
    const Nfs4Rec f = w.rec(car.followed());
    const double k = double(0.400000006f);
    for (int j = 0; j < 3; ++j)
    {
        const float ahead = float(double(f.velocity()[j]) * k);
        const float p = f.position()[j] + ahead;
        out[j] = p - car.position()[j];
    }
    car.lateralOffset() = f.lateralPosition();
}

void targetOnRacingLine(const Nfs4AiWorld& w, Nfs4Rec car, float out[3])
{
    const int s = nfs4AiRacingLineSlice(w, car);
    float extra = 0;
    if (s < 0x210 && s > 0x204 && w.trackId == 10 && car.lateralOffset() < 0) extra = -10.0f;
    pointOnSlice(w, car, s, double(car.lateralOffset()) + double(extra), out);
}

void targetGivenSlice(const Nfs4AiWorld& w, Nfs4Rec car, float out[3])
{   // the slice the brain chose (car+0x5ec), at the lateral offset
    pointOnSlice(w, car, car.i(0x5ec), double(car.lateralOffset()), out);
}

void targetRacingLane(const Nfs4AiWorld& w, Nfs4Rec car, float out[3])
{   // on the racing line: the first slice of the planned lane at least 2 * |offset from the line| slices ahead
    const int dir = roadDirection(w, car);
    int n = 2 * std::abs(roundInt(double(car.lateralPosition()) - double(racingLineAt(w, car.slice()))));
    if (n < 4) n = 4;
    int at = nfs4AiRacingLineSlice(w, car);
    int ahead = at - car.slice();
    if (-car.slice() >= 0) { if (ahead >= w.sliceCount) ahead -= w.sliceCount; }
    else if (ahead < 0) ahead += w.sliceCount;
    if (ahead >= n) at = wrapAdd(w, car.slice(), dir * n);
    while (racingLaneAt(w, at) == 0) at = wrapAdd(w, at, dir);
    pointOnSlice(w, car, at, double(racingLineAt(w, at)), out);
}

}

int nfs4AiSliceDelta(const Nfs4AiWorld& w, int a, int b)
{
    const int half = w.sliceCount >> 1;
    int d = a - b;
    if (d > half) d -= w.sliceCount;
    else if (-half > d) d += w.sliceCount;
    return d;
}

float nfs4AiSliceDirectionDot(const Nfs4AiWorld& w, int a, int b)
{
    return float(double(sliceF(w, b, 0x18)) * sliceF(w, a, 0x18) + double(sliceF(w, b, 0x20)) * sliceF(w, a, 0x20));
}

int nfs4AiLookaheadSlice(const Nfs4AiWorld& w, Nfs4Rec car, float k, int lo, int hi)
{
    int n = roundInt(double(car.trackSpeed()) * double(k) * (1.0 / 6.0));
    if (n < lo) n = lo;
    if (n > hi) n = hi;
    if (car.backing() == 1) n = -n;
    return wrapAdd(w, car.slice(), roadDirection(w, car) * n);
}

int nfs4AiRacingLineSlice(const Nfs4AiWorld& w, Nfs4Rec car)
{
    const int dir = roadDirection(w, car);
    const int s = car.slice();
    const int far = nfs4AiLookaheadSlice(w, car, 1.70000005f, 4, 20);
    if (w.trackId == 10 && s > 0x224 && s < 0x236) return far;
    int at = wrapAdd(w, s, 4 * dir);
    float dot = 1.0f;
    while (nfs4AiSliceDelta(w, at, far) != 0 && !(std::fabs(double(dot)) <= 0.6))
    {
        at = wrapAdd(w, at, dir);
        dot = nfs4AiSliceDirectionDot(w, s, at);
    }
    return at;
}

bool nfs4AiLaneBlocked(const Nfs4AiWorld& w, Nfs4Rec car)
{
    if (car.b(0x1f9) & 2) return false;
    const int s = car.slice(), lane = car.lane();
    if (lane < 0 || lane >= 14) return true;
    if (onRoad(w, s, lane)) return false;
    for (int l : {lane - 1, lane + 1})
        if (onRoad(w, s, l) && l >= 0 && l < 14) return false;
    return true;
}

bool nfs4AiSteeringTarget(const Nfs4AiWorld& w, Nfs4Rec car, float out[3])
{
    const uint8_t mode = car.b(0x5a9);
    if (mode & 0x40) { targetFollowedCar(w, car, out); return true; }
    if (mode & 0x04) { targetAheadOfFollowedCar(w, car, out); return true; }
    if (mode & 0x10) { targetSliceCentre(w, car, out); return true; }
    if (mode & 0x08) { targetSliceCentre(w, car, out); return true; }
    if (mode & 0x80) { targetRacingLane(w, car, out); return true; }
    if (car.i(0x5ec) != 0 && car.i(0x5ec) != car.slice() && double(car.trackSpeed()) < 10.0) { targetGivenSlice(w, car, out); return true; }
    int32_t& blockedTicks = car.i(0x838);
    if (nfs4AiLaneBlocked(w, car))
    {   // off its lanes: back to the centre now and then, the racing line else; reset after 1000 ticks
        if (std::fabs(double(car.localVelocity()[2])) < 3.0) ++blockedTicks;
        if (blockedTicks & 0x20) targetSliceCentre(w, car, out);
        else targetOnRacingLine(w, car, out);
        if (blockedTicks > 1000)
        {
            blockedTicks = 0;
            if (!(car.aiFlags() & 1)) return false;   // the original resets the car (car_user_reset, not ported)
        }
        return true;
    }
    blockedTicks = 0;
    int32_t& slowTicks = car.i(0x5e4);
    if (double(car.trackSpeed()) > 10.0) slowTicks = 0;
    else if (slowTicks > 8) return false;            // reset (not ported)
    else if (slowTicks > 4 && !onRoad(w, car.slice(), car.lane())) { targetSliceCentre(w, car, out); return true; }
    targetOnRacingLine(w, car, out);
    return true;
}

bool nfs4AiHeadingError(const Nfs4AiWorld& w, Nfs4Rec car)
{
    const int32_t h = car.i(0x208);   // heading in 1/1024 turns
    const double heading = h > 0 ? double(h) * 0.00097656 : double(h + 0x200) * 0.0009765625 + 0.5;
    *w.g.heading = float(heading);
    float t[3];
    if (!nfs4AiSteeringTarget(w, car, t)) return false;
    for (int j = 0; j < 3; ++j) car.target()[j] = t[j];
    const double dir = std::atan2(double(car.target()[0]), double(car.target()[2])) * 0x1.45f306dc9d73ep-3;   // the original's 1/2pi (not the exact one)
    *w.g.targetDirection = float(dir);
    if (!(0.0 <= dir)) *w.g.targetDirection = float(1.0 + double(*w.g.targetDirection));
    const double err = double(*w.g.heading) - double(*w.g.targetDirection);
    *w.g.headingError = float(err);
    if (!(err >= -0.5)) *w.g.headingError = float(1.0 + err);
    const double e2 = double(*w.g.headingError);
    if (e2 > 0.5) *w.g.headingError = float(e2 + -1.0);
    return true;
}

namespace {

inline float tune(const Nfs4AiWorld& w, uint32_t off) { return w.tuning[off / 4]; }
inline float pickLE(float a, float b) { return a <= b ? a : b; }   // the original's min idiom: keeps a when a <= b (and for NaN)
inline float pickGE(float a, float b) { return a >= b ? a : b; }   // the max idiom: keeps a when a >= b
inline float clampSym(float x, float lim) { return pickGE(pickLE(x, lim), -lim); }
inline uint32_t bitsOf(float f) { uint32_t b; std::memcpy(&b, &f, 4); return b; }
constexpr double kTwoPiD = 0x1.921fb53c8d4f1p+2;   // the original's 2 pi (6.2831853)
constexpr float kTwoPiF = 0x1.921fb6p+2f;

// local = v * transpose(axes): the components along the body axes, sums in double
void toLocal(const float* v, const float* ax, float* out)
{
    double r[3];
    for (int j = 0; j < 3; ++j) r[j] = (double(v[0]) * ax[3 * j] + double(v[1]) * ax[3 * j + 1]) + double(v[2]) * ax[3 * j + 2];
    for (int j = 0; j < 3; ++j) out[j] = float(r[j]);
}

double length3(const float* v) { return std::sqrt((double(v[1]) * v[1] + double(v[0]) * v[0]) + double(v[2]) * v[2]); }

}

float nfs4AiBrakeDecel(const Nfs4AiWorld& w, Nfs4Rec car, float speedError)
{
    (void)w;
    uint8_t& braking = car.b(0x451);
    if (braking == 0xff && (bitsOf(car.desiredSpeed()) & 0x7fffffff) == 0 && std::fabs(double(speedError)) < 0.5) return 0.0f;
    braking = 0xff;
    float d = w.rec(car.perfAddress()).f(0x18c);
    if (car.b(0x1f8) & 0x20) d = float(double(d) * 2.0);
    if (0.0 > double(car.localVelocity()[2])) d = float(double(d) * 2.0);
    if (car.b(0x1f9) & 2) return float(double(d) * 3.0);
    if ((bitsOf(car.trackSpeed()) & 0x7fffffff) == 0) return d;
    if (double(speedError) > double(-5.0f)) braking = 0;
    return d;
}

int nfs4AiDriverStyle(const Nfs4AiWorld& w, Nfs4Rec car)
{
    const int driver = w.rec(car.u(0x218)).i(0x6c);
    int s = w.driverStyles[8 * driver];
    if (s < w.styleMin) return w.styleMin;
    if (s > w.styleMax) s = w.styleMax;
    return s;
}

float nfs4AiAccelFromTable(const Nfs4AiWorld& w, Nfs4Rec car)
{
    const Nfs4Rec p = w.rec(car.perfAddress());
    car.b(0x451) = 0;
    const bool police = car.b(0x1f8) & 0x20, special = car.b(0x1f9) & 2, racer = car.b(0x1f8) & 1;
    float top;   // the speed the car may reach
    if (police) top = car.f(0x6e4);
    else if (special && car.i(0x800) == 1) top = float(double(p.f(0x180)) * double(1.04999995f));
    else top = p.f(0x180);
    if (special)
    {
        if (racer && car.trackSpeed() > top) return 0.0f;
    }
    else
    {
        if ((w.gameMode == 0 || w.gameMode == 2) && (bitsOf(car.f(0x578)) & 0x7fffffff))
            top = float(double(top) * double(float(1.0 - double(car.f(0x578)) * double(0.460000008f))));   // body damage
        if (racer && !(double(top) * double(car.f(0x81c)) >= double(car.trackSpeed()))) return 0.0f;
    }
    if (car.trackSpeed() > top) return float(double(car.trackSpeed()) * -0.01);
    int idx = roundInt(double(car.trackSpeed()) + -0.5);
    if (idx >= 0x6f) idx = 0x6f;
    if (idx <= 0) idx = 0;
    float a = p.f(0x2a4 + 4 * uint32_t(idx));
    if (car.i(0xf4) > 100)
    {   // late in the race
        if (w.skill == 0) a = float(double(a) * double(0.899999976f));
        else if (w.skill == 1) a = float(double(a) * double(0.949999988f));
        if (w.raceOptionBoost == 2) a = float(double(a) * double(1.04999995f));
    }
    a = float(double(nfs4AiSurfaceGrip(w, car)) * double(a));
    if (car.i(0x690) > 0) a = float(double(a) * double(1.29999995f));
    if (special && car.i(0x800) == 1)
    {   // chasing: faster when behind or far from the target, by the lateral distance (car+0x7fc) when close
        const int d = car.slice() - w.rec(w.pursuitTarget).slice();
        if (car.b(0x1f8) & 0x80) a = float(double(a) * double(1.14999998f));
        else if (d <= -8 || d >= 0x14) a = float(double(a) * 1.5);
        else
        {
            int side = car.i(0x7fa) >> 16;
            if (side <= 0) side = -side;
            if (side > 10) a = float(double(a) * double(1.39999998f));
            else if (side > 5) a = float(double(a) * double(1.29999995f));
            else a = float(double(a) * double(1.20000005f));
        }
    }
    if ((car.b(0x1f8) & 0x10) && idx < 2) a = pickLE(a, 12.0f);
    if ((car.b(0x1f8) & 8) && !special)
    {
        const int style = nfs4AiDriverStyle(w, car);
        if (style == 0) a = float(double(a) * 0.98);
        else if (style == 1) a = float(double(a) * 0.99);
    }
    if ((w.gameMode == 0 || w.gameMode == 2) && !special)
    {   // damage of the body parts slows the car
        float k = float((double(car.f(0x560)) + double(car.f(0x564))) * 0.5);
        k = float(double(k) * double(0.25f));
        a = float((1.0 - double(k)) * double(a));
        k = float(double(0.25f) * double(car.f(0x57c)));
        a = float((1.0 - double(k)) * double(a));
        k = float(double(car.f(0x578)) * double(0.100000001f));
        a = float((1.0 - double(k)) * double(a));
    }
    if (racer)
    {   // pitch: the slope the car stands on against the car's own
        const float off = float(double(p.f(0x184)) + double(-0.5f));
        const float k = p.f(0x20c);
        const float x = float(-double(car.f(0x50)) * double(2.0f));
        const float y = float(std::fabs(double(x) - double(off)));
        float c;
        if (!(y >= 0.0f)) c = 0.0f;
        else c = y <= 0.100000001f ? y : 0.100000001f;
        const float m = float(std::fabs(double(x)) * double(c));
        const float f = float(1.0 - double(m) * double(k));
        a = float(double(a) * double(f));
    }
    return a;
}

void nfs4AiLowSpeedYawDamping(const Nfs4AiWorld& w, Nfs4Rec car)
{
    if (int32_t(bitsOf(car.localVelocity()[2])) > 0x410f0cb3) return;   // forward faster than 8.94 m/s (compared as integer bits)
    const float* ax = car.axes();
    float lw[3];
    toLocal(car.angularVelocity(), ax, lw);
    const float vx = car.localVelocity()[0], vz = car.localVelocity()[2];
    const double ax0 = std::fabs(double(vx)), az = std::fabs(double(vz));
    const double perfK = double(w.rec(car.perfAddress()).f(0x210));
    auto damp = [&] {
        const float k = float(std::fabs(double(lw[1])) * double(kTwoPiF) * perfK * 0.5);
        if (az >= double(k) || ax0 >= double(k)) return;
        float r = float(double(vz) / double(k));
        r = float(std::fabs(double(r)));
        r = pickLE(0.980000019f, r);
        lw[1] = float(double(lw[1]) * double(r));
    };
    if (az > double(float(ax0))) damp();
    else if (az < double(float(ax0)) && !(length3(car.localVelocity()) >= 2.0)) damp();
    vecMat(lw, ax, car.angularVelocity());
}

void nfs4AiSlowMotion(const Nfs4AiWorld& w, Nfs4Rec car)
{
    using namespace Nfs4AiTune;
    *reinterpret_cast<uint32_t*>(w.g.damping) = 0;
    const float he = *w.g.headingError;
    const double spin = double(car.f(0x19c));
    // yaw rate wanted: towards the target, within the mode's limits and a limit by speed
    float yaw = float(-double(he) * double(tune(w, slowYawGain)));
    yaw = clampSym(yaw, tune(w, slowYawMax));
    const float yawLim = float(std::fabs(spin * double(tune(w, slowYawPerSpeed))));
    yaw = clampSym(yaw, yawLim);
    // lateral speed wanted: the forward speed turned by the heading error
    const double s = 0.0 <= double(he) ? std::sin(double(he) * kTwoPiD) : -std::sin((double(he) + 1.0) * kTwoPiD);
    float lat = float(s * double(car.localVelocity()[2]));
    lat = clampSym(lat, tune(w, slowLatMax));
    const float latLim = float(std::fabs(spin * double(tune(w, slowLatPerSpeed))));
    lat = clampSym(lat, latLim);
    const float yawErr = float(double(car.localAngular()[1]) - double(yaw));
    const float yawAcc = clampSym(float(-double(yawErr) * double(tune(w, slowYawAccGain))), tune(w, slowYawAccMax));
    const float latErr = float(double(car.localVelocity()[0]) - double(lat));
    const float latAcc = clampSym(float(-double(latErr) * double(tune(w, slowLatAccGain))), tune(w, slowLatAccMax));
    const float want = pickLE(float(std::fabs(double(car.desiredSpeed()))), 16.4109001f);
    float lon;
    const float vz = car.localVelocity()[2];
    if (car.backing() == 0)
    {
        const float err = float(double(want) - double(vz));
        lon = 1.0 >= double(err) ? -nfs4AiBrakeDecel(w, car, err) : nfs4AiAccelFromTable(w, car);
    }
    else
    {
        lon = -double(want) >= double(vz) ? -nfs4AiBrakeDecel(w, car, 0.0f) : nfs4AiAccelFromTable(w, car);
        lon = -lon;
    }
    float* f = car.localForce();
    f[0] = latAcc; f[1] = 0; f[2] = lon;
    w.g.accel[0] = w.g.accel[1] = w.g.accel[2] = 0;
    float* aa = car.v(0x2dc);
    aa[0] = 0; aa[1] = yawAcc; aa[2] = 0;
    if (car.b(0x1f8) & 8) nfs4AiLowSpeedYawDamping(w, car);
}

float nfs4AiLateralSpeedAhead(const Nfs4AiWorld& w, Nfs4Rec car)
{
    const int s = wrapAdd(w, car.slice(), 2 * roadDirection(w, car));
    const float* v = car.velocity();
    return float((double(v[0]) * sliceF(w, s, 0x24) + double(v[1]) * sliceF(w, s, 0x28)) + double(v[2]) * sliceF(w, s, 0x2c));
}

void nfs4AiFastMotion(const Nfs4AiWorld& w, Nfs4Rec car)
{
    using namespace Nfs4AiTune;
    const int dir = roadDirection(w, car);
    bool braking = false;
    *reinterpret_cast<uint32_t*>(w.g.damping) = 0;
    const float latAhead = nfs4AiLateralSpeedAhead(w, car);
    const float one = 1.0f;
    const float he = *w.g.headingError;
    float yaw = clampSym(float(-double(he) * double(tune(w, fastYawGain))), tune(w, fastYawMax));
    const float latErr = float(double(car.lateralPosition()) - double(car.lateralOffset()));
    float lat = clampSym(float(-double(latErr) * double(tune(w, fastLatGain))), tune(w, fastLatMax));
    lat = clampSym(lat, float(double(car.f(0x19c)) * 0.5));
    if (!(car.trackSpeed() >= tune(w, fastLowSpeed)))
    {
        lat = clampSym(lat, float(double(car.trackSpeed()) * double(tune(w, fastLatPerSpeed))));
        yaw = clampSym(yaw, float(double(car.trackSpeed()) * double(tune(w, fastYawPerSpeed))));
    }
    const float yawErr = float(double(car.localAngular()[1]) - double(yaw));
    const float yawAcc = clampSym(float(-double(yawErr) * double(tune(w, fastYawAccGain))), tune(w, fastYawAccMax));
    const bool chasing = (car.b(0x1f9) & 2) && car.i(0x800) == 1;
    float k = float(double(car.localVelocity()[2]) * double(0.00150000001f) + 1.0);
    if (chasing) k = 10.0f;
    float latAccMax = float(double(tune(w, fastLatAccMax)) * double(k));
    float latAccGain = float(double(tune(w, fastLatAccGain)) * double(k));
    if (!(1.0f >= car.f(0x81c)))
    {
        latAccMax = float(double(latAccMax) * double(car.f(0x81c)));
        latAccGain = float(double(car.f(0x81c)) * double(latAccGain));
    }
    const float latDiff = float(double(latAhead) - double(lat));
    float latAcc = float(double(-dir) * double(latDiff) * double(latAccGain));
    latAcc = clampSym(latAcc, latAccMax);
    latAcc = float(double(latAcc) * double(one));
    const float speedErr = float(double(dir) * double(car.desiredSpeed()) - double(dir) * double(car.f(0x820)));
    float lon = 0.0 >= double(speedErr) ? -nfs4AiBrakeDecel(w, car, speedErr) : nfs4AiAccelFromTable(w, car);
    if (!(0.0f <= lon)) braking = true;
    if (!chasing && int32_t(bitsOf(car.trackSpeed())) > 0x410f0cb3 && !(0.0f >= lon))
    {   // turning costs speed: grip, the heading error and the car's understeer
        const float grip = nfs4AiSurfaceGrip(w, car);
        const Nfs4Rec p = w.rec(car.perfAddress());
        const float neg = -p.f(0x1fc);
        const float arg = float(std::fabs(double(he) * double(0.5f)));
        const double sn = std::sin(double(arg) * 0x1.921fb2c756dafp+2);   // the original's 2 pi here (6.283184714)
        float loss = float(sn * double(grip) * double(neg) * double(4.0f) * double(0.800000012f) * double(p.f(0x200)));
        if (w.gameMode == 0 || w.gameMode == 2)
        {
            float d = float((((double(car.f(0x558)) + double(car.f(0x55c))) + double(car.f(0x568))) + double(car.f(0x56c))) * 0.25);
            d = float(double(d) * double(0.25f));
            loss = float((1.0 + double(d)) * double(loss));
        }
        if (!(0.0f <= loss)) lon = float(double(lon) + double(loss));
    }
    if (!chasing && !(0.0f <= car.localVelocity()[2])) lon = -lon;
    if (!chasing) lon = float(double(lon) * double(one));
    const float slide = float(std::fabs(double(latAhead)) + double(-7.0f));
    if (!(0.0f >= slide))
    {
        car.f(0x510) = float(double(slide) * 0.15);
        car.f(0x514) = braking ? float(double(slide) * 0.5) : 0.0f;
    }
    else car.f(0x510) = car.f(0x514) = 0;
    float* f = car.localForce();
    f[0] = f[1] = f[2] = 0;
    w.g.accel[1] = 0;
    w.g.accel[0] = float(double(dir) * double(latAcc));
    w.g.accel[2] = float(double(dir) * double(lon));
    float* aa = car.v(0x2dc);
    aa[0] = 0; aa[1] = yawAcc; aa[2] = 0;
}

void nfs4AiNormalMotion(const Nfs4AiWorld& w, Nfs4Rec car)
{
    using namespace Nfs4AiTune;
    const float gain = 1.0f;   // the original keeps a factor 1 here (all forces are multiplied by it)
    bool wiggle = false;
    *w.g.damping = float(1.0 - (1.0 - double(gain)) * 0.05);
    const double spin = double(car.f(0x19c));
    float yaw = clampSym(float(-double(*w.g.headingError) * double(tune(w, normYawGain))), tune(w, normYawMax));
    float lat = float(double(yaw) * 10.0);
    yaw = clampSym(yaw, float(std::fabs(spin * double(tune(w, normYawPerSpeed)))));
    lat = clampSym(lat, tune(w, normLatMax));
    lat = clampSym(lat, car.f(0x19c));
    lat = clampSym(lat, float(std::fabs(spin * double(tune(w, normLatPerSpeed)))));
    const float yawErr = float(double(car.localAngular()[1]) - double(yaw));
    float yawAcc = clampSym(float(-double(yawErr) * double(tune(w, normYawAccGain))), tune(w, normYawAccMax));
    const float latErr = float(double(car.localVelocity()[0]) - double(lat));
    float latAcc = clampSym(float(-double(latErr) * double(tune(w, normLatAccGain))), tune(w, normLatAccMax));
    const float speedErr = float(std::fabs(double(car.desiredSpeed())) - double(car.localVelocity()[2]));
    float lon;
    if (!(1.0 >= double(speedErr)))
    {
        lon = nfs4AiAccelFromTable(w, car);
        if ((car.b(0x1f8) & 8) && car.i(0xf4) < 0x14 && double(lon) == double(w.rec(car.perfAddress()).f(0x2a4)))
        {   // standing start: one car (by the random generator) gets a kick sideways and a yaw
            const uint32_t prod = *w.randomState * *w.randomMultiplier;
            *w.randomLast = prod;
            *w.randomState = prod & 0xffff;
            const uint32_t x = ((prod & 0xffff00) >> 8) * 2;
            if (((x << 3) - x) >> 16 == uint32_t(car.i(0x1e8)))
            {
                latAcc = float(double(latAcc) + double(0.5f));
                yawAcc = float(double(latAcc) * 0.5 + double(yawAcc));
                wiggle = true;
            }
        }
    }
    else lon = -nfs4AiBrakeDecel(w, car, speedErr);
    lon = float(double(lon) * double(gain));
    latAcc = float(double(latAcc) * double(gain));
    yawAcc = float(double(0.5f >= gain ? 0.5f : gain) * double(yawAcc));
    const float slide = float(std::fabs(double(car.localVelocity()[0])) + double(-3.0f));
    if (!(0.0 >= double(slide)))
    {   // sliding sideways: on a slippery surface now and then less lateral grip and more yaw (by skill)
        car.f(0x510) = slide;
        car.f(0x514) = slide;
        const float grip = nfs4AiSurfaceGrip(w, car);
        if (!(1.0 <= double(grip)) && !(double(grip) >= double((w.tick >> 2) & 7) * 0.25) && (car.b(0x1f8) & 8))
        {
            const int style = nfs4AiDriverStyle(w, car);
            bool slip;
            if (uint32_t(style) < 1) slip = true;
            else if (style == 1) slip = (w.tick & 0x20) != 0;
            else slip = (w.tick & 0x60) == 0;
            if (slip)
            {
                if (uint32_t(w.skill) < 1) { latAcc = float(double(latAcc) * 0.8); yawAcc = float(double(yawAcc) * 1.5); }
                else if (w.skill == 1) { latAcc = float(double(latAcc) * 0.9); yawAcc = float(double(yawAcc) * 1.25); }
                else if (w.skill == 2) { latAcc = float(double(latAcc) * 0.95); yawAcc = float(double(yawAcc) * 1.1); }
            }
        }
    }
    else car.f(0x510) = car.f(0x514) = 0;
    if (wiggle) car.f(0x514) = 10.0f;
    float* f = car.localForce();
    f[0] = latAcc; f[1] = 0; f[2] = lon;
    w.g.accel[0] = w.g.accel[1] = w.g.accel[2] = 0;
    float* aa = car.v(0x2dc);
    aa[0] = 0; aa[1] = yawAcc; aa[2] = 0;
}

namespace {

// standing start (normal modes): one car, picked by the random generator, gets a kick sideways and a yaw
bool standingStartKick(const Nfs4AiWorld& w, Nfs4Rec car, float lon, float& latAcc, float& yawAcc)
{
    if (!((car.b(0x1f8) & 8) && car.i(0xf4) < 0x14 && double(lon) == double(w.rec(car.perfAddress()).f(0x2a4)))) return false;
    const uint32_t prod = *w.randomState * *w.randomMultiplier;
    *w.randomLast = prod;
    *w.randomState = prod & 0xffff;
    const uint32_t x = ((prod & 0xffff00) >> 8) * 2;
    if (((x << 3) - x) >> 16 != uint32_t(car.i(0x1e8))) return false;
    latAcc = float(double(latAcc) + double(0.5f));
    yawAcc = float(double(latAcc) * 0.5 + double(yawAcc));
    return true;
}

// sliding on a slippery surface: now and then (by the tick and the driver's style) the car is let slip
bool slipNow(const Nfs4AiWorld& w, Nfs4Rec car, float grip)
{
    if (1.0 <= double(grip) || double(grip) >= double((w.tick >> 2) & 7) * 0.25 || !(car.b(0x1f8) & 8)) return false;
    const int style = nfs4AiDriverStyle(w, car);
    if (uint32_t(style) < 1) return true;
    if (style == 1) return (w.tick & 0x20) != 0;
    return (w.tick & 0x60) == 0;
}

}

void nfs4AiSlipMotion(const Nfs4AiWorld& w, Nfs4Rec car)
{
    using namespace Nfs4AiTune;
    const float gain = 1.0f;
    bool wiggle = false;
    const Nfs4Rec p = w.rec(car.perfAddress());
    const float* lv = car.localVelocity();
    const float slipAngle = float(std::atan2(double(lv[0]), double(lv[2])) * 0x1.45f308dcd99b8p-3);   // turns (the original's 1/2pi)
    const float grip = nfs4AiSurfaceGrip(w, car);
    *w.g.damping = float(1.0 - (1.0 - double(gain)) * 0.05);
    const double spin = double(car.f(0x19c));
    float yaw = clampSym(float(-double(*w.g.headingError) * double(tune(w, slipYawGain))), tune(w, slipYawMax));
    float lat = float(double(yaw) * 10.0);
    yaw = clampSym(yaw, float(std::fabs(spin * double(tune(w, slipYawPerSpeed)))));
    lat = clampSym(lat, tune(w, slipLatMax));
    lat = clampSym(lat, car.f(0x19c));
    lat = clampSym(lat, float(std::fabs(spin * double(tune(w, slipLatPerSpeed)))));
    const float yawErr = float(double(car.localAngular()[1]) - double(yaw));
    float yawAcc = float(-double(yawErr) * double(tune(w, slipYawAccGain)));
    yawAcc = clampSym(float(double(yawAcc) * 0.5), tune(w, slipYawAccMax));
    const float latErr = float(double(lv[0]) - double(lat));
    float latAcc = clampSym(float(-double(latErr) * double(tune(w, slipLatAccGain))), tune(w, slipLatAccMax));
    const float speedErr = float(std::fabs(double(car.desiredSpeed())) - double(lv[2]));
    float lon;
    if (!(1.0 >= double(speedErr)))
    {
        lon = nfs4AiAccelFromTable(w, car);
        wiggle = standingStartKick(w, car, lon, latAcc, yawAcc);
    }
    else lon = -nfs4AiBrakeDecel(w, car, speedErr);
    // the slip angle pushes the car sideways and, above 8.94 m/s, costs speed
    const float side = float(std::fabs(double(slipAngle)) * double(4.0f) * -double(lv[0]) * double(grip) * double(p.f(0x1fc)));
    latAcc = float(double(latAcc) + double(side));
    if (int32_t(bitsOf(car.trackSpeed())) > 0x410f0cb3)
    {
        float loss = float(std::fabs(double(slipAngle)) * double(4.0f) * -double(lv[2]) * double(grip) * double(p.f(0x1fc)) * double(0.25f));
        if (w.gameMode == 0 || w.gameMode == 2)
        {
            float d = float((((double(car.f(0x558)) + double(car.f(0x55c))) + double(car.f(0x568))) + double(car.f(0x56c))) * 0.25);
            d = float(double(d) * double(0.25f));
            loss = float((1.0 + double(d)) * double(loss));
        }
        lon = float(double(lon) + double(loss));
    }
    yawAcc = float(double(yawAcc) - double(lv[0]) * 0.0125);
    car.f(0x510) = car.f(0x514) = 0;
    lon = float(double(lon) * double(gain));
    latAcc = float(double(latAcc) * double(gain));
    yawAcc = float(double(0.5f >= gain ? 0.5f : gain) * double(yawAcc));
    const float absVx = float(std::fabs(double(lv[0])));
    const float slide = float((std::fabs(double(side)) + double(absVx)) + double(-3.0f));
    if (!(0.0 >= double(slide)))
    {
        if (int32_t(bitsOf(slide)) > 0x40000000) car.f(0x510) = float(double(slide) * double(0.25f));
        car.f(0x514) = float(double(slide) * double(0.5f));
        if (slipNow(w, car, grip))
        {
            float k = 1.0f;
            if (w.gameMode == 0 || w.gameMode == 2)
            {
                const float d = float((((double(car.f(0x568)) + double(car.f(0x56c))) + double(car.f(0x570))) + double(car.f(0x574))) * 0.25);
                k = float(1.0 - double(d) * double(0.5f));
            }
            const double two = double(2.0f) - double(k);
            if (uint32_t(w.skill) < 1) { latAcc = float(double(k) * 0.8 * double(latAcc)); yawAcc = float(two * 1.5 * double(yawAcc)); }
            else if (w.skill == 1) { latAcc = float(double(k) * 0.9 * double(latAcc)); yawAcc = float(two * 1.25 * double(yawAcc)); }
            else if (w.skill == 2) { latAcc = float(double(k) * 0.95 * double(latAcc)); yawAcc = float(two * 1.1 * double(yawAcc)); }
        }
    }
    if (wiggle) car.f(0x514) = 10.0f;
    float* f = car.localForce();
    f[0] = latAcc; f[1] = 0; f[2] = lon;
    w.g.accel[0] = w.g.accel[1] = w.g.accel[2] = 0;
    float* aa = car.v(0x2dc);
    aa[0] = 0; aa[1] = yawAcc; aa[2] = 0;
}

void nfs4AiAirborneDamping(Nfs4Rec car)
{
    // airborne or tipped AI car: velocity across the road and spin about the road's up axis fade out (when the road frame
    // is level enough and the car not wrecked); the factor car+0x2c is the road frame's forward z
    if (car.i(0xdc) > 0x3e4ccccd || !(double(car.f(0xb4)) >= 0.5) || car.w(0x1a4) != 0) return;
    float lin = float(double(car.f(0x2c)) * 0.95);
    float ang = car.f(0x2c);
    if (car.b(5) != 0)
    {
        lin = float(double(lin) * 0.5);
        ang = float(double(ang) * double(0.5f));
    }
    const float* road = car.v(0xa4);
    float l[3];
    toLocal(car.velocity(), road, l);
    l[0] = float(double(l[0]) * double(lin));
    l[2] = float(double(l[2]) * double(lin));
    vecMat(l, road, car.velocity());
    toLocal(car.angularVelocity(), road, l);
    l[1] = float(double(l[1]) * double(ang));
    vecMat(l, road, car.angularVelocity());
}

void nfs4AiRollOut(const Nfs4AiWorld& w, Nfs4Rec car)
{
    (void)w;
    if (car.w(0x1a4) != 0 || car.i(0x80) < 0x3f666666) return;   // in the air or not upright (up.y < 0.9, compared as bits)
    car.i(0x510) = car.i(0x514) = car.i(0x4e4) = car.i(0x500) = car.i(0x464) = 0;
    car.b(0x450) = car.b(0x454) = car.b(0x455) = 0;
    car.b(0x451) = 0xff;
    car.b(0x4ec) |= 2;
    float* lv = car.localVelocity();
    lv[2] = float(double(lv[2]) * (double(car.f(0x19c)) >= 22.3515 ? 0.98 : 0.95));
    lv[0] = float(double(lv[0]) * 0.85);
    car.localAngular()[1] = float(double(car.localAngular()[1]) * 0.5);
    const double vz = double(lv[2]);
    if (!(vz >= 5.0) && !(vz <= -10.0)) lv[2] = float(vz * 0.5);
    else car.f(0x514) = float(std::fabs(double(lv[2])) * 0.1);
    if (!(std::fabs(double(car.localAngular()[1])) <= 0.2)) car.f(0x514) = float(std::fabs(double(car.localAngular()[1])) + double(car.f(0x514)));
    const float absVx = float(std::fabs(double(lv[0])));
    if (std::fabs(double(lv[2])) < double(absVx))
    {
        car.f(0x510) = absVx;
        car.f(0x514) = absVx;
        lv[0] = float(double(lv[0]) * 0.2);
    }
    vecMat(lv, car.axes(), car.velocity());
    vecMat(car.localAngular(), car.axes(), car.angularVelocity());
}

bool nfs4AiDispatchMotionMode(const Nfs4AiWorld& w, Nfs4Rec car)
{
    if (car.w(0x1a4) != 0) return true;
    if (car.i(0x44) < 0x3e99999a) { nfs4AiAirborneDamping(car); return true; }   // tipped (up.y < 0.3)
    if (car.b(0x46f) != 0)
    {   // wrecked
        nfs4AiRollOut(w, car);
        nfs4AiEngineRpmAndGear(w, car);
        return true;
    }
    nfs4AiApproachLateralTarget(w, car, 0.200000003f);
    nfs4AiEngineRpmAndGear(w, car);
    nfs4AiBackingTimeout(w, car);
    if (!nfs4AiHeadingError(w, car)) return false;
    const float grip = nfs4AiSurfaceGrip(w, car);
    if (car.backing() == 1 || !(0.0f <= car.localVelocity()[2]))
    {
        nfs4AiSlowMotion(w, car);
        nfs4AiIntegrate(w, car);
        return true;
    }
    bool normal = false;
    if (!(car.b(0x1f9) & 2))
    {
        const int s = car.slice();
        const double left = -(double(sliceI(w, s, 0x44)) * double(sliceF(w, s, 0x38)));
        const double right = double(sliceI(w, s, 0x48)) * double(sliceF(w, s, 0x3c));
        const double lat = double(car.lateralPosition());
        if (left > lat || right < lat) normal = true;                                                        // off the lanes
        else if (double(grip) * double(0.0399999991f) < std::fabs(double(*w.g.headingError))) normal = true;   // pointing off on a slippery surface
        else if (w.tick < car.i(0x5e8)) normal = true;
        else if (double(car.f(0x19c)) > 2.5)
        {
            const float half = float(double(car.localVelocity()[2]) * double(0.5f));
            if (std::fabs(double(car.localVelocity()[0])) > double(half)) normal = true;                        // sliding
        }
    }
    if (normal)
    {
        if (w.tick < car.i(0x5e8)) nfs4AiNormalMotion(w, car);
        else nfs4AiSlipMotion(w, car);
    }
    else if (double(car.trackSpeed()) >= 13.4109) nfs4AiFastMotion(w, car);
    else nfs4AiSlowMotion(w, car);
    nfs4AiIntegrate(w, car);
    return true;
}

int nfs4HeadingDifference(int a, int b)
{
    if (a >= 0 && b >= 0) return a - b;
    if (a >= 0) { const int d = a - b; return d > 0x200 ? d - 0x400 : d; }
    if (b >= 0) { const int d = b - a; return d > 0x200 ? 0x400 - d : -d; }
    return a - b;
}

float nfs4Distance(const float* a, const float* b)
{
    const float d[3] = {float(double(a[0]) - b[0]), float(double(a[1]) - b[1]), float(double(a[2]) - b[2])};
    return float(length3(d));
}

bool nfs4AiHumanNear(const Nfs4AiWorld& w, Nfs4Rec car, Nfs4Rec human)
{
    float range = 150.0f;
    if (car.i(0x5f4) == 0)
    {
        if (w.nearRangeA) range = float(double(range) * 0.9);
        if (w.nearRangeB) range = float(double(range) * 0.6);
    }
    return !(nfs4Distance(car.position(), human.position()) >= range);
}

void nfs4AiMarkHumanNear(const Nfs4AiWorld& w, Nfs4Rec car)
{
    car.b(0x69c) &= 0xfe;
    for (int i = 0; i < w.humanCount; ++i)
        if (nfs4AiHumanNear(w, car, w.rec(w.humanCars[i]))) { car.b(0x69c) |= 1; break; }
}

void nfs4AiTurnedAround(Nfs4Rec car, bool reverse)
{
    if (!(car.b(0x5a9) & 0x10)) return;
    const int roadHeading = (uint32_t(car.i(0x5a8) & 0x200) ^ uint32_t(reverse)) != 0 ? nfs4HeadingDifference(car.i(0xd4), -0x200) : car.i(0xd4);
    int d = nfs4HeadingDifference(roadHeading, car.i(0x208));
    d = d > 0 ? d : -d;
    if (d > 200 && d < 300) car.b(0x5a9) &= 0xef;
}

void nfs4AiPullOverStop(Nfs4Rec car)
{
    if (car.b(0x5a9) & 1) car.i(0x804) = 0;
}

void nfs4AiClearLaneVotes(const Nfs4AiWorld& w)
{
    w.brainI(0x9c) = w.brainI(0xa0) = w.brainI(0x98) = 0;
}

void nfs4AiDropBlockedLaneVotes(const Nfs4AiWorld& w)
{
    if (w.brainI(0x104) != 0 && w.brainI(0x98) != 0) w.brainI(0x98) = 0;
    if (w.brainI(0x108) != 0 && w.brainI(0x9c) != 0) w.brainI(0x9c) = 0;
    if (w.brainI(0x10c) != 0 && w.brainI(0xa0) != 0) w.brainI(0xa0) = 0;
}

int nfs4TrackLaneAt(const Nfs4AiWorld& w, int slice, float lateral)
{
    const bool left = 0.0f > lateral;
    const float side = sliceF(w, slice, left ? 0x38 : 0x3c);
    const float at = left ? float(double(side) * double(0.5f) + double(lateral)) : float(double(lateral) - double(side) * double(0.5f));
    const float inv = w.laneInverse[int(std::nearbyint(double(side) * double(4.0f)))];
    int lane = (left ? 6 : 7) + int(std::nearbyint(double(float(double(at) * double(inv)))));
    if (lane < 0) lane = 0;
    if (lane > 13) lane = 13;
    return lane;
}

void nfs4AiLaneSpan(const Nfs4AiWorld& w, Nfs4Rec car)
{
    const int s = car.slice();
    car.i(0x5c4) = nfs4TrackLaneAt(w, s, car.lateralPosition());
    car.i(0x5c8) = nfs4TrackLaneAt(w, s, float((double(car.lateralPosition()) - double(car.f(0x214))) + 0.5));
    car.i(0x5cc) = nfs4TrackLaneAt(w, s, float((double(car.lateralPosition()) + double(car.f(0x214))) + -0.5));
}

namespace {
// the brain's scratch (offsets)
enum : uint32_t { kAhead = 0x2c, kAheadDist = 0x38, kBehind = 0x44, kBehindDist = 0x50, kAheadOwn = 0x5c, kBehindOwn = 0x62,
                  kPoliceBehind = 0x70, kVotes = 0x74 };
int againstOrder(const Nfs4AiWorld& w, Nfs4Rec car) { return ((car.b(0x5a9) & 2) ? 0 : 1) ^ int(w.reverse); }
}

void nfs4AiLaneSideScore(const Nfs4AiWorld& w, Nfs4Rec car)
{
    if (w.sideRuleOff) return;
    const int lane = car.i(0x5c4);
    int32_t &left = w.brainI(kVotes), &own = w.brainI(kVotes + 4), &right = w.brainI(kVotes + 8);
    const bool keep = (againstOrder(w, car) != 0 && w.sideRule == 1) || (againstOrder(w, car) == 0 && w.sideRule == -1);
    if (keep)
    {
        if (lane - 1 >= 7) ++left; else left -= 3;
        if (lane >= 7) ++own; else own -= 3;
        if (lane + 1 >= 7) ++right;
        return;
    }
    if (lane - 1 < 7) ++left;
    if (lane < 7) ++own; else own -= 3;
    if (lane + 1 < 7) ++right; else right -= 3;
}

void nfs4AiScanCarsAround(const Nfs4AiWorld& w, Nfs4Rec car)
{
    int reach = int(std::trunc(double(car.trackSpeed()) * 2.0 * 0.21666666666666667));
    if (reach < 10) reach = 10;
    const int dir = againstOrder(w, car) ? 1 : -1;
    struct Near { uint32_t a; int d; };
    Near near[32];
    int n = 0;
    for (int k = 0; k < w.carCount; ++k)
    {
        if (k == car.i(0x1e8)) continue;
        const Nfs4Rec o = w.rec(w.cars[k]);
        if (o.b(4) == 0) continue;
        const int d = dir * nfs4AiSliceDelta(w, o.slice(), car.slice());
        if ((d > 0 ? d : -d) <= reach && n < 32) near[n++] = {w.cars[k], d};
    }
    for (int k = 0; k < 3; ++k) { w.brainI(kAheadDist + 4 * k) = reach; w.brainI(kBehindDist + 4 * k) = -reach; }
    const int me = car.i(0x5c4);
    for (int j = 0; j < n; ++j)
    {
        const Nfs4Rec o = w.rec(near[j].a);
        int lo, hi, own;
        if (o.i(0x5c8) != o.i(0x5cc)) { lo = o.i(0x5c8) - me + 1; own = o.i(0x5c4) - me + 1; hi = o.i(0x5cc) - me + 1; }
        else lo = hi = own = o.i(0x5c4) - me + 1;
        for (int k = lo; k <= hi; ++k)
        {
            if (k < 0 || k > 2) continue;
            const uint32_t k4 = 4 * uint32_t(k);
            if (near[j].d >= 0)
            {
                if (near[j].d >= w.brainI(kAheadDist + k4)) continue;
                w.brainI(kAheadDist + k4) = near[j].d;
                w.brainI(kAhead + k4) = int32_t(near[j].a);
                *reinterpret_cast<uint16_t*>(w.brain + kAheadOwn + 2 * k) = k == own ? 1 : 0;
            }
            else
            {
                if (near[j].d <= w.brainI(kBehindDist + k4)) continue;
                w.brainI(kBehindDist + k4) = near[j].d;
                w.brainI(kBehind + k4) = int32_t(near[j].a);
                *reinterpret_cast<uint16_t*>(w.brain + kBehindOwn + 2 * k) = k == own ? 1 : 0;
                if (w.rec(uint32_t(w.brainI(kBehind + k4))).b(0x1f8) & 0x20) w.brainI(kPoliceBehind) = 1;
            }
        }
    }
}

void nfs4AiPrepareBrainScratch(const Nfs4AiWorld& w, Nfs4Rec car)
{
    std::memset(w.brain + kVotes, 0, 0xb4);
    std::memset(w.brain + kAhead, 0, 0x48);
    nfs4AiLaneSpan(w, car);
    nfs4AiLaneSideScore(w, car);
    nfs4AiScanCarsAround(w, car);
}

bool nfs4AiSlowAfterHit(const Nfs4AiWorld& w, Nfs4Rec car)
{
    if (car.i(0x1a8) == 0) return false;
    if (w.skill == 2 && car.i(0x1ac) < 0x41700000) return false;
    if (w.skill == 1 && car.i(0x1ac) < 0x41200000) return false;
    int slow = 0;
    if (!(double(car.f(0x1ac)) <= 5.0)) slow = int(std::trunc(double(car.f(0x1ac))));
    if (nfs4AiDriverStyle(w, car) == 0) slow |= ((w.tick >> 5) & 7) == 0 ? 1 : 0;
    if (slow == 0) return false;
    car.f(0x804) = float(double(car.f(0x804)) * 0.9);
    return true;
}

int nfs4AiPursuitEvent(const Nfs4AiWorld& w)
{
    if (w.gameType != 3 || w.pursuitRole != 1) return 0;
    const uint32_t prod = *w.randomState * *w.randomMultiplier;
    *w.randomLast = prod;
    *w.randomState = prod & 0xffff;
    const uint32_t x = (prod & 0xffff00) >> 8;
    const int roll = int((((x * 3) << 3) + x) << 2 >> 16);   // 0..99
    return roll < 10 ? 0 : roll < 50 ? 1 : roll < 90 ? 2 : 3;
}

bool nfs4AiStuckWatchdog(const Nfs4AiWorld& w, Nfs4Rec car)
{
    if (w.gameType == 3 && w.pursuitRole == 1) return true;
    const bool moving = car.i(0xf4) > car.i(0x6b8);
    if (moving || w.rec(car.u(0x5b4)).i(0x3c) != 0 || double(car.trackSpeed()) >= 3.0 || w.raceStartTick + 0x280 >= w.tick)
    {
        if (moving) { car.i(0x6b8) = car.i(0xf4); car.i(0x6b4) = w.tick; }
        return true;
    }
    if (car.i(0x6b4) + 0x280 >= w.tick) return true;
    return false;   // stuck for 10 s: the original stamps car+0x6b4 and resets the car (car_user_reset)
}

void nfs4AiHumansAround(const Nfs4AiWorld& w, Nfs4Rec car)
{
    const int mySlice = car.slice();
    uint16_t* counts = reinterpret_cast<uint16_t*>(w.humanLists);
    uint32_t* behind = reinterpret_cast<uint32_t*>(w.humanLists + 4);
    uint32_t* ahead = reinterpret_cast<uint32_t*>(w.humanLists + 0x24);
    int32_t& nearest = *reinterpret_cast<int32_t*>(w.humanLists + 0x44);
    car.b(0x5a8) &= 0xdf;
    counts[0] = counts[1] = 0;
    nearest = 10000;
    const uint32_t me = uint32_t(car.r - w.mem);
    for (int i = 0; i < w.humanCount; ++i)
    {
        const Nfs4Rec h = w.rec(w.humanCars[i]);
        if (h.u(0x5b0) == me) car.b(0x5a8) |= 0x20;   // a human follows this car
        if (h.b(4) == 0) continue;
        const int d = nfs4AiSliceDelta(w, h.slice(), mySlice);
        const bool isBehind = d < 0;
        const int dist = d > 0 ? d : -d;
        if (dist < nearest) nearest = dist;
        if (!(h.b(0x1f8) & 2)) continue;
        int range = 32;
        if (w.nearRangeA) range /= 2;
        if (w.nearRangeB && h.i(0x5f4) == 0) range /= 2;
        if (h.b(0x6c4) & 0x10) range = 32;
        if (dist >= range) continue;
        if (isBehind) behind[counts[0]++] = w.humanCars[i];
        else ahead[counts[1]++] = w.humanCars[i];
    }
    int level = 4 - (nearest - 15) / 10;
    car.i(0x698) = level < 0 ? 0 : level > 4 ? 4 : level;
}

float nfs4AiPlannedSpeed(const Nfs4AiWorld& w, int slice)
{
    if (!w.racingLine) return 64.0f;
    return float(int16_t(w.plannedSpeeds[(slice - (slice >> 31)) >> 1]));
}

float nfs4AiStyleSpeedFactor(const Nfs4AiWorld& w, Nfs4Rec car)
{
    float k = 1.0f;
    const uint32_t style = uint32_t(nfs4AiDriverStyle(w, car));
    if (w.raceOptionBoost == 2) { if (style == 0) k = float(double(k) * double(0.949999988f)); else if (style != 1) k = float(double(k) * double(1.10000002f)); }
    else { if (style == 0) k = float(double(k) * double(0.910000026f)); else if (style == 1) k = float(double(k) * double(0.949999988f)); else k = float(double(k) * double(1.04999995f)); }
    const int phase = (w.tick >> 7) & 3;
    const int32_t* row = w.driverStyles + 8 * w.rec(car.u(0x218)).i(0x6c);
    if (row[1] == 0)
    {
        if (phase == 1) k = float(double(k) * 1.05);
        if (phase == 3) k = float(double(k) * 0.95);
    }
    if (row[2] == 0) k = float(double(k) * 0.95);
    else if (row[2] == 1) k = float(double(k) * 0.97);
    return k;
}

float nfs4AiCatchUpFactor(const Nfs4AiWorld& w, Nfs4Rec car)
{
    const int n = w.carsInRace;
    if (w.leader == 0 || !w.ranking || n < 2) return 1.0f;
    const int pos = car.i(0x2a4);
    if (pos < 1 || pos > n) return 1.0f;
    const Nfs4Rec lead = w.rec(w.leader);
    float d = float(double(lead.i(0x2a4) - pos) * double(0.125f));
    d = !(d >= -1.0f) ? -1.0f : (d <= 1.0f ? d : 1.0f);
    const float k = float(1.0 - std::fabs(double(d)));
    float band;
    if (car.i(0xf4) > lead.i(0xf4))
    {
        band = w.catchUp[0];
        const int reach = int(std::trunc(double(w.catchUp[1]) * 0.21666666666666667));
        band = lead.i(0xf4) + reach > car.i(0xf4) ? 0.0f : float(double(band) * double(k));
    }
    else
    {
        band = w.catchUp[2];
        const int reach = int(std::trunc(double(w.catchUp[3]) * 0.21666666666666667));
        band = lead.i(0xf4) - reach < car.i(0xf4) ? 0.0f : float(double(band) * double(k));
    }
    if (lead.i(0x2a4) == 1) band = float(double(band) * double(2.0f));
    if (w.laps > 1) band = pickLE(band, 0.0500000007f);
    return float(1.0 + double(band));
}

float nfs4AiTrackFactor(const Nfs4AiWorld& w)
{
    switch (w.trackId - 12)
    {
    case 0: case 4: return fromBits(0x3f83d70a);   // 1.03
    case 3: return fromBits(0x3f87ae14);           // 1.06
    case 6: return w.reverse ? 1.0f : fromBits(0x3f88f5c3);   // 1.07
    default: return 1.0f;
    }
}

float nfs4AiSurfaceSpeedFactor(const Nfs4AiWorld& w, Nfs4Rec car)
{
    float k = float(1.0 * double(w.surfaceSpeed[3 * car.i(0x1d8) + car.i(0xe0)]));
    if (car.i(0x4dc) != 0) k = float((1.0 + double(k)) * double(0.5f));
    return k;
}

void nfs4AiDesiredSpeed(const Nfs4AiWorld& w, Nfs4Rec car)
{
    float scale = w.trackSpeedScale;
    if (w.raceOptionBoost == 2) scale = float(double(scale) * double(1.04999995f));
    float& desired = car.f(0x804);
    if (!(car.b(0x5a9) & 2))
    {
        desired = nfs4AiPlannedSpeed(w, car.slice());
        const double d = double(desired);
        if (d > 67.0545)
        {
            const double k = double(car.f(0x6b0));
            if (!(1.0 >= k)) desired = float((d + -67.0545) * k + 67.0545);
        }
    }
    else desired = w.brainF(0x138);   // against the race direction
    const float cap = float(double(w.rec(car.perfAddress()).f(0x180)) * double(scale));
    if (desired > cap) desired = cap;
    if (w.raceOptionBoost == 2) desired = float(double(desired) * double(1.04999995f));
    const float style = nfs4AiStyleSpeedFactor(w, car);
    const float band = nfs4AiCatchUpFactor(w, car);
    const float track = nfs4AiTrackFactor(w);
    float& factor = car.f(0x81c);
    factor = float(double(style) * double(band) * double(scale) * double(track));
    float top = 1.0f;
    if (w.raceOptionBoost == 2) { factor = float(double(factor) * double(1.04999995f)); top = 1.10000002f; }
    factor = pickLE(factor, top);
    if (w.raceFlags & 0x10) factor = 1.0f;
    factor = float(double(factor) * double(nfs4AiSurfaceSpeedFactor(w, car)));
    desired = float(double(factor) * double(desired));
    if (w.reverse) car.b(0x807) ^= 0x80;
    if (car.b(0x5a9) & 2) car.b(0x807) ^= 0x80;
}

bool nfs4AiStep(const Nfs4AiWorld& w, Nfs4Rec car)
{
    // the AI runs at 32 steps per 32 ticks: every tick, one substep of 1/32 s
    *w.g.substeps = 1;
    *w.g.dt = float(1.0 / 32.0);
    if (car.aiFlags() & 4) return true;
    // (the original first asks whether to skip this tick at rate 32: never)
    if (car.b(5) != 0 || !(double(car.f(0x80)) >= 0.9))
    {   // in the air or tipped: no forces, the engine winds down, damping in the road frame
        car.i(0x4e4) = car.i(0x500) = car.i(0x510) = car.i(0x514) = car.i(0x4ec) = 0;
        const int32_t idle = w.rec(car.perfAddress()).i(0x174);
        if (idle + 500 < car.i(0x4e0)) car.i(0x4e0) -= 500;
        else car.i(0x4e0) = idle;
        nfs4AiAirborneDamping(car);
        return true;
    }
    car.i(0x2cc) = car.i(0x4ec) = car.i(0x4e4) = car.i(0x510) = car.i(0x514) = 0;
    if (!w.raceRunning)
    {
        float* v = car.velocity();
        float* om = car.angularVelocity();
        v[0] = v[1] = v[2] = 0;
        om[0] = om[1] = om[2] = 0;
        return true;
    }
    if (car.w(0x1a4) != 0) return true;
    toLocal(car.velocity(), car.axes(), car.localVelocity());
    toLocal(car.angularVelocity(), car.axes(), car.localAngular());
    if (car.b(0x1f9) & 2)
    {
        const int m = car.i(0x800);
        if (m == 1 || m == 4 || m == 5) return false;   // the police / chase step (not ported)
        return true;
    }
    if (car.aiFlags() & 0x80) return false;             // (not ported)
    return nfs4AiDispatchMotionMode(w, car);
}

}
