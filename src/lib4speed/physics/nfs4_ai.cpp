/* lib4speed physics: NFS4's AI motion step (see nfs4_ai.h). Ported part by part; each part is checked in the shadow comparison. */
#include "nfs4_ai.h"
#include <cmath>
#include <cstdio>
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

/* An index outside a table (an unused record's slice) makes the original read wherever its 32 bit address arithmetic lands
   in the game's memory; the port does the same when the table lies in w.mem (outside it, or past memSize: zeros). */
const uint8_t* guestAt(const Nfs4AiWorld& w, const void* base, uint32_t byteOffset)
{
    static const uint8_t zeros[0x60] = {};
    const uint8_t* b = static_cast<const uint8_t*>(base);
    if (w.mem == nullptr || b < w.mem || uint64_t(b - w.mem) >= w.memSize) return zeros;
    const uint64_t a = uint32_t(uint32_t(b - w.mem) + byteOffset);
    return a + 0x60 <= w.memSize ? w.mem + a : zeros;
}

const uint8_t* sliceRec(const Nfs4AiWorld& w, int s)
{
    if (s >= 0 && s < w.sliceCount) return w.slices + 0x54 * s;
    return guestAt(w, w.slices, 0x54u * uint32_t(s));
}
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
            if (!(car.aiFlags() & 1)) { w.resetAhead = 6; return false; }   // the original resets the car (car_user_reset, not ported)
        }
        return true;
    }
    blockedTicks = 0;
    int32_t& slowTicks = car.i(0x5e4);
    if (double(car.trackSpeed()) > 10.0) slowTicks = 0;
    else if (slowTicks > 8) { slowTicks = 0; w.resetAhead = 6; return false; }   // the original resets the car (not ported), then clears car+0x5e4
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

void nfs4AiHumanPullOverSpeed(const Nfs4AiWorld& w, Nfs4Rec car)
{   // 11 m/s until the car is on an edge lane (or 5a9 bit 0), then 0; the sign by the race direction and car+0x554
    const int s = car.slice();
    const int lane = car.i(0x5c4);
    const bool edge = lane == 6 - lanesLeft(w, s) || lane == lanesRight(w, s) + 7;
    car.f(0x804) = edge || (car.b(0x5a9) & 1) ? 0.f : 11.f;
    if (w.reverseRaw != 0) car.b(0x807) ^= 0x80;
    if (car.i(0x554) != 0) car.b(0x807) ^= 0x80;
}

void nfs4AiHumanPullOverVotes(const Nfs4AiWorld& w, Nfs4Rec car)
{   // stay on an edge lane, else towards the nearer side (left below lane 7)
    const int s = car.slice();
    const int lane = car.i(0x5c4);
    if (lane == 6 - lanesLeft(w, s) || lane == lanesRight(w, s) + 7) w.brainI(0x9c) += 150;
    else if (lane < 7) w.brainI(0x98) += 150;
    else w.brainI(0xa0) += 150;
}

bool nfs4AiHumanTask(const Nfs4AiWorld& w, Nfs4Rec car)
{   // (after; jump table): states 1 racing, 5 pulled over by the police, 6 stopped for the bust
    const uint32_t state = car.u(0x688);
    Nfs4Rec rec = w.rec(car.u(0x5b4));
    const bool busted = car.u(0x5b4) != 0 && rec.i(0) == 2;
    if (state <= 1)
    {   // lane span, humans around, the near mark (the police's needs car+0x69c), then the bust test
        nfs4AiLaneSpan(w, car);
        nfs4AiHumansAround(w, car);
        nfs4AiMarkHumanNear(w, car);
        if (busted)
        {
            car.u(0x688) = 5;
            rec.i(0x34) = w.tick + 0x140;
            car.b(0x1f8) |= 2;
        }
        return true;
    }
    if (state == 5)
    {   // the AI pulls the car over (speed, lane votes, lane; car+0x1f8 bit 1 = AI motion); on the ground and slower
        // than 3 m/s or after the time at rec+0x34: stopped
        nfs4AiLaneSpan(w, car);
        nfs4AiHumanPullOverSpeed(w, car);
        nfs4AiHumanPullOverVotes(w, car);
        nfs4AiPickLane(w, car);
        nfs4AiLaneTarget(w, car);
        if ((car.u(0x1a4) & 0xffff) != 0 || !(double(car.f(0x80)) > 0.9)) return true;
        if (double(car.f(0x824)) < 3.0 || w.tick > rec.i(0x34)) car.u(0x688) = 6;
        return true;
    }
    if (state == 6)
    {   // held until the bust is over (the pursuit record leaves state 2 or has no chasers), then free and put on 6 slices
        car.i(0x804) = 0;
        if (busted && rec.i(0x3c) != 0) return true;
        car.b(0x1f8) &= 0xfd;
        if (car.u(0x5b4) != 0) rec.i(0) = 0;
        car.b(0x5a9) &= 0xfe;
        const bool finished = (car.b(0x1f8) & 1) && (car.i(0x2ac) == 3 || car.i(0x2ac) == 4);
        if (!finished) w.resetAhead = 6;   // car_user_reset 6 slices on
        car.u(0x688) = 1;
        return true;
    }
    return false;   // 2, 3, 4: not ported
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
    const int k = int(std::nearbyint(double(side) * double(4.0f)));
    float inv;
    if (k >= 0 && k < 80) inv = w.laneInverse[k];
    else std::memcpy(&inv, guestAt(w, w.laneInverse, 4u * uint32_t(k)), 4);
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
    car.i(0x6b4) = w.tick;
    w.resetAhead = 1;
    return false;   // stuck for 10 s: the original resets the car (car_user_reset(car, 1))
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

bool nfs4AiRaceOpening(const Nfs4AiWorld& w, Nfs4Rec car, int margin)
{
    int limit = 0x208;
    if (w.aiCount < 5) limit = 0x104;
    if (w.aiCount < 2) limit = 0x41;
    if (w.reverse) limit -= 0x21;
    return !(18 * car.i(0x1f4) + car.i(0xf4) > limit + margin);
}

void nfs4AiStartPass(Nfs4Rec car, int tick)
{
    car.b(0x5a8) |= 8;
    car.i(0x5d0) = tick + 0x40;
    const uint32_t m = car.u(0x5f4);
    car.i(0x5f4) = m == 0 ? 1 : m == 1 ? 2 : 0;
}

void nfs4AiPassTimer(Nfs4Rec car, int tick)
{
    if (!(car.b(0x5a8) & 8) || tick <= car.i(0x5d0)) return;
    car.b(0x5a8) &= 0xf7;
    const uint32_t m = car.u(0x5f4);
    if (m == 1) car.i(0x5f4) = 0;
    else if (m == 2) car.i(0x5f4) = 1;
}

/* the per car horn record: 24 bytes per slot, the list head at +0x14 (hornLists points at the first head) */
static int32_t& hornSlotI(const Nfs4AiWorld& w, Nfs4Rec car, int off) { return *reinterpret_cast<int32_t*>(w.hornLists + 24 * car.i(0x1e8) - 0x14 + off); }

void nfs4AiHornInitSlot(const Nfs4AiWorld& w, Nfs4Rec car)
{
    hornSlotI(w, car, 0x14) = 0;
    if (car.b(0x1f8) & 4) return;   // a human
    hornSlotI(w, car, 0) = 0x3f70a3d7;   // 0.94f
    hornSlotI(w, car, 4) = 0;
    int limit = 60, timer = 0x60, third = 3;
    switch (w.driverStyles[8 * w.rec(car.u(0x218)).i(0x6c) + 2])
    {
    case 0: limit = 0x6e; timer = 0x40; third = 5; break;
    case 1: limit = 0x64; timer = 0x60; third = 4; break;
    case 3: limit = 0x14; timer = 0x80; third = 1; break;
    case 4: limit = 0xf; timer = 0x80; third = 1; break;
    case 5: limit = 0xa; timer = 0xc0; third = 1; break;
    default: break;   // 2 and others
    }
    hornSlotI(w, car, 8) = limit;
    hornSlotI(w, car, 0xc) = timer;
    if (w.skill == 2) --third;
    hornSlotI(w, car, 0x10) = third;
}

static uint32_t hornAllocEvents(const Nfs4AiWorld& w, int count)   // count linked events off the free list, 0 if too few
{
    const uint32_t head = *w.hornFree;
    uint32_t last = head;
    for (int k = count; k > 1; --k)
    {
        last = w.rec(last).u(8);
        if (last == 0) return 0;
    }
    *w.hornFree = w.rec(last).u(8);
    w.rec(last).u(8) = 0;
    return head;
}

void nfs4AiHonk(const Nfs4AiWorld& w, Nfs4Rec car, const char* pattern)
{
    if (!pattern || !w.hornFree) return;
    static const bool trace = std::getenv("L4S_HONK_TRACE") != nullptr;   // L4S_HONK_TRACE: every honk of a computer car (pattern, tick)
    if (trace) std::printf("HONK car %d pattern %s tick %d\n", car.i(0), pattern, w.tick);
    int32_t t = w.tick;
    uint32_t prev = 0;
    bool free = true;
    for (uint32_t e = uint32_t(hornSlotI(w, car, 0x14)); e != 0 && free; e = w.rec(e).u(8))
    {
        prev = e;
        if (w.rec(e).i(4) == 1 || w.rec(e).i(4) == 2) free = false;   // a honk is pending
    }
    if (!free) return;
    const int len = int(std::strlen(pattern));
    if (len == 0) return;
    const uint32_t list = hornAllocEvents(w, len);
    if (list == 0) return;
    car.b(0x456) = 1;
    uint32_t e = list;
    for (int i = 0; i < len; ++i)
    {
        Nfs4Rec ev = w.rec(e);
        ev.i(4) = (i & 1) ? 1 : 2;   // horn on / off
        t += (int(static_cast<uint8_t>(pattern[i])) - 0x40) * 5;
        ev.i(0) = t;
        e = ev.u(8);
    }
    if (prev != 0) w.rec(prev).u(8) = list;
    else hornSlotI(w, car, 0x14) = int32_t(list);
}

void nfs4AiLetHumanPass(const Nfs4AiWorld& w, Nfs4Rec car, Nfs4Rec human)
{
    if (w.noPassingStart || car.i(0x690) > 0) return;
    if (!(human.b(0x1f8) & 4) || !(car.b(0x1f8) & 8) || (human.b(0x1f8) & 0x20)) return;
    if (nfs4AiRaceOpening(w, car, 100)) return;
    car.i(0x690) = 0;
    const uint32_t h = uint32_t(human.r - w.mem);
    if (car.u(0x5b0) != h) { car.u(0x5b0) = h; car.i(0x694) = 0; }
    ++car.i(0x694);
    if (car.i(0x694) > hornSlotI(w, car, 8)) { car.i(0x690) = hornSlotI(w, car, 0xc); car.i(0x694) = 0; }
}

static uint32_t nfs4AiRandom2(const Nfs4AiWorld& w)   // the game's generator: a value 0..3 (x * 20 >> 16 of its middle bits)
{
    const uint32_t prod = *w.randomState * *w.randomMultiplier;
    *w.randomLast = prod;
    *w.randomState = prod & 0xffff;
    const uint32_t x = (prod & 0xffff00) >> 8;
    return (((x * 5) << 2) >> 16) & 3;
}

bool nfs4AiPassing(const Nfs4AiWorld& w, Nfs4Rec car)
{
    if (!w.noPassingStart && w.gameType == 0 && w.tick > 0x480 && w.tick < 0x4c0)
    {
        const Nfs4Rec first = w.rec(w.cars[0]);
        if (first.b(0x455) != 0 && w.sliceCount - 3 < first.slice() && first.slice() < w.sliceCount)
        {
            car.i(0x690) = 50000;
            car.u(0x5b0) = w.startFollowTarget;
        }
    }
    if (!(car.b(0x1f8) & 8)) return true;
    if (car.i(0x690) > 0) --car.i(0x690);
    nfs4AiPassTimer(car, w.tick);
    const uint32_t ahead = uint32_t(w.brainI(kAhead + 4));
    if (ahead != 0 && w.brainI(kAheadDist + 4) <= 1
        && std::fabs(double(car.f(0x804))) > double(car.trackSpeed()) + 8.9406 && !nfs4AiRaceOpening(w, car, 0))
    {
        if (!(car.b(0x5a8) & 8)) nfs4AiStartPass(car, w.tick);
        if (!(w.rec(ahead).b(0x1f8) & 4) || (w.tick & 0xc0)) return true;
        nfs4AiHonk(w, car, w.hornPatterns[nfs4AiRandom2(w)]);   // at the human ahead
        return true;
    }
    const uint32_t behind = uint32_t(w.brainI(kBehind + 4));
    if (behind == 0 || w.brainI(kBehindDist + 4) < -2) return true;
    const Nfs4Rec b = w.rec(behind);
    if (!(b.b(0x1f8) & 1) || b.b(0x456) == 0 || (w.tick & 0xc0)) return true;
    const uint32_t idx = uint32_t(w.driverStyles[8 * w.rec(car.u(0x218)).i(0x6c) + 2]) + nfs4AiRandom2(w) - 5;
    if (idx > 3) return true;
    nfs4AiHonk(w, car, w.hornPatterns[4 + idx]);   // honks back at the human behind and maybe lets him pass
    nfs4AiLetHumanPass(w, car, b);
    return true;
}

static int nfs4AiAggression(const Nfs4AiWorld& w, Nfs4Rec car) { return w.driverStyles[8 * w.rec(car.u(0x218)).i(0x6c) + 2]; }

static int nfs4AiPairReach(Nfs4Rec a, Nfs4Rec b, double extra)
{
    double len = double(a.f(0x98)) + double(b.f(0x98));
    if (extra != 0.0) len += extra;
    return int(std::trunc(len * 0.21666666666666667));
}

void nfs4AiFollowAhead(const Nfs4AiWorld& w, Nfs4Rec car)
{
    const uint32_t aheadAddr = uint32_t(w.brainI(kAhead + 4));
    if (aheadAddr == 0) return;
    const Nfs4Rec ahead = w.rec(aheadAddr);
    if (ahead.b(0x1f8) & 0x20) return;
    if (car.i(0x690) != 0 && car.u(0x5b0) != 0 && car.u(0x5b0) == aheadAddr) return;
    if ((0.0f > car.f(0x820)) != (0.0f > ahead.f(0x820))) return;
    const int dist = w.brainI(kAheadDist + 4);
    int r1 = nfs4AiPairReach(car, ahead, 0.0);
    if (r1 <= 1) r1 = 1;
    if (r1 > dist) return;
    const float closing = float(double(car.f(0x824)) - double(ahead.f(0x824)));
    const int r2 = nfs4AiPairReach(car, ahead, double(2.5f));
    const int style = nfs4AiAggression(w, car);
    float& desired = car.f(0x804);
    if (dist <= r2)
    {
        if (ahead.b(0x1f8) & 2) { desired = float(double(ahead.f(0x820)) * double(0.899999976f)); return; }
        if (style < 5)
        {
            desired = style >= 3 ? ahead.f(0x820) : float(double(ahead.f(0x820)) * double(0.899999976f));
            return;
        }
    }
    if (!(0.0f < closing)) return;
    float base = 20.0f;
    switch (uint32_t(style)) { case 0: base = 32.0f; break; case 1: base = 24.0f; break; case 2: base = 20.0f; break;
        case 3: case 4: case 5: base = 12.0f; break; default: break; }
    const float gap = float(double(dist) * 6.0);
    base = float(double(base) + double(closing));
    if (gap > base) return;
    float k = float(1.0 - double(gap) / double(base));
    const int32_t* row = w.driverStyles + 8 * w.rec(car.u(0x218)).i(0x6c);
    if (row[1] == 1) k = float(double(k) * 0.75);
    if (row[1] == 0) k = float(double(k) * double(0.5f));
    const float cut = float(double(closing) * double(k));
    if (0.0f < desired) desired = float(double(desired) - double(cut));
    else desired = float(double(desired) + double(cut));
}

void nfs4AiNeighbourLaneVotes(const Nfs4AiWorld& w, Nfs4Rec car)
{
    for (int k = 0; k < 3; ++k)
    {
        const uint32_t aheadAddr = uint32_t(w.brainI(kAhead + 4 * k));
        const uint32_t behindAddr = uint32_t(w.brainI(kBehind + 4 * k));
        if (k != 1 && behindAddr != 0)
        {
            const int reach = nfs4AiPairReach(car, w.rec(behindAddr), double(2.5f));
            if (!(-w.brainI(kBehindDist + 4 * k) > reach)) { w.brainI(0xf8 + 4 * k) += -18; continue; }
        }
        if (aheadAddr == 0) { w.brainI(0xec + 4 * k) += 5; continue; }
        int v = -6;
        if (w.brainI(kAheadDist + 4 * k) < 3) v -= 6;
        if (*reinterpret_cast<const uint16_t*>(w.brain + kAheadOwn + 2 * k) == 0) v = (v - (v >> 31)) >> 1;
        w.brainI(0xf8 + 4 * k) += v;
    }
}

void nfs4AiStartFollowCheck(const Nfs4AiWorld& w, Nfs4Rec car)
{
    if (nfs4AiAggression(w, car) <= 2 || car.i(0x690) <= 0 || car.i(0x834) != 0 || car.u(0x5b0) == 0 || w.noPassingStart) return;
    for (int k = car.i(0x834); k < 3; ++k)
    {
        if (uint32_t(w.brainI(kAhead + 4 * k)) != car.u(0x5b0)) continue;
        const int d = w.brainI(kAheadDist + 4 * k);
        if (d >= 0 && d < 6) { car.b(0x5a9) |= 0x40; return; }
    }
}

bool nfs4AiLanesHaveGap(const Nfs4AiWorld& w, int slice)
{
    const uint32_t mask = uint32_t(sliceI(w, slice, 0x4c));
    int first = -1, last = -1;
    for (int i = 0; i < 32; ++i) if (mask & (1u << i)) { first = i; break; }
    for (int i = 31; i >= 0; --i) if (mask & (1u << i)) { last = i; break; }
    for (int i = first; i < last; ++i) if (!(mask & (1u << (i & 31)))) return true;
    return false;
}

bool nfs4AiTightSpotAhead(const Nfs4AiWorld& w, Nfs4Rec car)
{
    const int s = car.i(0xf8);
    if (w.trackId == 15 && s >= 0x44c && s <= 0x5cd) return true;
    if (w.trackId == 12 && ((s >= 0x320 && s <= 0x389) || (s >= 0xdb && s <= 0x152))) return true;
    if (w.trackId == 16 && s >= 0x118 && s <= 0x17c) return true;
    return false;
}

bool nfs4AiHardRoadAhead(const Nfs4AiWorld& w, Nfs4Rec car)
{
    const int mine = car.i(0xf8);
    if (car.i(0x824) < 0x418f0cb3) return false;   // below 17.9 m/s (integer compare of the float)
    if (nfs4AiTightSpotAhead(w, car)) return true;
    const int at = nfs4AiLookaheadSlice(w, car, 3.0f, 6, 0x15);
    const float dot = float((double(sliceF(w, mine, 0x18)) * sliceF(w, at, 0x18) + double(sliceF(w, mine, 0x1c)) * sliceF(w, at, 0x1c))
                            + double(sliceF(w, mine, 0x20)) * sliceF(w, at, 0x20));
    if (!(dot >= 0.5)) return true;
    int n = roundInt(double(car.f(0x824)) * double(6.0f) * (1.0 / 6.0));
    n = n < 1 ? 1 : n > 50 ? 50 : n;
    const int dir = 0.0f >= car.f(0x820) ? -1 : 1;
    for (int i = 0; i < n; ++i)
    {
        const int d = dir * i;
        int s = mine + d;
        if (d >= 0) { if (mine + d >= w.sliceCount) s -= w.sliceCount; }
        else if (mine + d < 0) s += w.sliceCount;
        const double room = double(sliceI(w, s, 0x44)) * sliceF(w, s, 0x38) + double(sliceI(w, s, 0x48)) * sliceF(w, s, 0x3c);
        if (double(car.f(0x90)) * double(2.5f) > room) return true;
        if (sliceI(w, mine, 0x44) + sliceI(w, mine, 0x48) > sliceI(w, s, 0x48) + sliceI(w, s, 0x44)) return true;
        if (nfs4AiLanesHaveGap(w, s)) return true;
    }
    return false;
}

void nfs4AiSpeedLaneVotes(const Nfs4AiWorld& w, Nfs4Rec car)
{
    if (nfs4AiHardRoadAhead(w, car) || nfs4AiRaceOpening(w, car, 0) || nfs4AiAggression(w, car) > 2) return;
    const int reach = roundInt(double(car.f(0x824)) * 0.16666666666666666);
    for (int k = 0; k < 3; ++k)
    {
        const uint32_t a = uint32_t(w.brainI(kAhead + 4 * k));
        if (a == 0) continue;
        const float v = w.rec(a).f(0x820);
        const int d = w.brainI(kAheadDist + 4 * k);
        const float rel = float(double(car.f(0x820)) - double(v));
        const float want = float(double(car.f(0x804)) - double(v));
        int32_t& vote = w.brainI(0xe0 + 4 * k);
        if (!(0.0f >= rel)) vote += roundInt(double(rel) * -0.5);
        if (!(0.0f >= want)) vote += roundInt(double(want) * -0.1);
        if (d >= reach) continue;
        if (!(0.0f >= rel)) vote += roundInt(double(rel) * -1.3);
        if (!(0.0f >= want)) vote += roundInt(double(want) * -0.5);
    }
}

void nfs4AiRacingLaneVotes(const Nfs4AiWorld& w, Nfs4Rec car)
{
    if ((car.b(0x5a9) & 2) || car.i(0xf4) <= 0) return;
    const int mine = car.i(0xf8);
    int s;
    if ((1 ^ (w.reverse ? 1 : 0)) != 0) { s = mine + 4; if (s >= w.sliceCount) s -= w.sliceCount; }
    else { s = mine - 4; if (s < 0) s += w.sliceCount; }
    int lane = racingLaneAt(w, s);
    if (lane == 0) return;
    int weight;
    if ((car.b(0x1f8) & 4) && !(car.b(0x1f9) & 2))
    {
        for (int guard = 0; guard < 64; ++guard)
        {
            if (!(7 - lanesLeft(w, s) > lane) && sliceI(w, s, 0x48) + 6 >= lane) break;
            --lane;
            if (lane < 7) ++lane;   // as in the original: a lane below 7 never moves (would loop for ever)
        }
        weight = 2;
    }
    else
    {
        weight = 10;
        if (nfs4AiDriverStyle(w, car) == 0) weight = 6;
        else if (nfs4AiAggression(w, car) > 2) weight = 12;
    }
    const int own = car.i(0x5c4);
    if (lane < own) w.brainI(0x104) += weight;
    else if (lane == own) w.brainI(0x108) += weight;
    else w.brainI(0x10c) += weight;
}

void nfs4AiBlockVotes(const Nfs4AiWorld& w, Nfs4Rec car)
{
    if (nfs4AiHardRoadAhead(w, car)) return;
    if (nfs4AiAggression(w, car) <= 2 || nfs4AiRaceOpening(w, car, 0)) return;
    const int half = (w.racers - (w.racers >> 31)) >> 1;
    for (int k = 0; k < 3; ++k)
    {
        const uint32_t b = uint32_t(w.brainI(kBehind + 4 * k));
        if (b == 0) continue;
        if (*reinterpret_cast<const uint16_t*>(w.brain + kBehindOwn + 2 * k) == 0) continue;
        const bool human = w.rec(b).b(0x1f8) & 4;
        if (w.blockMode == 2 && !human) continue;
        if (w.blockMode == 1 && !human && half > car.i(0x2a4)) return;
        if (w.blockMode == 0 && half > car.i(0x2a4)) return;
        const int dist = -w.brainI(kBehindDist + 4 * k);
        if (dist >= 13) continue;
        if (dist > nfs4AiPairReach(w.rec(b), car, double(2.5f))) w.brainI(0x110 + 4 * k) += 15;
    }
}

void nfs4AiOffLineSlowdown(const Nfs4AiWorld& w, Nfs4Rec car)
{
    const int off = roundInt(double(car.f(0x818)) - double(racingLineAt(w, car.i(0xf8))));
    const float a = std::fabs(float(off));
    if (!(a > 5.0f)) return;   // integer compare of the positive float bits
    float& desired = car.f(0x804);
    desired = float((1.0 - double(a) * double(0.00499999989f)) * double(desired));
    if (car.i(0x804) < 0x4156930c) car.u(0x804) = 0x4156930c;   // at least 13.41 m/s (integer compare)
}

void nfs4AiSlowCarAhead(const Nfs4AiWorld& w, Nfs4Rec car)
{
    car.i(0x5ec) = 0;
    if (!(car.f(0x824) < 10.0f) || nfs4AiRaceOpening(w, car, 0)) return;
    for (int k = 0; k < 3; ++k)
    {
        const uint32_t a = uint32_t(w.brainI(kAhead + 4 * k));
        if (a == 0) continue;
        const int d = w.brainI(kAheadDist + 4 * k);
        if (w.rec(a).f(0x820) < 5.0f && d > 0 && d < 6) car.i(0x5ec) = w.rec(a).i(0xf8);
    }
}

void nfs4AiRacingLineFree(const Nfs4AiWorld& w, Nfs4Rec car)
{
    const int mine = car.i(0xf8);
    const int m = w.brainI(0x68) - car.i(0x5c4) + 1;
    car.b(0x5a9) &= 0x7f;
    int32_t sum = 0;
    for (uint32_t base : {0xc8u, 0xf8u, 0x80u, 0xb0u, 0xd4u})
        sum += w.brainI(base) + w.brainI(base + 4) + w.brainI(base + 8);
    if (w.blockMode == 0 || nfs4AiRaceOpening(w, car, 0) || (car.b(0x5a9) & 2) || sum != 0) return;
    const float r = racingLineAt(w, mine);
    if (nfs4TrackLaneAt(w, mine, r) != w.brainI(0x68)) return;
    const float x = car.f(0x818);
    if (!(r > x) && m != 2) { car.b(0x5a9) |= 0x80; return; }
    if (r < x || m == 0) return;
    car.b(0x5a9) |= 0x80;
}

int nfs4AiLaneOfPoint(const Nfs4AiWorld& w, const float* pos, int slice)
{
    const float dx = float(double(pos[0]) - double(sliceF(w, slice, 0))), dy = float(double(pos[1]) - double(sliceF(w, slice, 4)));
    const float dz = float(double(pos[2]) - double(sliceF(w, slice, 8)));
    const float lat = float((double(sliceF(w, slice, 0x24)) * dx + double(sliceF(w, slice, 0x28)) * dy) + double(sliceF(w, slice, 0x2c)) * dz);
    return nfs4TrackLaneAt(w, slice, lat);
}

static int nfs4AiAheadSign(const Nfs4AiWorld& w, Nfs4Rec car)
{
    return (((car.b(0x5a9) & 2) ? 0 : 1) ^ w.reverseRaw) != 0 ? 1 : -1;
}

void nfs4AiHazardVotes(const Nfs4AiWorld& w, Nfs4Rec car)
{
    for (int i = 0; i < w.hazardCount; ++i)
    {
        const Nfs4Rec h = w.rec(w.hazards[i]);
        if (h.b(4) == 0) continue;
        const int d = nfs4AiAheadSign(w, car) * nfs4AiSliceDelta(w, h.i(0xf8), car.i(0xf8));
        if (d <= 0 || d > 13) continue;
        const int lane = nfs4AiLaneOfPoint(w, &h.f(8), h.i(0xf8));
        for (int k = 0; k < 3; ++k) if (k + car.i(0x5c4) - 1 == lane) w.brainI(0xbc + 4 * k) -= 19;
    }
}

void nfs4AiWreckVotes(const Nfs4AiWorld& w, Nfs4Rec car)
{
    for (int i = 0; i < 8; ++i)
    {
        const uint8_t* r = w.wrecks + 0x50 * i;
        int32_t active, slice, lane;
        std::memcpy(&active, r, 4); std::memcpy(&slice, r + 0x34, 4); std::memcpy(&lane, r + 0x38, 4);
        if (active == 0) continue;
        const int d = nfs4AiAheadSign(w, car) * nfs4AiSliceDelta(w, slice, car.i(0xf8));
        if (d <= 0 || d > 15) continue;
        for (int k = 0; k < 3; ++k)
        {
            if (k + car.i(0x5c4) - 1 != lane) continue;
            w.brainI(0xb0 + 4 * k) -= 80;
            if (k == 1) car.f(0x804) = float(double(car.f(0x804)) * 0.9);
        }
    }
}

void nfs4AiPropVotes(const Nfs4AiWorld& w, Nfs4Rec car)
{
    for (int i = 0; i < w.propCount; ++i)
    {
        const uint8_t* p = w.props + 0x224 * i;
        float mass, lateral; int32_t slice;
        std::memcpy(&mass, p + 0x20, 4); std::memcpy(&slice, p + 0xf8, 4); std::memcpy(&lateral, p + 0x1a0, 4);
        if (!(double(car.f(0x20)) * double(0.5f) <= double(mass)) && !(car.b(0x1f8) & 0x10)) continue;
        const int lane = nfs4TrackLaneAt(w, slice, lateral);
        const float weight = float(double(mass) * double(car.f(0x24)));
        const int d = nfs4AiAheadSign(w, car) * nfs4AiSliceDelta(w, slice, car.i(0xf8));
        if (d <= 0 || d > 15) continue;
        for (int k = 0; k < 3; ++k)
        {
            if (k + car.i(0x5c4) - 1 != lane) continue;
            w.brainI(0xa4 + 4 * k) += int(std::trunc(double(weight) * double(-19.0f)));
            int32_t bits; std::memcpy(&bits, &weight, 4);
            if (k == 1 && bits > 0x3f400000) car.f(0x804) = float(double(car.f(0x804)) * 0.9);
        }
    }
}

void nfs4AiCloseAheadVotes(const Nfs4AiWorld& w)
{
    if (w.brainI(kAhead) != 0 && w.brainI(kAheadDist) < 2) w.brainI(0x80) -= 4;
    if (w.brainI(kAhead + 8) != 0 && w.brainI(kAheadDist + 8) < 2) w.brainI(0x88) -= 4;
}

void nfs4AiBackOntoRoadVotes(const Nfs4AiWorld& w, Nfs4Rec car, int ahead)
{
    const int lane = car.i(0x5c4);
    const int mine = car.i(0xf8);
    if ((car.b(0x1f8) & 1) && w.reverseRaw == 0 && w.trackId == 16 && mine > 0x126 && mine < 0x169) { w.brainI(0x8c) -= 40; return; }
    if (!(7 - lanesLeft(w, ahead) > lane) && sliceI(w, ahead, 0x48) + 6 >= lane) return;
    if (7 - lanesLeft(w, mine) > lane) return;
    if (!(sliceI(w, mine, 0x48) + 6 >= lane)) return;
    if (lane < 7) w.brainI(0x94) += 40;
    else w.brainI(0x8c) += 40;
}

void nfs4AiPickLane(const Nfs4AiWorld& w, Nfs4Rec car)
{
    int left = 0, own = 0, right = 0;
    for (int i = 0; i < 15; ++i) { left += w.brainI(0x74 + 12 * i); own += w.brainI(0x78 + 12 * i); right += w.brainI(0x7c + 12 * i); }
    int32_t& lane = w.brainI(0x68);
    lane = car.i(0x5c4);
    int best = own;
    if (left > best) { lane = car.i(0x5c4) - 1; best = left; }
    if (right > best) lane = car.i(0x5c4) + 1;
    if (lane < 0) lane = 0;
    else if (lane >= 14) lane = 13;
}

void nfs4AiLaneTarget(const Nfs4AiWorld& w, Nfs4Rec car)
{
    const int s = car.i(0xf8);
    const int lane = w.brainI(0x68);
    float& t = car.f(0x808);
    const double half = double(car.f(0x90));
    if (6 - lanesLeft(w, s) == lane || sliceI(w, s, 0x48) + 7 == lane)
    {
        if (lane < 7) { t = float(double(lane - 6) * double(sliceF(w, s, 0x38))); t = float(double(t) - half); }
        else { t = float(double(lane - 7) * double(sliceF(w, s, 0x3c))); t = float(half + double(t)); }
    }
    else if (lane < 7)
    {
        t = float(double(lane - 6) * double(sliceF(w, s, 0x38)));
        t = float(double(t) - double(sliceF(w, s, 0x38)) * double(0.5f));
    }
    else
    {
        t = float(double(lane - 7) * double(sliceF(w, s, 0x3c)));
        t = float(double(sliceF(w, s, 0x3c)) * double(0.5f) + double(t));
    }
    if (!(double(sliceF(w, s, 0x34)) - half >= double(t))) t = float(double(sliceF(w, s, 0x34)) - half);
    if (half - double(sliceF(w, s, 0x30)) > double(t)) t = float(half - double(sliceF(w, s, 0x30)));
    const int shift = w.brainI(0x6c);
    if (shift != 0)
    {
        const int v = (car.b(0x5a9) & 2) ? -shift : shift;
        t = float(double(v) * half + double(t));
    }
}

void nfs4AiRoadEdgeVotes(const Nfs4AiWorld& w, Nfs4Rec car)
{
    const int s = car.i(0xf8);
    const int lane = car.i(0x5c4);
    const int lo = 6 - lanesLeft(w, s), hi = sliceI(w, s, 0x48) + 7;
    const double width = double(car.f(0x90));
    const double leftRoom = double(sliceF(w, s, 0x30)) - double(lanesLeft(w, s)) * double(sliceF(w, s, 0x38));
    const double rightRoom = double(sliceF(w, s, 0x34)) - double(sliceI(w, s, 0x48)) * double(sliceF(w, s, 0x3c));
    if (lane - 1 == lo || lane - 1 == hi)
    {
        w.brainI(0x98) -= 30;
        if (!(leftRoom >= width)) w.brainI(0x98) -= 50;
    }
    if (lo == lane || hi == lane)
    {
        w.brainI(0x9c) -= 30;
        if (lane < 7) { if (leftRoom < width) w.brainI(0x9c) -= 50; }
        else if (!(rightRoom >= width)) w.brainI(0x9c) -= 50;
    }
    if (lane + 1 == lo || lane + 1 == hi)
    {
        w.brainI(0xa0) -= 30;
        if (!(rightRoom >= width)) w.brainI(0xa0) -= 50;
    }
    if (lane - 1 < lo || lane - 1 > hi) w.brainI(0x98) -= 200;
    if (lo > lane || hi < lane) w.brainI(0x9c) -= 200;
    if (lane + 1 < lo || lane + 1 > hi) w.brainI(0xa0) -= 200;
}

void nfs4AiClosingSpeedVotes(const Nfs4AiWorld& w, Nfs4Rec car)
{
    for (int k = 0; k < 3; ++k)
    {
        const uint32_t addr = uint32_t(w.brainI(kAhead + 4 * k));
        if (addr == 0) continue;
        const Nfs4Rec a = w.rec(addr);
        const bool own = *reinterpret_cast<const uint16_t*>(w.brain + kAheadOwn + 2 * k) != 0;
        if ((0.0f > car.f(0x820)) != (0.0f > a.f(0x820)))
        {
            const float rel = float(double(car.f(0x820)) - double(a.f(0x820)));
            if (1.0f >= std::fabs(rel)) continue;
            const float t = float(double(w.brainI(kAheadDist + 4 * k)) * 6.0);
            const float q = float(double(t) / double(rel));
            int m = -35 - roundInt(double(q) * double(-35.0f) * 0.125 + -0.5);
            if (!own) m = (m - (m >> 31)) >> 1;
            if (m < 0) w.brainI(0xc8 + 4 * k) += m;
            continue;
        }
        const float mine = std::fabs(car.f(0x804));
        const float diff = float(double(mine) - std::fabs(double(a.f(0x820))));
        if (0.0f >= diff) continue;
        const int d = w.brainI(kAheadDist + 4 * k);
        if (d >= 10) continue;
        int m = !(double(diff) < 3.0) ? -8 : roundInt(double(diff) * -5.0 * 0.3333333333333333 + -0.5) - 3;
        m += d - 5 > 0 ? d - 5 : 0;
        if (!own) m = (m - (m >> 31)) >> 1;
        if (m < 0) w.brainI(0xd4 + 4 * k) += m;
    }
}

static uint32_t nfs4TrackLaneBit(int lane)
{
    int b = 8 - (7 - lane);
    if (b < 0) b = 0;
    if (b >= 16) b = 15;
    return 1u << (15 - b);
}

void nfs4AiLaneContinuityVotes(const Nfs4AiWorld& w, Nfs4Rec car, int ahead)
{
    const int lane = car.i(0x5c4);
    const uint32_t bits[3] = {nfs4TrackLaneBit(lane - 1), nfs4TrackLaneBit(lane), nfs4TrackLaneBit(lane + 1)};
    int path[20];
    const int mine = car.i(0xf8);
    path[0] = mine;
    if (mine == ahead) return;
    const bool forward = ((((car.b(0x5a9) & 2) ? 0 : 1) ^ w.reverseRaw) != 0);
    int n = 1;
    for (; n < 20; ++n)
    {
        const int d = forward ? n : -n;
        int s = mine + d;
        if (d >= 0) { if (s >= w.sliceCount) s -= w.sliceCount; }
        else if (s < 0) s += w.sliceCount;
        path[n] = s;
        if (s == ahead) break;
    }
    for (int k = 0; k < 3; ++k)
    {
        if (!(bits[k] & uint32_t(sliceI(w, path[0], 0x4c))))
        {
            w.brainI(0xa4 + 4 * k) -= 200;
            w.brainI(0x6c) = k == 0 ? 1 : k == 2 ? -1 : 0;
            break;
        }
        for (int j = 1; j < n; ++j)
            if (!(bits[k] & uint32_t(sliceI(w, path[j], 0x4c)))) { w.brainI(0xa4 + 4 * k) -= 65; break; }
    }
    if (w.trackId == 15 && ((mine >= 0x4b0 && mine <= 0x4ec) || (mine >= 0x58a && mine <= 0x5ae)))
    {
        if (lane == 3) w.brainI(0xac) -= 65;
        if (lane == 5) { w.brainI(0xac) -= 65; w.brainI(0xa4) -= 65; }
        if (lane == 7) w.brainI(0xa4) -= 65;
    }
    if ((car.b(0x1f8) & 1) && w.trackId == 10 && w.reverseRaw != 0 && mine >= 0x209 && mine <= 0x21c)
    {
        if (lane == 7) w.brainI(0xa4) -= 65;
        if (lane == 6) w.brainI(0xa8) -= 65;
        if (lane == 5) w.brainI(0xac) -= 65;
    }
    if ((car.b(0x1f8) & 1) && w.trackId == 16 && w.reverseRaw == 0 && mine >= 0x128 && mine <= 0x140)
    {
        if (lane > 6) { w.brainI(0xac) -= 65; w.brainI(0xa8) -= 65; }
        else if (lane == 6) w.brainI(0xac) -= 65;
    }
}

void nfs4AiCollectLaneVotes(const Nfs4AiWorld& w, Nfs4Rec car)
{
    const int ahead = nfs4AiLookaheadSlice(w, car, 2.5f, 9, 0x32);
    nfs4AiBackOntoRoadVotes(w, car, ahead);
    nfs4AiLaneContinuityVotes(w, car, ahead);
    nfs4AiRoadEdgeVotes(w, car);
    if (car.b(0x1f8) & 4) return;
    nfs4AiWreckVotes(w, car);
    nfs4AiHazardVotes(w, car);
    nfs4AiClosingSpeedVotes(w, car);
    nfs4AiCloseAheadVotes(w);
    nfs4AiPropVotes(w, car);
}

bool nfs4AiBrainRate(const Nfs4AiWorld& w, Nfs4Rec car)
{
    uint32_t state = car.u(0x5b8);
    if (state == 2)
    {
        if (car.b(0x5a8) & 1) return false;
        car.i(0x5b8) = 1;
        return true;
    }
    if (state != 1) car.i(0x5b8) = 1;
    if (car.b(0x5a8) & 1) { car.i(0x5b8) = 2; return false; }
    const int v = (w.tick - (w.tick >> 31)) / 2 + car.i(0);   // at rate 8: every 4th tick per car
    return v % (32 / 8) == 0;
}

void nfs4AiHornQueue(const Nfs4AiWorld& w, Nfs4Rec car)
{
    uint32_t& slot = *reinterpret_cast<uint32_t*>(w.hornLists + 24 * car.i(0x1e8));
    const uint32_t head = slot;
    uint32_t cur = head, prev = head;
    while (cur != 0)
    {
        Nfs4Rec e = w.rec(cur);
        if (w.tick < e.i(0)) { prev = cur; cur = e.u(8); continue; }
        const uint32_t type = e.u(4);
        if (type == 1) car.b(0x456) = 1;
        else if (type == 2) car.b(0x456) = 0;
        if (prev == head) slot = e.u(8);   // as in the original, also when an earlier event was skipped
        else w.rec(prev).u(8) = e.u(8);
        e.u(8) = *w.hornFree;
        *w.hornFree = cur;
        return;
    }
}

int nfs4AiBrainGate(const Nfs4AiWorld& w, Nfs4Rec car)
{
    const uint32_t state = car.u(0x5bc);
    if (!w.placeCar && (state == 1 || (state != 2 && (car.b(0x5a8) & 2)))) return -1;
    if (!nfs4AiBrainRate(w, car)) return 0;
    nfs4AiHornQueue(w, car);
    if (state == 1)
    {   // parked
        if (nfs4AiSpawnReady(w, car) == 0) return 0;
        nfs4AiUnpark(w, car);
        car.i(0x5bc) = 2;
        return 1;
    }
    if (state == 2)
    {
        if (!nfs4AiShouldPark(w, car)) return 1;
        nfs4AiPark(w, car);
        car.i(0x5bc) = 1;
        return 0;
    }
    car.i(0x5bc) = 2;
    if (car.b(0x5a8) & 2)
    {   // a new traffic car waits parked at slice 0
        float off[3] = {w.parkOffset[0], w.parkOffset[1], w.parkOffset[2]};
        w.placeCar(w, car, 0, off, w.reverseRaw);
        nfs4AiPark(w, car);
        car.i(0x5bc) = 1;
    }
    return 0;
}

void nfs4AiFinishedSpeed(const Nfs4AiWorld& w, Nfs4Rec car)
{
    const int s = car.slice();
    const bool past = w.reverseRaw != 0 ? w.sliceCount - 20 > s : s > 20;
    const float lo = float(double(car.f(0x818)) - double(car.f(0x90)));
    const float hi = float(double(car.f(0x818)) + double(car.f(0x90)));
    // the original compares the sides x 65536 (fixed point) with the road's edges in metres
    const float leftEdge = float(-(double(lanesLeft(w, s)) * double(sliceF(w, s, 0x38))));
    const float rightEdge = float(double(lanesRight(w, s)) * double(sliceF(w, s, 0x3c)));
    const double a = std::nearbyint(double(lo) * double(65536.0f)), b = std::nearbyint(double(hi) * double(65536.0f));
    const bool outside = a < double(leftEdge) || a > double(rightEdge) || b < double(leftEdge) || b > double(rightEdge);
    car.f(0x804) = outside || past ? 0.0f : 11.0f;
    if (w.reverseRaw != 0) car.b(0x807) ^= 0x80;
}

bool nfs4AiRacerTask(const Nfs4AiWorld& w, Nfs4Rec car)
{
    if (w.gameType == 3) return false;   // pursuit lane votes: not ported
    const uint32_t s0 = car.u(0x688);
    if (s0 > 1 && s0 != 4) return false;   // states 2, 3, 5, 6, 7: not ported
    const int gate = nfs4AiBrainGate(w, car);
    if (gate < 0) return false;
    if (gate == 0) return true;
    car.b(0x5a9) &= 0xbf;
    car.i(0x5ec) = 0;
    nfs4AiMarkHumanNear(w, car);
    nfs4AiTurnedAround(car, w.reverse);
    if (s0 == 4)
    {   // finished (car+0x2ac 3 / 4): roll out past the line, then stop
        nfs4AiFinishedSpeed(w, car);
        nfs4AiPrepareBrainScratch(w, car);
        nfs4AiPickLane(w, car);
        nfs4AiLaneTarget(w, car);
        car.i(0x6b4) = w.tick;
        return true;
    }
    if (s0 == 0)
    {
        car.f(0x6b0) = float((double(w.rec(car.u(0x474)).f(0x180)) + -67.0545) * 0.045774224105044226);
        const int e = nfs4AiPursuitEvent(w);
        if (e == 1) { car.i(0x688) = 3; return true; }
        if (e == 2) { car.i(0x68c) = 3; car.i(0x688) = 2; return true; }
        if (e == 3) { car.i(0x68c) = 1; car.i(0x688) = 2; return true; }
        car.i(0x688) = 1;
    }
    if (nfs4AiSlowAfterHit(w, car)) return true;
    nfs4AiPrepareBrainScratch(w, car);
    if (!nfs4AiStuckWatchdog(w, car)) return false;   // car_user_reset: not ported
    if (car.i(0x834) == 0)
    {
        nfs4AiHumansAround(w, car);
        nfs4AiPassing(w, car);
        nfs4AiDesiredSpeed(w, car);
        nfs4AiPullOverStop(car);
        nfs4AiFollowAhead(w, car);
        nfs4AiSpeedLaneVotes(w, car);
        nfs4AiStartFollowCheck(w, car);
        nfs4AiNeighbourLaneVotes(w, car);
        nfs4AiRacingLaneVotes(w, car);
        nfs4AiBlockVotes(w, car);
        if (car.b(0x5a9) & 0x80)
        {
            nfs4AiOffLineSlowdown(w, car);
            nfs4AiWreckVotes(w, car);
            nfs4AiHazardVotes(w, car);
            nfs4AiClosingSpeedVotes(w, car);
            nfs4AiCloseAheadVotes(w);
            nfs4AiPropVotes(w, car);
        }
        else
        {
            nfs4AiCollectLaneVotes(w, car);
            nfs4AiDropBlockedLaneVotes(w);
            if (car.i(0x698) != 0) nfs4AiClearLaneVotes(w);
        }
        nfs4AiSlowCarAhead(w, car);
        // (pursuit lane votes) returns 0 outside pursuit races
        nfs4AiPickLane(w, car);
        nfs4AiLaneTarget(w, car);
        nfs4AiRacingLineFree(w, car);
    }
    else
    {
        nfs4AiPickLane(w, car);
        nfs4AiLaneTarget(w, car);
    }
    if (w.rec(car.u(0x5b4)).i(0) == 2)
    {
        car.i(0x688) = 5;
        w.rec(car.u(0x5b4)).i(0x34) = w.tick + 0x140;
        if (car.b(0x5a9) & 1) w.rec(car.u(0x5b4)).i(0x34) += 0x280;
    }
    if ((car.b(0x1f8) & 1) && (car.i(0x2ac) == 3 || car.i(0x2ac) == 4)) car.i(0x688) = 4;
    return true;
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


// traffic

bool nfs4AiCarWithin700(const Nfs4AiWorld& w, const float* position, uint32_t other)
{
    if (other == 0) return false;
    const Nfs4Rec o = w.rec(other);
    const float dx = float(double(position[0]) - double(o.f(0x8)));
    const float dz = float(double(position[2]) - double(o.f(0x10)));
    return !(double(dz) * double(dz) + double(dx) * double(dx) > 490000.0);
}

uint32_t nfs4AiRacerWithin700(const Nfs4AiWorld& w, Nfs4Rec car)
{
    for (int k = 0; k < w.carCount; ++k)
    {
        const uint32_t c = w.cars[k];
        const uint8_t f = w.rec(c).b(0x1f8);
        if ((f & 1) == 0 && (f & 0x20) == 0) continue;
        if (nfs4AiCarWithin700(w, car.position(), c)) return c;
    }
    return 0;
}

bool nfs4AiShouldPark(const Nfs4AiWorld& w, Nfs4Rec car)
{
    if ((car.b(0x5a8) & 2) == 0) return false;
    if (car.b(0x1f8) & 0x10)
    {
        if (!nfs4AiCarWithin700(w, car.position(), car.u(0x67c)))
        {
            car.u(0x67c) = nfs4AiRacerWithin700(w, car);
            if (car.u(0x67c) == 0) return true;
        }
    }
    return false;
}

float nfs4AiTrafficSpeed(const Nfs4AiWorld& w, Nfs4Rec car)
{
    return car.i(0x66c) == 0 && w.night ? fromBits(0x418f0cb3) : fromBits(0x4217fd7e);   // 17.88 / 38.0 m/s
}

namespace {
void flipForDirection(const Nfs4AiWorld& w, Nfs4Rec car)
{
    if (w.reverseRaw != 0) car.b(0x807) ^= 0x80;    // the sign of the desired speed
    if (car.b(0x5a9) & 2) car.b(0x807) ^= 0x80;      // oncoming lane
}
}

void nfs4AiTrafficCruiseSpeed(const Nfs4AiWorld& w, Nfs4Rec car)
{
    car.desiredSpeed() = float(double(nfs4AiSectionSpeed(w, car.slice())) + 1.0);
    if (car.b(0x1f8) & 0x10)
    {
        const uint32_t kind = w.rec(car.u(0x218)).u(0x14);
        if (kind == 0x3f || kind == 0x40)
        {
            const float cap = kind == 0x3f ? fromBits(0x417a5639) : fromBits(0x4132cfdf);   // 15.65 / 11.18 m/s
            if (car.desiredSpeed() > cap) car.desiredSpeed() = cap;
        }
    }
    const float t = nfs4AiTrafficSpeed(w, car);
    if (car.desiredSpeed() > t) car.desiredSpeed() = t;
    flipForDirection(w, car);
}

void nfs4AiTrafficPullOverSpeed(const Nfs4AiWorld& w, Nfs4Rec car)
{
    car.desiredSpeed() = fromBits(0x4156930c);   // 13.41 m/s
    const float t = nfs4AiTrafficSpeed(w, car);
    if (car.desiredSpeed() > t) car.desiredSpeed() = t;
    flipForDirection(w, car);
}

void nfs4AiTrafficFollow(const Nfs4AiWorld& w, Nfs4Rec car)
{
    const uint32_t aheadAddr = uint32_t(w.brainI(0x30));
    if (aheadAddr == 0) return;
    const Nfs4Rec ahead = w.rec(aheadAddr);
    const int dist = w.brainI(0x3c);
    if ((car.f(0x820) < 0.0f) != (ahead.f(0x820) < 0.0f))
    {   // the car ahead drives the other way
        car.desiredSpeed() = float(double(car.desiredSpeed()) * 0.4);
        return;
    }
    const float gap = float(std::fabs(double(car.desiredSpeed())) - double(ahead.f(0x824)));
    const int reach = truncInt((double(car.f(0x98)) + double(ahead.f(0x98)) + 5.0) * 0.21666666666666667);
    if (!(dist > reach))
    {
        car.desiredSpeed() = float(double(ahead.f(0x820)) * double(fromBits(0x3f666666)));   // 0.9
        return;
    }
    if (0.0 >= double(gap)) return;
    const int x = int(std::nearbyint(double(ahead.f(0x820)) * 0.5793742757821553 + -0.5));
    int n = truncInt(std::fabs(double(x)));
    if (n < 4) n = 4;
    if (dist > n) return;
    if (!(double(ahead.f(0x824)) >= 3.0)) return;
    const float adj = float(double(n - dist) * 10.0 / double(n));
    if (0.0 >= double(car.desiredSpeed())) car.desiredSpeed() = float(double(ahead.f(0x820)) + double(adj));
    else car.desiredSpeed() = float(double(ahead.f(0x820)) - double(adj));
}

void nfs4AiTrafficYieldToHumans(const Nfs4AiWorld& w, Nfs4Rec car)
{
    for (int k = 0; k < 3; ++k)
    {
        const uint32_t c = uint32_t(w.brainI(0x2c + 4 * uint32_t(k)));
        if (c == 0 || w.brainI(0x38 + 4 * uint32_t(k)) > 7) continue;
        const Nfs4Rec o = w.rec(c);
        if ((o.b(0x1f8) & 0x20) && o.i(0x6ec) == 1)
        {
            car.desiredSpeed() = float(double(car.desiredSpeed()) * 0.5);
            w.brainI(0xd4 + 4 * uint32_t(k)) -= 7;
        }
    }
}

void nfs4AiTrafficPassStart(const Nfs4AiWorld& w, Nfs4Rec car)
{
    car.b(0x5a8) |= 8;
    car.i(0x5d0) = w.tick + 0x40;
    const uint32_t s = car.u(0x5f4);
    car.i(0x5f4) = s == 0 ? 1 : s == 1 ? 2 : 0;
}

void nfs4AiTrafficPassTimer(const Nfs4AiWorld& w, Nfs4Rec car)
{
    if ((car.b(0x5a8) & 8) == 0 || !(w.tick > car.i(0x5d0))) return;
    car.b(0x5a8) &= 0xf7;
    const uint32_t s = car.u(0x5f4);
    if (s == 1) car.i(0x5f4) = 0;
    else if (s == 2) car.i(0x5f4) = 1;
}

void nfs4AiTrafficPass(const Nfs4AiWorld& w, Nfs4Rec car)
{
    if (car.b(0x5a8) & 8) { nfs4AiTrafficPassTimer(w, car); return; }
    if ((car.b(0x5a9) & 2) == 0) return;
    const uint32_t aheadAddr = uint32_t(w.brainI(0x30));
    if (aheadAddr != 0 && w.brainI(0x3c) == 7)
    {
        const Nfs4Rec ahead = w.rec(aheadAddr);
        if ((car.f(0x820) < 0.0f) != (ahead.f(0x820) < 0.0f) && (ahead.b(0x1f8) & 4))
        {
            const float dv = float(double(car.f(0x820)) - double(ahead.f(0x820)));
            if (std::fabs(double(dv)) > 20.0) nfs4AiTrafficPassStart(w, car);
            if (std::fabs(double(dv)) > 23.0) nfs4AiHonk(w, car, w.trafficHonk);
        }
    }
    if (w.brainI(0x70) == 0) return;
    for (int k = 0; k < 3; ++k)
    {
        const uint32_t c = uint32_t(w.brainI(0x2c + 4 * uint32_t(k)));
        if (c != 0 && (w.rec(c).b(0x1f8) & 4)) { nfs4AiTrafficPassStart(w, car); return; }
    }
}

void nfs4AiTrafficScaleVotes(const Nfs4AiWorld& w)
{
    for (int k = 0; k < 3; ++k) w.brainI(0x74 + 4 * uint32_t(k)) *= 10;
}

void nfs4AiTrafficSpeedVotes(const Nfs4AiWorld& w, Nfs4Rec car)
{
    if (nfs4AiHardRoadAhead(w, car)) return;
    const int reach = int(std::nearbyint(double(car.f(0x824)) * 2.0 * 0.16666666666666666));
    for (int k = 0; k < 3; ++k)
    {
        const uint32_t c = uint32_t(w.brainI(0x2c + 4 * uint32_t(k)));
        if (c == 0) continue;
        const float cs = w.rec(c).f(0x820);
        const int dist = w.brainI(0x38 + 4 * uint32_t(k));
        const float rel = float(double(car.f(0x820)) - double(cs));
        const float want = float(double(car.desiredSpeed()) - double(cs));
        int32_t& votes = w.brainI(0xe0 + 4 * uint32_t(k));
        if (!(0.0 >= double(rel))) votes += int(std::nearbyint(double(rel) * -0.5));
        if (!(0.0 >= double(want))) votes += int(std::nearbyint(double(want) * -0.1));
        if (dist < reach)
        {
            if (!(0.0 >= double(rel))) votes += int(std::nearbyint(double(rel) * -1.3));
            if (!(0.0 >= double(want))) votes += int(std::nearbyint(double(want) * -0.5));
        }
    }
}

void nfs4AiTrafficGapVotes(const Nfs4AiWorld& w, Nfs4Rec car)
{
    for (int k = 0; k < 3; ++k)
    {
        const uint32_t K = 4 * uint32_t(k);
        const uint32_t ahead = uint32_t(w.brainI(0x2c + K));
        const uint32_t behind = uint32_t(w.brainI(0x44 + K));
        if (k != 1 && behind != 0)
        {
            const int reach = truncInt((double(car.f(0x98)) + double(w.rec(behind).f(0x98)) + 5.0) * 0.21666666666666667);
            if (!(-w.brainI(0x50 + K) > reach)) { w.brainI(0xf8 + K) += -18; continue; }   // a car close behind in that lane
        }
        if (ahead == 0) { w.brainI(0xec + K) += 5; continue; }
        if (w.brainI(0x38 + K) >= 3) continue;
        int v = -6;
        if (w.rec(ahead).b(0x1f8) & 0x20) v -= 18;
        if (*reinterpret_cast<const uint16_t*>(w.brain + 0x5c + 2 * uint32_t(k)) == 0) v /= 2;
        w.brainI(0xf8 + K) += v;
    }
}

void nfs4AiTrafficPullOverVotes(const Nfs4AiWorld& w, Nfs4Rec car)
{
    const int s = car.slice();
    const int lane = car.lane();
    if (6 - lanesLeft(w, s) > lane || lanesRight(w, s) + 7 < lane) w.brainI(0x9c) += 100;
    else if (lane < 7) w.brainI(0x98) += 100;
    else w.brainI(0xa0) += 100;
}

int nfs4AiTrafficStoppedCount(const Nfs4AiWorld& w)
{
    int n = 0;
    for (int k = 0; k < w.trafficCount; ++k)
    {
        const Nfs4Rec c = w.rec(w.trafficCars[k]);
        if ((c.b(0x5a8) & 4) == 0 && c.i(0x684) == 4) ++n;
    }
    return n;
}

bool nfs4AiSirenNear(const Nfs4AiWorld& w, Nfs4Rec car, int extra)
{
    const int s = car.slice();
    const int stopped = 2 * nfs4AiTrafficStoppedCount(w);
    for (int k = 0; k < w.humanCount; ++k)
    {
        const Nfs4Rec h = w.rec(w.humanCars[k]);
        if ((h.b(0x6c4) & 0x10) == 0) continue;
        const int d = nfs4AiSliceDelta(w, h.slice(), s);
        if ((d > 0 ? d : -d) < extra + 0x16 + stopped) return true;
    }
    return false;
}

bool nfs4AiTrafficWrecked(const Nfs4AiWorld& w, Nfs4Rec car)
{
    if (w.damageOption != 0 && w.damageOption != 2) return false;
    bool r = false;
    for (uint32_t k = 0; k < 4; ++k)
    {   // the original compares the floats' bits as integers
        if (car.i(0x568 + 4 * k) > 0x3ecccccd) r = true;   // 0.4
        if (car.i(0x558 + 4 * k) > 0x3ecccccd) r = true;
    }
    if (car.i(0x57c) > 0x3f000000) r = true;                  // 0.5
    if (car.i(0x578) > 0x3f000000) r = true;
    return r;
}

bool nfs4AiAtRoadEdge(const Nfs4AiWorld& w, Nfs4Rec car)
{
    const int s = car.slice();
    const float lat = car.lateralPosition();
    if (-(double(lanesLeft(w, s)) * double(sliceF(w, s, 0x38))) + 2.0 > double(lat)) return true;
    return !(double(lanesRight(w, s)) * double(sliceF(w, s, 0x3c)) + -2.0 >= double(lat));
}

void nfs4AiResetDrivetrain(Nfs4Rec car)
{
    car.b(0x44e) = 2;
    car.b(0x453) = 2;
    car.b(0x44f) = 0;
    for (uint32_t o = 0x2d0; o <= 0x2e4; o += 4) car.i(o) = 0;
    for (uint32_t o = 0x434; o <= 0x448; o += 4) car.i(o) = 0;
    car.i(0x4e4) = 0;
    car.i(0x500) = 0;
    car.i(0x510) = 0;
    car.i(0x514) = 0;
    car.i(0x2cc) = 0;
}

void nfs4AiRestartStopped(const Nfs4AiWorld&, Nfs4Rec car)
{
    if (car.w(0x1a4) != 0 || !(double(car.f(0x80)) > 0.9)) return;
    car.i(0x5d8) = 0;
    nfs4AiResetDrivetrain(car);
    car.b(0x451) = 0xff;
    nfs4AiAirborneDamping(car);
}

bool nfs4AiTrafficTask(const Nfs4AiWorld& w, Nfs4Rec car)
{
    const int gate = nfs4AiBrainGate(w, car);
    if (gate < 0) return false;
    if (gate == 0) return true;
    uint32_t state = car.u(0x684);
    if (state > 5) { car.i(0x684) = 1; state = 1; }
    if (state == 0) { car.i(0x684) = 1; state = 1; }
    switch (state)
    {
    case 1:   // driving
        nfs4AiTrafficCruiseSpeed(w, car);
        nfs4AiPrepareBrainScratch(w, car);
        nfs4AiTrafficScaleVotes(w);
        nfs4AiTrafficPass(w, car);
        nfs4AiTrafficFollow(w, car);
        nfs4AiTrafficYieldToHumans(w, car);
        nfs4AiTrafficSpeedVotes(w, car);
        nfs4AiTrafficGapVotes(w, car);
        nfs4AiCollectLaneVotes(w, car);
        nfs4AiPickLane(w, car);
        nfs4AiLaneTarget(w, car);
        if (nfs4AiSirenNear(w, car, 0)) car.i(0x684) = 3;
        if (nfs4AiTrafficWrecked(w, car)) car.i(0x684) = 3;
        return true;
    case 3:   // pulling over
        nfs4AiPrepareBrainScratch(w, car);
        nfs4AiTrafficPullOverSpeed(w, car);
        nfs4AiTrafficPullOverVotes(w, car);
        nfs4AiWreckVotes(w, car);
        nfs4AiHazardVotes(w, car);
        nfs4AiClosingSpeedVotes(w, car);
        nfs4AiCloseAheadVotes(w);
        nfs4AiPickLane(w, car);
        nfs4AiLaneTarget(w, car);
        if (nfs4AiSirenNear(w, car, 2) || nfs4AiTrafficWrecked(w, car))
        {
            if (nfs4AiAtRoadEdge(w, car)) car.i(0x684) = 4;
            return true;
        }
        car.i(0x684) = 1;
        return true;
    case 4:   // standing at the edge
        if (!nfs4AiAtRoadEdge(w, car)) { car.i(0x684) = 3; return true; }
        car.desiredSpeed() = 0.0f;
        nfs4AiRestartStopped(w, car);
        if (nfs4AiSirenNear(w, car, 2)) return true;
        if (nfs4AiTrafficWrecked(w, car)) return true;
        car.i(0x684) = 1;
        return true;
    default:  // 2, 5: nothing
        return true;
    }
}



// traffic spawning

uint32_t nfs4AiRandomScaled(const Nfs4AiWorld& w, uint32_t n)
{
    const uint32_t prod = *w.randomState * *w.randomMultiplier;
    *w.randomLast = prod;
    *w.randomState = prod & 0xffff;
    const uint32_t x = (prod & 0xffff00) >> 8;
    return (x * n) >> 16;
}

uint32_t nfs4AiRacerNearSlice(const Nfs4AiWorld& w, int slice)
{
    for (int k = 0; k < w.carCount; ++k)
    {
        const Nfs4Rec c = w.rec(w.cars[k]);
        if ((c.b(0x1f8) & 1) == 0 && (c.b(0x1f8) & 0x20) == 0) continue;
        int d = nfs4AiSliceDelta(w, c.slice(), slice);
        d = d > 0 ? d : -d;
        if (d < 0x31) return w.cars[k];
    }
    return 0;
}

bool nfs4AiLaneGapNear(const Nfs4AiWorld& w, int s)
{
    const int n = w.sliceCount;
    bool r = nfs4AiLanesHaveGap(w, s - 2 < 0 ? s - 2 + n : s - 2);
    r = nfs4AiLanesHaveGap(w, s - 1 < 0 ? s - 1 + n : s - 1) || r;
    r = nfs4AiLanesHaveGap(w, s) || r;
    r = nfs4AiLanesHaveGap(w, s + 1 >= n ? s + 1 - n : s + 1) || r;
    r = nfs4AiLanesHaveGap(w, s + 2 >= n ? s + 2 - n : s + 2) || r;
    return r;
}

uint32_t nfs4AiLeastWatched(const Nfs4AiWorld& w)
{
    int counts[54] = {};
    const int n = w.watchedCount;
    for (int i = 0; i < n && i < 54; ++i)
        for (int k = 0; k < w.trafficCount; ++k)
        {
            const Nfs4Rec t = w.rec(w.trafficCars[k]);
            if ((t.b(0x5a8) & 4) == 0 && t.u(0x67c) == w.watched[i]) ++counts[i];
        }
    int best = 10000;
    uint32_t r = w.cars[0];
    for (int i = 0; i < n && i < 54; ++i)
        if (counts[i] < best) { best = counts[i]; r = w.watched[i]; }
    return r;
}

void nfs4AiTrafficSpawnSlice(const Nfs4AiWorld& w, Nfs4Rec car)
{
    int sign = 1;
    const uint32_t fa = car.u(0x67c);
    if (fa != 0)
    {
        const Nfs4Rec f = w.rec(fa);
        const bool oncoming = (car.b(0x5a9) & 2) != 0;
        const bool fast = double(f.f(0x824)) > 13.4109;
        if (f.i(0x554) != 0) sign = !oncoming ? -1 : fast ? -1 : 1;
        else sign = oncoming ? 1 : fast ? 1 : -1;
    }
    int step = sign * 0x97;
    const Nfs4Rec f = w.rec(car.u(0x67c));
    for (;;)
    {
        const int dir = ((f.b(0x5a9) & 2) == 0 ? 1 : 0) ^ w.reverseRaw;
        const int v = dir != 0 ? step : -step;
        int s = v + f.slice();
        if (v >= 0) { if (s >= w.sliceCount) s -= w.sliceCount; }
        else if (s < 0) s += w.sliceCount;
        step += sign * 20;
        if (nfs4AiLaneGapNear(w, s)) continue;
        if (nfs4AiRacerNearSlice(w, s) != 0) continue;
        car.slice() = s;
        return;
    }
}

void nfs4AiPlaceMoving(const Nfs4AiWorld& w, Nfs4Rec car)
{
    const int reversed = w.reverseRaw ^ ((car.b(0x5a9) & 2) ? 1 : 0);
    const float off[3] = {car.lateralTarget(), 1.0f, w.spawnOffset[2]};
    w.placeCar(w, car, car.slice(), off, reversed);
    const double speed = double(car.trackSpeed());
    float fwd[3]; std::memcpy(fwd, car.v(0x4c), 12);
    for (int j = 0; j < 3; ++j) car.velocity()[j] = float(double(fwd[j]) * speed);
    for (uint32_t o = 0x58; o <= 0x60; o += 4) car.i(o) = 0;
    car.w(0x1a4) = 0;
    car.i(0x510) = 0;
    car.i(0x514) = 0;
    car.i(0x5d8) = 0;
}

void nfs4AiTrafficSetUp(const Nfs4AiWorld& w, Nfs4Rec car)
{
    if (w.repairCar) w.repairCar(w, car);
    const int s = car.slice();
    const bool same = (car.b(0x5a9) & 2) == 0;
    double lat;
    if ((((same ? 1 : 0) ^ w.reverseRaw) != 0 && w.sideRule == 1) || (((same ? 0 : 1) ^ w.reverseRaw) != 0 && w.sideRule == -1))
    {   // the outer lane on the right
        const float width = sliceF(w, s, 0x3c);
        lat = double(lanesRight(w, s)) * double(width) - double(width) * 0.5;
    }
    else
    {
        const float width = sliceF(w, s, 0x38);
        lat = double(lanesLeft(w, s)) * -double(width) + double(width) * 0.5;
    }
    car.lateralTarget() = float(lat);
    car.f(0x5e0) = w.laneJitter[nfs4AiRandomScaled(w, 4)];
    car.lateralTarget() = float(double(car.f(0x5e0)) + double(car.lateralTarget()));
    nfs4AiTrafficCruiseSpeed(w, car);
    car.f(0x820) = car.desiredSpeed();
    car.f(0x824) = float(std::fabs(double(car.f(0x820))));
    nfs4AiPlaceMoving(w, car);
}

void nfs4AiTrafficSpawn(const Nfs4AiWorld& w, Nfs4Rec car)
{
    if (nfs4AiRandomScaled(w, 100) > 0x45 || w.sideRuleOff) car.b(0x5a9) &= 0xfd;
    else car.b(0x5a9) |= 2;   // oncoming
    if (w.watchedCount > 1) car.u(0x67c) = nfs4AiLeastWatched(w);
    else if (w.humanSlots != 0)
    {   // one watched car: the last AI racer that has not finished
        car.u(0x67c) = w.watched[0];
        for (int k = 0; k < w.aiCount; ++k)
        {
            const Nfs4Rec a = w.rec(w.aiCars[k]);
            if ((a.b(0x1f8) & 1) && (a.i(0x2ac) == 3 || a.i(0x2ac) == 4)) continue;
            car.u(0x67c) = w.aiCars[k];
        }
    }
    else car.u(0x67c) = w.watched[0];
    nfs4AiTrafficSpawnSlice(w, car);
    nfs4AiTrafficSetUp(w, car);
}

bool nfs4AiTrafficMayReturn(const Nfs4AiWorld& w, Nfs4Rec car)
{
    if (w.raceStartTick + 0x580 > w.tick) return false;
    if (car.i(0x5dc) <= 0) return false;
    if (--car.i(0x5dc) != 0) return false;
    return w.trafficCount - *w.parkedCount < w.maxActiveTraffic;
}

void nfs4AiPark(const Nfs4AiWorld& w, Nfs4Rec car)
{
    car.u(0x67c) = 0;
    car.i(0x5dc) = int32_t(nfs4AiRandomScaled(w, uint32_t(w.parkTicksRange)) + 1);
    car.b(4) = 0;
    ++*w.parkedCount;
    car.b(0x5a8) |= 4;
}

void nfs4AiUnpark(const Nfs4AiWorld& w, Nfs4Rec car)
{
    car.b(0x5a8) &= 0xfb;
    --*w.parkedCount;
    car.b(4) = 1;
    if (car.b(0x1f8) & 0x10) nfs4AiTrafficSpawn(w, car);
    if (car.b(0x1f8) & 0x20) nfs4AiPoliceSpawn(w, car);
}

namespace {
// a police car's top speed (at night without lights 26.82 m/s)
float policeSpeedCap(const Nfs4AiWorld& w, Nfs4Rec car) { return car.i(0x66c) == 0 && w.night ? fromBits(0x41d6930c) : car.f(0x6e4); }
}

void nfs4AiPoliceCruiseSpeed(const Nfs4AiWorld& w, Nfs4Rec car, float factor, float add)
{
    car.desiredSpeed() = float(double(nfs4AiSectionSpeed(w, car.slice())) * double(factor) + double(add));
    const float cap = policeSpeedCap(w, car);
    if (double(car.desiredSpeed()) > double(cap)) car.desiredSpeed() = cap;
    if (w.reverseRaw != 0) car.b(0x807) ^= 0x80;
    if (car.b(0x5a9) & 2) car.b(0x807) ^= 0x80;
}

void nfs4AiPoliceSpawn(const Nfs4AiWorld& w, Nfs4Rec car)
{
    const Nfs4Rec point = w.rec(car.u(0x774));
    car.slice() = point.i(0) >> 16;
    for (;;)
    {   // 10 slices on (in the car's direction) while there is a lane gap near
        const int s = car.slice();
        if (!nfs4AiLaneGapNear(w, s)) break;
        const int dir = ((car.b(0x5a9) & 2) == 0 ? 1 : 0) ^ w.reverseRaw;
        int t = s + (dir != 0 ? 10 : -10);
        if (t >= w.sliceCount) t -= w.sliceCount;
        else if (t < 0) t += w.sliceCount;
        car.slice() = t;
    }
    if (point.b(6) != 0) car.b(0x5a9) |= 2;
    else car.b(0x5a9) &= 0xfd;
    if (w.sideRuleOff) car.b(0x5a9) &= 0xfd;
    const int s = car.slice();
    const bool same = (car.b(0x5a9) & 2) == 0;
    double lat;
    if ((((same ? 1 : 0) ^ w.reverseRaw) != 0 && w.sideRule == 1) || (((same ? 0 : 1) ^ w.reverseRaw) != 0 && w.sideRule == -1))
    {
        const float width = sliceF(w, s, 0x3c);
        lat = double(lanesRight(w, s)) * double(width) - double(width) * 0.5;
    }
    else
    {
        const float width = sliceF(w, s, 0x38);
        lat = double(lanesLeft(w, s)) * -double(width) + double(width) * 0.5;
    }
    car.lateralTarget() = float(lat);
    car.f(0x5e0) = 1.0f;
    car.lateralTarget() = float(double(car.f(0x5e0)) + double(car.lateralTarget()));
    nfs4AiPoliceCruiseSpeed(w, car, fromBits(0x3f9851ec), 0.0f);
    car.f(0x820) = car.desiredSpeed();
    car.f(0x824) = float(std::fabs(double(car.f(0x820))));
    car.i(0x5b0) = 0;
    car.b(0x6c4) &= 0xef;   // siren off
    car.i(0x6ec) = 0;
    nfs4AiPlaceMoving(w, car);
    car.u(0x6d0) = nfs4AiRandomScaled(w, 3);
    float top = 0.0f;   // the fastest pursued car's top speed
    for (int k = 0; k < w.pursuedCount; ++k)
    {
        const float v = w.rec(w.rec(w.pursuedCars[k]).u(0x474)).f(0x180);
        if (double(v) > double(top)) top = v;
    }
    if (0.0 < double(top))
    {
        const float own = w.rec(car.u(0x474)).f(0x180);
        car.f(0x6e4) = double(top) <= double(own) ? top : own;
    }
    if (w.policeCount - 1 == car.i(0x6c8)) nfs4AiPoliceRadio(w, car, 0x17, car);
}

int nfs4AiSpawnReady(const Nfs4AiWorld& w, Nfs4Rec car)
{
    if (car.b(0x1f8) & 0x10) return nfs4AiTrafficMayReturn(w, car) ? 1 : 0;
    return (car.b(0x1f8) & 0x20) ? 1 : 0;
}


// the police task's parts

bool nfs4AiPoliceFirstCall(const Nfs4AiWorld& w, Nfs4Rec car)
{
    Nfs4Rec point = w.rec(car.u(0x774));
    if (point.b(1) != 0) return false;
    point.b(1) = 1;
    return true;
}

void nfs4AiPoliceRacerNear(const Nfs4AiWorld& w, Nfs4Rec car)
{
    const int s = car.slice();
    car.b(0x6c5) &= 0xfd;
    for (int k = 0; k < w.racers; ++k)
    {
        const Nfs4Rec r = w.rec(w.racerCars[k]);
        if ((r.b(0x1f8) & 1) && (r.i(0x2ac) == 3 || r.i(0x2ac) == 4)) continue;   // finished
        int d = nfs4AiSliceDelta(w, r.slice(), s);
        if (d <= 0) d = -d;
        if (d < 0x41) car.b(0x6c5) |= 2;
    }
}

namespace {
uint8_t* policeSpot(const Nfs4AiWorld& w, Nfs4Rec car) { return const_cast<uint8_t*>(w.wrecks) + 0x50 * size_t(car.i(0x6c8)); }
int32_t spotI(const uint8_t* p, uint32_t o) { int32_t v; std::memcpy(&v, p + o, 4); return v; }
}

void nfs4AiPoliceSpotClear(const Nfs4AiWorld& w, Nfs4Rec car)
{
    if (spotI(policeSpot(w, car), 0) == 0) return;
    car.b(0x6c5) &= 0xf7;
    if (w.hostCall) w.hostCall(w, 0x526d90, car.u(0x6c8), 0, 0, 0);
    if (w.addr(car) == w.viewCar && w.hostCall) w.hostCall(w, 0x42f150, 0x11, 0, 0, 0);
}

void nfs4AiPoliceStandDown(const Nfs4AiWorld& w, Nfs4Rec car)
{
    car.i(0x5b4) = 0;
    car.i(0x5b0) = 0;
    car.w(0x6c4) &= 0xf31f;
    car.b(0x5a9) &= 0xc3;
    car.b(0x6c4) &= 0xef;
    car.i(0x6ec) = 0;
    nfs4AiPoliceSpotClear(w, car);
}

void nfs4AiPoliceSpotCheck(const Nfs4AiWorld& w, Nfs4Rec car)
{
    const uint8_t* spot = policeSpot(w, car);
    if (spotI(spot, 0) == 0) return;
    const int at = spotI(spot, 0x34);
    int d = nfs4AiSliceDelta(w, at, car.slice());
    if ((d > 0 ? d : -d) > 0x27) { nfs4AiPoliceSpotClear(w, car); return; }
    for (int k = 0; k < w.racers; ++k)
    {
        d = nfs4AiSliceDelta(w, at, w.rec(w.racerCars[k]).slice());
        if ((d > 0 ? d : -d) >= 0x82) continue;
        if (w.reverseRaw != 0) d = -d;
        if (d < 0 && d > -0x27) nfs4AiPoliceRadio(w, car, 0x11, w.rec(w.racerCars[k]));
    }
}

void nfs4AiPoliceTurn(Nfs4Rec car)
{
    car.b(0x5a9) ^= 2;
    car.b(0x5a9) |= 0x10;
}

void nfs4AiPoliceEnterTurn(Nfs4Rec car)
{
    car.i(0x6c0) = car.i(0x6bc);
    car.i(0x6bc) = 3;
}

bool nfs4AiPoliceHeadsAway(const Nfs4AiWorld& w, Nfs4Rec car, int slice)
{
    const int ahead = nfs4AiSliceDelta(w, slice, car.slice()) >= 0 ? 1 : 0;
    if ((ahead ^ w.reverseRaw) != 0) return (car.b(0x5a9) & 2) != 0;
    return (car.b(0x5a9) & 2) == 0;
}

void nfs4AiPoliceTurnHome(const Nfs4AiWorld& w, Nfs4Rec car, bool now)
{
    const int home = w.rec(car.u(0x774)).i(0) >> 16;
    if (!nfs4AiPoliceHeadsAway(w, car, home)) return;
    if (!nfs4AiSliceCanTurn(w, car.slice())) return;
    if (now) nfs4AiPoliceTurn(car);
    else nfs4AiPoliceEnterTurn(car);
}

void nfs4AiPoliceCentreVotes(const Nfs4AiWorld& w, Nfs4Rec car)
{
    const int s = car.slice();
    const int lane = car.i(0x5c4);
    if (6 - lanesLeft(w, s) > lane || lanesRight(w, s) + 7 < lane) w.brainI(0x9c) += 100;
    else if (lane < 7) w.brainI(0x98) += 100;
    else w.brainI(0xa0) += 100;
}

bool nfs4AiSliceBetween(const Nfs4AiWorld& w, int slice, int from, int count)
{
    const int n = w.sliceCount;
    int to = from + count;
    if (count >= 0) { if (to >= n) to -= n; }
    else if (to < 0) to += n;
    if (to < from)
        return !(slice < from && slice > to);
    return slice >= from && slice <= to;
}

bool nfs4AiPoliceInZone(const Nfs4AiWorld& w, Nfs4Rec car)
{
    const Nfs4Rec point = w.rec(car.u(0x774));
    int32_t range; std::memcpy(&range, point.r + 2, 4);
    return nfs4AiSliceBetween(w, car.slice(), point.i(0) >> 16, range >> 16);
}

void nfs4AiPoliceMarkZone(const Nfs4AiWorld& w, Nfs4Rec car)
{
    if (nfs4AiPoliceInZone(w, car)) car.b(0x5a9) |= 8;
}

bool nfs4AiPoliceHomeReached(const Nfs4AiWorld& w, Nfs4Rec car)
{
    if (car.u(0x774) == 0) return false;
    if (w.rec(car.u(0x774)).b(0) != 0) return false;
    return nfs4AiPoliceInZone(w, car);
}

bool nfs4AiSliceCanTurn(const Nfs4AiWorld& w, int slice)
{
    if (nfs4AiLaneGapNear(w, slice)) return false;
    return (reinterpret_cast<const uint8_t*>(w.sliceInfo + slice)[1] & 2) == 0;
}

bool nfs4AiPursuable(const Nfs4AiWorld& w, Nfs4Rec racer)
{
    if ((racer.b(0x1f8) & 1) == 0) return false;
    if (racer.i(0x2ac) == 3 || racer.i(0x2ac) == 4) return false;
    if (racer.u(0x5b4) == 0) return false;
    const Nfs4Rec rec = w.rec(racer.u(0x5b4));
    if (w.tick <= rec.i(0x38)) return false;
    return rec.i(0x2c) > 0x40000000 || rec.i(0x30) != 0 || rec.i(0x24) != 0;
}

void nfs4AiPoliceCalmer(Nfs4Rec car) { if (car.i(0x6d0) > 0) --car.i(0x6d0); }
void nfs4AiPoliceAngrier(Nfs4Rec car) { if (car.u(0x6d0) < 8) ++car.i(0x6d0); }

void nfs4AiNoteExcessSpeed(const Nfs4AiWorld& w, Nfs4Rec racer)
{
    if (racer.r == w.mem) return;
    const float over = float(double(racer.f(0x824)) - double(nfs4AiSectionSpeed(w, racer.slice())));
    Nfs4Rec rec = w.rec(racer.u(0x5b4));
    if (!(double(rec.f(0x2c)) >= double(over))) rec.f(0x2c) = over;
}

void nfs4AiPoliceLeaveChase(const Nfs4AiWorld& w, Nfs4Rec car)
{
    if (car.u(0x5b4) == 0) return;
    Nfs4Rec rec = w.rec(car.u(0x5b4));
    int found = 8;
    for (int k = 0; k < rec.i(0x3c); ++k)
    {
        if (found == 8) { if (rec.u(0x40 + 4 * uint32_t(k)) == w.addr(car)) found = k; }
        else rec.u(0x3c + 4 * uint32_t(k)) = rec.u(0x40 + 4 * uint32_t(k));
    }
    --rec.i(0x3c);
    rec.u(0x40 + 4 * uint32_t(rec.i(0x3c))) = 0;
}

void nfs4AiPoliceRelease(const Nfs4AiWorld& w, Nfs4Rec car)
{
    const uint32_t ra = car.u(0x5b4);
    if (car.u(0x5b0) != 0 && ra != 0)
    {
        nfs4AiPoliceLeaveChase(w, car);
        Nfs4Rec rec = w.rec(ra);
        if (rec.i(0x3c) == 0)
        {
            ++rec.i(0x28);
            const int top = truncInt(double(w.rec(w.rec(car.u(0x5b0)).u(0x5b4)).f(0x2c)));
            rec.i(0x18) = top >= rec.i(0x18) ? top : rec.i(0x18);
            rec.i(0) = 0;
            rec.i(0x64) = 0;
        }
    }
    nfs4AiPoliceStandDown(w, car);
}

void nfs4AiPoliceGiveUp(const Nfs4AiWorld& w, Nfs4Rec car)
{
    if (car.u(0x5b4) == 0) return;
    nfs4AiPoliceRadio(w, car, 7, car);
    nfs4AiPoliceRelease(w, car);
    nfs4AiPoliceAngrier(car);
}

void nfs4AiClearContact(Nfs4Rec car) { car.i(0x930) = 0; car.i(0x934) = 0; }

int nfs4AiPoliceTargetScore(const Nfs4AiWorld& w, Nfs4Rec police, Nfs4Rec racer)
{
    const Nfs4Rec rec = w.rec(racer.u(0x5b4));
    if (racer.i(0x2ac) == 4) return 0;
    if (rec.i(0x64) != 0) return 0;
    if (!nfs4AiPursuable(w, racer)) return 0;
    int score = 1;
    if (police.r != w.mem && police.u(0x774) != 0)
    {
        const uint32_t target = w.rec(police.u(0x774)).u(0xc);
        if (target != 0 && w.rec(target).u(0x10) == w.addr(racer)) score += 100;
    }
    if (rec.i(0x24) != 0) score += 100;
    if (racer.b(0x1f8) & 4) score += 10;
    if (racer.b(0x5a9) & 1) score += 200;
    if (rec.i(0x3c) >= 8) return score;
    score += 3 * rec.i(0x28);
    score += 4 * rec.i(0x14);
    return truncInt(double(score) + double(rec.f(0x2c)));
}

void nfs4AiPoliceStartChase(const Nfs4AiWorld& w, int kind, Nfs4Rec police, Nfs4Rec racer, float speed)
{
    if (police.u(0x5b4) != 0) return;
    const uint32_t ra = racer.u(0x5b4);
    Nfs4Rec rec = w.rec(ra);
    if (rec.i(0) == 0)
    {
        rec.i(0) = 1;
        rec.i(4) = w.tick;
        rec.i(8) = 0xffffff;
        rec.i(0x3c) = 0;
        rec.i(0x64) = 0;
    }
    police.u(0x5b0) = w.addr(racer);
    police.b(0x6c4) |= 0x10;   // siren on
    police.i(0x6ec) = 1;
    police.u(0x5b4) = ra;
    rec.u(0x40 + 4 * uint32_t(rec.i(0x3c))) = w.addr(police);
    ++rec.i(0x3c);
    ++rec.i(0x18 + 4 * kind);
    if (kind == 1) ++rec.i(0x30);
    else if (kind != 3)
    {
        const float over = float(double(speed) - double(nfs4AiSectionSpeed(w, racer.slice())));
        if (!(double(rec.f(0x2c)) >= double(over))) rec.f(0x2c) = over;
    }
    if (!w.hostCall) return;
    if (rec.i(0x3c) == 1) nfs4AiPoliceRadio(w, police, rec.i(0x28) != 0 ? 5 : 4, racer);
    else nfs4AiPoliceRadio(w, police, 6, racer);
}

bool nfs4AiPoliceFindTarget(const Nfs4AiWorld& w, Nfs4Rec police)
{
    if (w.rec(police.u(0x774)).b(0) == 7) return false;
    const int range = (police.b(0x6c5) & 8) || (police.b(0x6c5) & 4) ? 3 : 0x1a;
    const int s0 = police.slice();
    int best = 0;
    uint32_t bestCar = 0;
    for (int k = 0; k < w.racers; ++k)
    {
        Nfs4Rec racer = w.rec(w.racerCars[k]);
        if (w.tick <= w.rec(racer.u(0x5b4)).i(0x38)) continue;
        if ((racer.b(0x1f8) & 1) && (racer.i(0x2ac) == 3 || racer.i(0x2ac) == 4)) continue;
        const int d = nfs4AiSliceDelta(w, racer.slice(), s0);
        const int limit = (racer.b(0x5a9) & 1) ? 0x34 : range;
        if ((d > 0 ? d : -d) > limit) continue;
        if ((racer.b(0x69c) & 3) == 0) continue;
        nfs4AiNoteExcessSpeed(w, racer);
        const int score = nfs4AiPoliceTargetScore(w, police, racer);
        if (score > best) { best = score; bestCar = w.racerCars[k]; }
    }
    int32_t& seen = *reinterpret_cast<int32_t*>(const_cast<uint8_t*>(w.policeData) + 0x140 + 4 * uint32_t(police.i(0x6c8)));
    if (bestCar != 0)
    {
        if (best > 1) nfs4AiPoliceStartChase(w, 0, police, w.rec(bestCar), 0.0f);
        else
        {
            const int32_t bit = int32_t(1u << (w.rec(bestCar).u(0x1e8) & 31));
            if ((seen & bit) == 0)
            {
                nfs4AiPoliceRadio(w, police, 3, w.rec(bestCar));
                seen |= bit;
            }
        }
    }
    else seen = 0;
    return police.u(0x5b0) != 0;
}

namespace {
uint32_t policeTargetRacer(const Nfs4AiWorld& w, Nfs4Rec police)
{
    const uint32_t target = w.rec(police.u(0x774)).u(0xc);
    return target != 0 ? w.rec(target).u(0x10) : 0;
}
}

bool nfs4AiPoliceAheadOfTarget(const Nfs4AiWorld& w, Nfs4Rec police)
{
    const uint32_t racer = policeTargetRacer(w, police);
    if (racer == 0) return false;
    const int d = nfs4AiSliceDelta(w, police.slice(), nfs4AiLookaheadSlice(w, w.rec(racer), 10.0f, 0, 400));
    return d > 0 && d < 0x68;
}

bool nfs4AiPoliceNarrowAhead(const Nfs4AiWorld& w, Nfs4Rec police)
{
    const uint32_t racer = policeTargetRacer(w, police);
    if (racer == 0) return false;
    const int s = police.slice();
    if (sliceI(w, s, 0x44) + sliceI(w, s, 0x48) > 3) return false;
    const int d = nfs4AiSliceDelta(w, s, nfs4AiLookaheadSlice(w, w.rec(racer), 30.0f, 0, 400));
    return d > 0 && d < 0x68;
}

bool nfs4AiPoliceLaneOffRoad(const Nfs4AiWorld& w, Nfs4Rec police)
{
    const int s = police.slice();
    const int lo = 6 - sliceI(w, s, 0x44), hi = sliceI(w, s, 0x48) + 7;
    auto off = [&](int lane) { return lane < lo || lane > hi; };
    if (off(police.i(0x5c4))) return true;
    if (w.rec(police.u(0x774)).b(0) != 5) return false;
    if (off(police.i(0x5c8)) || off(police.i(0x5cc))) return true;
    return police.i(0x5c4) == lo || police.i(0x5c4) == hi;
}

namespace {
// 0 when the event was already reported about that car (its bit in car+0x5ac), else 1
uint32_t policeRadio(const Nfs4AiWorld& w, Nfs4Rec police, int event, uint32_t about)
{
    return nfs4AiPoliceRadio(w, police, event, w.rec(about));
}
int word1a4(Nfs4Rec car) { return int(car.u(0x1a4) & 0xffff); }
}

void nfs4AiPoliceRadioStatus(const Nfs4AiWorld& w, Nfs4Rec police)
{
    const uint32_t ra = police.u(0x5b0);
    if (ra != 0)
    {
        Nfs4Rec racer = w.rec(ra);
        if (nfs4AiHumanNear(w, racer, police))
        {
            if (!(double(racer.f(0x80)) >= 0.2) && word1a4(racer) == 0) policeRadio(w, police, 0xe, ra);
            else racer.u(0x5ac) &= ~w.radioEventBits[0xe];
            if (double(racer.f(0x80)) > 0.4 && double(racer.f(0xdc)) > 1.2 && double(racer.f(0x824)) > 22.3515 && word1a4(racer) != 0)
                policeRadio(w, police, 0xf, ra);
            else racer.u(0x5ac) &= ~w.radioEventBits[0xf];
        }
    }
    if (!(double(police.f(0x80)) >= 0.2) && !(double(police.f(0x824)) >= 3.0) && word1a4(police) == 0) policeRadio(w, police, 0, w.addr(police));
    else police.u(0x5ac) &= ~w.radioEventBits[0];
}

void nfs4AiPoliceLongChaseRadio(const Nfs4AiWorld& w, Nfs4Rec police)
{
    const uint32_t recAt = police.u(0x5b4), ra = police.u(0x5b0);
    if (recAt == 0 || ra == 0) return;
    if (!(double(w.rec(ra).f(0x824)) > 6.5)) return;
    const Nfs4Rec rec = w.rec(recAt);
    const int since = w.tick - rec.i(4);
    const bool radio = rec.i(0x3c) <= 1 ? since > 0x280 : since > (rec.i(0x3c) - 1) * 0x500;
    if (radio) policeRadio(w, police, 0x18, ra);
}

void nfs4AiPoliceTargetGeometry(const Nfs4AiWorld& w, Nfs4Rec police)
{
    const uint32_t ra = police.u(0x5b0);
    if (ra == 0) return;
    const Nfs4Rec racer = w.rec(ra);
    int32_t* g = w.policeScratch;
    g[0] = !(0.0 >= double(racer.f(0x43c))) ? 1 : 0;
    g[1] = (racer.b(0x1f8) & 4) ? (racer.i(0x554) == 0 ? 1 : 0) : ((racer.b(0x5a9) & 2) ? 0 : 1);
    int d = nfs4AiSliceDelta(w, racer.slice(), police.slice());
    if (w.reverseRaw != 0) d = -d;
    g[2] = d;
    g[4] = (d >= 0 ? 1 : 0) ^ g[1];
    g[3] = racer.i(0x5c4) < police.i(0x5c4) ? 0 : racer.i(0x5c4) == police.i(0x5c4) ? 1 : 2;
}

void nfs4AiPoliceChaseLaneVotes(const Nfs4AiWorld& w, Nfs4Rec police)
{
    const uint32_t recAt = police.u(0x5b4), ra = police.u(0x5b0);
    if (ra == 0 || recAt == 0) return;
    const Nfs4Rec racer = w.rec(ra);
    const int32_t* g = w.policeScratch;
    const int dist = g[2] > 0 ? g[2] : -g[2];
    if (!(double(racer.f(0x824)) >= 15.64605) && police.i(0x834) == 0 && dist < 5) police.b(0x5a9) |= 4;
    auto vote = [&](int lane, int add) { w.brainI(0x11c + 4 * uint32_t(lane)) += add; };
    if (g[4] != 0) { vote(g[3], 10); return; }
    if (g[2] == 0 && !nfs4AiLanesHaveGap(w, police.slice())) { police.b(0x5a9) |= 4; return; }
    const bool racerBack = 0.0 > double(racer.f(0x820)), policeBack = 0.0 > double(police.f(0x820));
    if (racerBack != policeBack) { w.brainI(0xc8 + 4 * uint32_t(g[3])) += 0x46; return; }
    if (g[2] > 6 || w.rec(recAt).i(0) == 2) { vote(g[3], 10); return; }
    switch (g[3])
    {
    case 0: vote(0, 10); vote(1, 30); break;
    case 1: vote(1, 10); vote(2, 30); vote(0, 30); break;
    case 2: vote(2, 10); vote(1, 30); break;
    default: break;
    }
}

void nfs4AiPursuitCaughtUp(const Nfs4AiWorld& w, Nfs4Rec racer)
{
    const uint32_t recAt = racer.u(0x5b4);
    if (recAt == 0) return;
    Nfs4Rec rec = w.rec(recAt);
    if (rec.i(0) == 0 || (racer.b(0x1f8) & 0x20)) return;
    for (int k = 0; k < rec.i(0x3c); ++k)
    {
        const int d = nfs4AiSliceDelta(w, racer.slice(), w.rec(rec.u(0x40 + 4 * uint32_t(k))).slice());
        if ((d > 0 ? d : -d) < 0xd)
        {
            rec.i(0) = 2;
            rec.i(8) = w.tick + 0x140;
            return;
        }
    }
}

uint32_t nfs4AiSliceLaneFlag(const Nfs4AiWorld& w, int slice, int lane)
{
    int k = 8 - (7 - lane);
    if (k < 0) k = 0;
    if (k >= 0x10) k = 0xf;
    return uint32_t(sliceI(w, slice, 0x4c)) & (1u << (15 - k));
}

void nfs4AiPoliceTakeSpot(const Nfs4AiWorld& w, Nfs4Rec police)
{
    if (spotI(policeSpot(w, police), 0) == 0 && w.hostCall)
    {
        int lane = (police.b(0x6c8) & 1) ? 6 : 7;
        if (w.reverseRaw != 0) lane = 0xe - lane;
        w.hostCall(w, 0x526b10, police.u(0x6c8), uint32_t(police.slice()), uint32_t(lane), uint32_t(w.tick));
        if (w.addr(police) == w.viewCar) w.hostCall(w, 0x42f150, 0x10, 0, 0, 0);
        nfs4AiPoliceRadio(w, police, 0x10, police);
    }
    police.b(0x6c5) |= 8;
}

void nfs4AiPoliceTurnToTarget(const Nfs4AiWorld& w, Nfs4Rec police)
{
    const uint32_t ra = police.u(0x5b0);
    if (ra == 0) return;
    const Nfs4Rec racer = w.rec(ra);
    if (!(double(racer.f(0x824)) >= 3.0)) return;
    const bool racerBack = 0.0 > double(racer.f(0x820)), policeBack = 0.0 > double(police.f(0x820));
    if (racerBack == policeBack) return;
    float sum = float(double(racer.f(0x824)) + double(police.f(0x824)));
    const float cap = 84.9357f;
    if (double(sum) > double(cap)) sum = cap;
    const int ahead = truncInt(double(sum) * 120.0 * 0.011773612273755323 * 0.21666666666666667);
    const int32_t* g = w.policeScratch;
    const int s = police.slice();
    if (g[1] != 0)
    {
        if (-ahead < g[2] && nfs4AiSliceCanTurn(w, s) && (police.b(0x5a9) & 2)) nfs4AiPoliceTurn(police);
    }
    else if (g[2] < ahead && nfs4AiSliceCanTurn(w, s) && !(police.b(0x5a9) & 2)) nfs4AiPoliceTurn(police);
}

bool nfs4AiCarEventPop(const Nfs4AiWorld& w, Nfs4Rec car, uint32_t& kind, uint32_t& other)
{
    const uint32_t node = car.u(0x680);
    if (node == 0) { kind = 0; other = 0; return false; }
    Nfs4Rec n = w.rec(node);
    kind = n.u(0);
    other = n.u(4);
    car.u(0x680) = n.u(8);
    n.u(8) = *w.carEventFree;
    *w.carEventFree = node;
    return true;
}

void nfs4AiPoliceBackupUpdate(const Nfs4AiWorld& w, Nfs4Rec police, int keepOwn)
{
    if (police.u(0x5b0) == 0 || police.u(0x5b4) != 0) return;
    uint32_t kind = 0, other = 0;
    const uint32_t me = w.addr(police);
    if (nfs4AiCarEventPop(w, police, kind, other))
    {
        if (kind == 1)
        {
            const uint32_t leader = police.u(0x5b0);
            if (w.rec(leader).u(0x5b4) != 0) policeRadio(w, police, 0x1a, leader);
            else policeRadio(w, police, 0x15, me);
            police.u(0x5b0) = 0;
        }
        else if (kind == 2)
        {
            police.u(0x5b0) = 0;
            policeRadio(w, police, 0x1c, me);
        }
    }
    else
    {
        const uint32_t leader = police.u(0x5b0);
        if (w.rec(leader).b(0x6c5) & 8)
        {
            policeRadio(w, police, 0x16, leader);
            police.u(0x5b0) = 0;
        }
    }
    if (keepOwn != 0 || police.u(0x5b0) == 0) return;
    const Nfs4Rec leader = w.rec(police.u(0x5b0));
    police.u(0x5f4) = leader.u(0x5f4);
    police.u(0x6ec) = leader.u(0x6ec);
    if (leader.b(0x6c4) & 0x10) police.b(0x6c4) |= 0x10;
    else police.b(0x6c4) &= 0xef;
}

bool nfs4AiPoliceDropChase(const Nfs4AiWorld& w, Nfs4Rec police)
{
    const uint32_t ra = police.u(0x5b0);
    if (ra == 0) return false;
    const Nfs4Rec racer = w.rec(ra);
    if ((racer.b(0x1f8) & 1) && racer.i(0x2ac) == 3) return true;
    const int32_t* g = w.policeScratch;
    const int dist = g[2] > 0 ? g[2] : -g[2];
    if (dist > ((police.b(0x6c5) & 1) ? 0x5b : 0x4e)) return true;
    const Nfs4Rec rec = w.rec(police.u(0x5b4));
    if (w.racers <= 1 || rec.i(0x3c) <= 3) return false;
    bool other = false;
    for (int k = 0; k < w.racers; ++k)
    {
        if (w.racerCars[k] == ra) continue;
        const Nfs4Rec r = w.rec(w.racerCars[k]);
        const int d = nfs4AiSliceDelta(w, police.slice(), r.slice());
        if ((d > 0 ? d : -d) >= 0x1a) continue;
        nfs4AiNoteExcessSpeed(w, r);
        if (nfs4AiPoliceTargetScore(w, police, r) != 0) { other = true; break; }
    }
    if (!other) return false;
    int far = 0;
    uint32_t farCar = 0;
    for (int k = 0; k < rec.i(0x3c); ++k)
    {
        const uint32_t chaser = rec.u(0x40 + 4 * uint32_t(k));
        int d = chaser == w.addr(police) ? g[2] : nfs4AiSliceDelta(w, racer.slice(), w.rec(chaser).slice());
        if (d <= 0) d = -d;
        if (d > far) { far = d; farCar = chaser; }
    }
    return farCar == w.addr(police);
}

void nfs4AiPoliceChaseSpeed(const Nfs4AiWorld& w, Nfs4Rec police, int close)
{
    const uint32_t ra = police.u(0x5b0);
    if (ra == 0) return;
    const Nfs4Rec racer = w.rec(ra);
    const int32_t* g = w.policeScratch;
    float& want = police.desiredSpeed();
    const auto brainCar = [&](uint32_t o) { return uint32_t(w.brainI(o)); };
    if (police.i(0x834) == 1)
    {
        if (g[4] != 0) want = float(double(g[2]) * 4.0);
        else
        {
            const float k = float(double(g[2]) * 0.08 + 1.0);
            want = racer.f(0x820);
            want = float(double(want) * double(k));
            nfs4AiSetBacking(w, police, 1, 0);
        }
    }
    else if (!(double(racer.f(0x80)) >= 0.2) && (racer.u(0x1a4) & 0xffff) == 0 && g[2] < 2)
        want = float(double(racer.f(0x824)) * 0.2);
    else if (g[4] != 0)
    {
        if (brainCar(0x48) == ra) want = float(double(racer.f(0x824)) * 0.2);
        else want = fromBits(0x41411df1);   // 12.07
        const int dist = g[2] > 0 ? g[2] : -g[2];
        if (!(double(racer.f(0x824)) >= 3.0) && dist < 5 && (brainCar(0x44) == ra || brainCar(0x48) == ra || brainCar(0x4c) == ra))
        {
            nfs4AiSetBacking(w, police, 0, 0);
            want = fromBits(0xc11d5ac4);   // -9.83
        }
    }
    else
    {
        const float cap = policeSpeedCap(w, police);
        if (g[2] > 10 || double(racer.f(0x824)) > double(cap)) want = cap;
        else
        {
            if (close != 0)
            {
                want = float((double(cap) - double(racer.f(0x824))) * double(g[2]));
                want = float(double(want) * double(0.1f));
                want = float(double(racer.f(0x824)) + 5.81139 + double(want));
            }
            else want = float(double(racer.f(0x824)) * 0.95);
            if (double(want) > double(cap)) want = cap;
        }
    }
    if (w.reverseRaw != 0) police.b(0x807) ^= 0x80;
    if (police.b(0x5a9) & 2) police.b(0x807) ^= 0x80;
}

namespace {
// far from the target: no backing; beside it 0.8 x the section speed, else flat out
bool policeFlatOut(const Nfs4AiWorld& w, Nfs4Rec police)
{
    nfs4AiSetBacking(w, police, 1, 0);
    if (w.policeScratch[4] != 0) { nfs4AiPoliceCruiseSpeed(w, police, fromBits(0x3f4ccccd), 0.0f); return false; }
    police.desiredSpeed() = policeSpeedCap(w, police);
    nfs4AiSetBacking(w, police, 1, 0);
    if (w.reverseRaw != 0) police.b(0x807) ^= 0x80;
    if (police.b(0x5a9) & 2) police.b(0x807) ^= 0x80;
    return true;
}
}

void nfs4AiPoliceChaseSpeedHard(const Nfs4AiWorld& w, Nfs4Rec police)
{
    const uint32_t ra = police.u(0x5b0), recAt = police.u(0x5b4);
    if (ra == 0 || recAt == 0) { nfs4AiPoliceCruiseSpeed(w, police, fromBits(0x3f9851ec), 0.0f); return; }
    const int g2 = w.policeScratch[2];
    if (w.rec(recAt).i(0) == 2 || (g2 > 0 ? g2 : -g2) <= 0xd) { nfs4AiPoliceChaseSpeed(w, police, 1); return; }
    if (!policeFlatOut(w, police)) return;
    if (!w.night) return;
    const Nfs4Rec racer = w.rec(ra);
    if (!(racer.b(0x1f8) & 4) || racer.i(0x5f4) != 0) return;
    police.desiredSpeed() = float(double(police.desiredSpeed()) * 0.8);   // the target drives without lights
}

void nfs4AiPoliceChaseSpeedCalm(const Nfs4AiWorld& w, Nfs4Rec police)
{
    if (police.u(0x5b0) == 0) { nfs4AiPoliceCruiseSpeed(w, police, fromBits(0x3f9851ec), 0.0f); return; }
    const int g2 = w.policeScratch[2];
    if ((g2 > 0 ? g2 : -g2) <= 0xd) { nfs4AiPoliceChaseSpeed(w, police, 0); return; }
    policeFlatOut(w, police);
}

bool nfs4AiPoliceBustCheck(const Nfs4AiWorld& w, Nfs4Rec police)
{
    const uint32_t ra = police.u(0x5b0), recAt = police.u(0x5b4);
    if (ra == 0 || recAt == 0) return false;
    Nfs4Rec rec = w.rec(recAt);
    const Nfs4Rec racer = w.rec(ra);
    const bool stopped = racer.i(0x688) == 6;
    const double dist = double(nfs4Distance(&racer.f(8), &police.f(8)));
    if (rec.i(0) == 2 && stopped && dist < 16.0) return true;
    const float slowSpeed = fromBits(0x4132cfdf);   // = 11.18 m/s (25 mph), set by the police set-up
    const bool close = !(dist >= 20.0) && !(double(racer.f(0x824)) > double(slowSpeed))
                    && (police.u(0x1a4) & 0xffff) == 0 && double(police.f(0x80)) > 0.2;
    if (close)
    {
        if (police.b(0x6c4) & 0x40)
        {
            if (w.tick > police.i(0x6d4))
            {
                rec.i(0) = 2;
                rec.i(8) = w.tick + 0x140;
                return stopped;
            }
            if ((racer.b(0x1f8) & 4) && racer.b(0x450) < 0xc) police.i(0x6d4) -= 2;
            return false;
        }
        // (police, racer) does nothing
        police.i(0x6d4) = w.tick + 0xc0;
        police.b(0x6c4) |= 0x40;
        return false;
    }
    police.b(0x6c4) &= 0xbf;
    return rec.i(0) == 2 && stopped && w.tick > rec.i(8);
}

bool nfs4AiPoliceRoadblockInPlace(const Nfs4AiWorld& w, Nfs4Rec police)
{
    Nfs4Rec point = w.rec(police.u(0x774));
    const Nfs4Rec group = w.rec(point.u(8));
    int slice = group.i(4);
    if (group.i(8) > 1)
        for (int k = 0; k < group.i(8); ++k)
        {
            if (group.u(0xc + 4 * uint32_t(k)) != w.addr(police)) continue;
            const int off = (w.reverseRaw != 0 ? -1 : 1) * k * 4;
            slice = group.i(4) + off;
            if (off >= 0) { if (slice >= w.sliceCount) slice -= w.sliceCount; }
            else if (slice < 0) slice += w.sliceCount;
            break;
        }
    const uint32_t word = point.u(0);
    point.u(0) = (word & 0xffff) | (uint32_t(slice) << 16);   // +2 (16 bits)
    point.u(4) = (point.u(4) & 0xffff0000u) | 3;              // +4 (16 bits) = 3
    if (!nfs4AiPoliceInZone(w, police)) return false;
    int heading = police.i(0xd4);
    if (((police.u(0x5a8) & 0x200) ^ uint32_t(w.reverseRaw)) != 0) heading = nfs4HeadingDifference(heading, -0x200);
    int d = nfs4HeadingDifference(heading, police.i(0x208));
    if (d <= 0) d = -d;
    if (d <= 0xaf || d >= 0x10e) return false;
    const int s = police.slice();
    return 7 - sliceI(w, s, 0x44) <= police.i(0x5c4) && sliceI(w, s, 0x48) + 6 >= police.i(0x5c4);
}

void nfs4AiPoliceBusted(const Nfs4AiWorld& w, Nfs4Rec police)
{
    Nfs4Rec rec = w.rec(police.u(0x5b4));
    if (rec.u(0x64) != w.addr(police))
    {
        nfs4AiPoliceLeaveChase(w, police);
        nfs4AiPoliceStandDown(w, police);
        nfs4AiPoliceSpotClear(w, police);
        return;
    }
    if (rec.i(0x3c) != 1) { nfs4AiPoliceSpotClear(w, police); return; }
    const uint32_t ra = police.u(0x5b0);
    Nfs4Rec racer = w.rec(ra);
    rec.i(0x14) += 1;
    rec.i(0x28) = 0;
    const int top = truncInt(double(w.rec(racer.u(0x5b4)).f(0x2c)));
    rec.i(0x18) = top >= rec.i(0x18) ? top : rec.i(0x18);
    if (w.bustsToWin == ++police.i(0x2b4))
    {
        police.i(0x2bc) = rec.i(0xc) - w.raceStartTick;
        police.i(0x2ac) = 7;
    }
    ++racer.i(0x2b0);
    police.i(0x2b8) += truncInt(double(w.rec(racer.u(0x5b4)).f(0x2c)));
    if (w.ticketsToLose <= racer.i(0x2b0))
    {
        racer.i(0x2ac) = 4;   // out of the race
        policeRadio(w, police, 0xc, ra);
        racer.i(0x2bc) = rec.i(0xc) - w.raceStartTick;
    }
    else policeRadio(w, police, 0xb, ra);
    racer.i(0xa14) = 0;
    police.i(0xa14) = 0;
    racer.b(5) = 0;
    nfs4AiClearContact(racer);
    rec.i(0x38) = w.tick + 0x380;
    rec.i(0x2c) = 0;
    rec.i(0x30) = 0;
    rec.i(0x3c) = 0;
    rec.i(0) = 0;
    rec.i(0x64) = 0;
    nfs4AiPoliceStandDown(w, police);
    nfs4AiPoliceSpotClear(w, police);
}

void nfs4AiPoliceContact(const Nfs4AiWorld& w, Nfs4Rec police, Nfs4Rec racer)
{
    if (w.hostCall)
    {
        if (racer.b(0x1f8) & 4) w.hostCall(w, 0x4017d0, w.addr(police), w.addr(racer), 0, 0);
        w.hostCall(w, 0x401dc0, w.addr(racer), 0, 0, 0);
    }
    racer.u(0xa14) = w.addr(police);
    police.u(0xa14) = w.addr(racer);
}

void nfs4AiPoliceStartBust(const Nfs4AiWorld& w, Nfs4Rec police)
{
    Nfs4Rec rec = w.rec(police.u(0x5b4));
    const uint32_t ra = police.u(0x5b0);
    const Nfs4Rec racer = w.rec(ra);
    if (rec.u(0x64) == 0)
    {
        float best = 10000.0f;
        auto pick = [&](bool human) {
            for (int k = 0; k < rec.i(0x3c); ++k)
            {
                const uint32_t chaser = rec.u(0x40 + 4 * uint32_t(k));
                if (((w.rec(chaser).b(0x1f8) & 4) != 0) != human) continue;
                const float d = nfs4Distance(&w.rec(chaser).f(8), &racer.f(8));
                if (double(d) < double(best)) { best = d; rec.u(0x64) = chaser; }
            }
        };
        pick(true);   // a human police car first
        if (rec.u(0x64) == 0) pick(false);
        rec.i(8) = w.tick + 0x180;
    }
    police.b(0x6c4) |= 0x80;
    police.b(0x6c4) &= 0xef;
    policeRadio(w, police, 9, w.addr(police));
    if (rec.u(0x64) == w.addr(police))
    {
        policeRadio(w, police, 0xa, w.addr(police));
        nfs4AiPoliceContact(w, police, w.rec(ra));
        rec.i(0xc) = w.tick;
        if (w.bustViewMode == 1 && w.bustView) *w.bustView = 1;
    }
    else if (police.b(0x1f8) & 4) nfs4AiPoliceRelease(w, police);
}

void nfs4AiPoliceReset(const Nfs4AiWorld& w, Nfs4Rec police)
{
    Nfs4Rec point = w.rec(police.u(0x774));
    police.b(0x6c4) &= 0xef;
    police.i(0x6ec) = 0;
    nfs4AiPoliceSpotClear(w, police);
    const int kind = point.b(0);
    if ((kind == 6 || kind == 7 || kind == 8) && police.u(0x5b4) != 0 && !(police.b(0x6c4) & 0x80)) nfs4AiPoliceGiveUp(w, police);
    if (police.u(0x5b0) != 0 && police.u(0x5b4) == 0) police.u(0x5b0) = 0;
    int32_t& state = police.i(0x6bc);
    auto goHome = [&] { state = 9; nfs4AiPoliceTurnHome(w, police, false); };
    switch (kind)
    {
    case 0:
        if (!nfs4AiPoliceInZone(w, police)) { state = 1; nfs4AiPoliceTurnHome(w, police, false); }
        else state = 4;
        return;
    case 1: state = 2; return;
    case 3:
        if (!nfs4AiPoliceInZone(w, police))
        {
            nfs4AiPoliceTurnHome(w, police, false);
            state = 9;
            police.b(0x6c4) |= 0x10;
            police.i(0x6ec) = 1;
        }
        policeRadio(w, police, 1, w.addr(police));
        return;
    case 4:
        policeRadio(w, police, 1, w.addr(police));
        police.i(0x6ec) = 1;
        if (nfs4AiPoliceInZone(w, police)) { police.b(0x6c4) &= 0xef; state = 0xa; }
        else { police.b(0x6c4) |= 0x10; goHome(); }
        return;
    case 5:
        if (policeRadio(w, police, 1, w.addr(police)) != 0) police.i(0x6ec) = 1;
        if (nfs4AiPoliceInZone(w, police)) state = 4;
        else goHome();
        return;
    case 6:
        police.i(0x6e0) = double(police.f(0x57c)) > 0.4 ? 0 : w.tick + 0x180;
        state = 0xb;
        return;
    case 7:
    {
        if (police.b(0x6c4) & 0x80) return;
        const uint32_t ra = point.u(0x10);
        police.u(0x5b0) = ra;
        const Nfs4Rec racer = w.rec(ra);
        const bool back = ((((racer.b(0x5a9) & 2) == 0) ? 1 : 0) ^ w.reverseRaw) != 0;
        int slice = racer.slice() + (back ? -0x30 : 0x30);
        if (!back) { if (slice >= w.sliceCount) slice -= w.sliceCount; }
        else if (slice < 0) slice += w.sliceCount;
        point.u(0) = (point.u(0) & 0xffff) | (uint32_t(slice) << 16);
        point.u(4) = (point.u(4) & 0xffff0000u) | 0x41;
        if (nfs4AiPoliceInZone(w, police)) state = 7;
        else goHome();
        return;
    }
    default:   // 2 and above 7
        state = 1;
        if ((police.u(0x5a8) & 0x200) != uint32_t(point.b(6))) nfs4AiPoliceEnterTurn(police);
        return;
    }
}

namespace {
void policeChooseLane(const Nfs4AiWorld& w, Nfs4Rec car) { nfs4AiPickLane(w, car); nfs4AiLaneTarget(w, car); }

// state 9 with an escort point (kind 7): the point 48 slices ahead of the escorted car, like
void policeEscortPoint(const Nfs4AiWorld& w, Nfs4Rec police)
{
    Nfs4Rec point = w.rec(police.u(0x774));
    const Nfs4Rec racer = w.rec(police.u(0x5b0));
    const bool back = ((((racer.b(0x5a9) & 2) == 0) ? 1 : 0) ^ w.reverseRaw) != 0;
    int slice = racer.slice() + (back ? -0x30 : 0x30);
    if (!back) { if (slice >= w.sliceCount) slice -= w.sliceCount; }
    else if (slice < 0) slice += w.sliceCount;
    point.u(0) = (point.u(0) & 0xffff) | (uint32_t(slice) << 16);
    point.u(4) = (point.u(4) & 0xffff0000u) | 0x41;
}
}

bool nfs4AiPoliceTask(const Nfs4AiWorld& w, Nfs4Rec car)
{
    const int gate = nfs4AiBrainGate(w, car);
    if (gate < 0) return false;
    if (gate == 0) return true;
    std::memset(w.policeScratch, 0, 20);
    car.b(0x5a9) &= 0xf3;
    nfs4AiTurnedAround(car, w.reverse);
    nfs4AiPoliceRacerNear(w, car);
    car.b(0x6c5) &= 0xfb;
    nfs4AiPoliceSpotCheck(w, car);
    if (nfs4AiPoliceFirstCall(w, car)) nfs4AiPoliceReset(w, car);
    int32_t& state = car.i(0x6bc);
    const uint32_t me = w.addr(car);
    const float cruise = fromBits(0x3f9851ec);   // 1.19
    switch (uint32_t(state))
    {
    default:   // 0 and unknown
        state = 1;
        car.i(0x6c0) = 1;
        [[fallthrough]];
    case 1:   // patrol
        nfs4AiPoliceCruiseSpeed(w, car, cruise, 0.0f);
        nfs4AiPrepareBrainScratch(w, car);
        nfs4AiTrafficFollow(w, car);
        nfs4AiCollectLaneVotes(w, car);
        policeChooseLane(w, car);
        if (nfs4AiPoliceFindTarget(w, car)) state = 6;
        if (nfs4AiPoliceHomeReached(w, car)) state = 4;
        return true;
    case 2:   // patrol in its zone
        nfs4AiPoliceCruiseSpeed(w, car, cruise, 0.0f);
        nfs4AiPrepareBrainScratch(w, car);
        nfs4AiTrafficFollow(w, car);
        nfs4AiCollectLaneVotes(w, car);
        policeChooseLane(w, car);
        if (nfs4AiPoliceFindTarget(w, car)) state = 6;
        if (nfs4AiPoliceInZone(w, car)) { car.b(0x6c4) &= 0xdf; return true; }
        if (car.b(0x6c4) & 0x20) return true;
        nfs4AiPoliceTurnHome(w, car, false);
        car.b(0x6c4) |= 0x20;
        return true;
    case 3:   // turning
        nfs4AiPrepareBrainScratch(w, car);
        nfs4AiPoliceCruiseSpeed(w, car, 0.0f, fromBits(0x418f0cb3));   // 17.88
        nfs4AiWreckVotes(w, car);
        nfs4AiHazardVotes(w, car);
        nfs4AiClosingSpeedVotes(w, car);
        nfs4AiCloseAheadVotes(w);
        policeChooseLane(w, car);
        if (nfs4AiPoliceFindTarget(w, car)) state = 6;
        else if (!(double(car.f(0x824)) > 17.8812))
        {
            if (!nfs4AiSliceCanTurn(w, car.slice())) { nfs4AiPoliceRadioStatus(w, car); return true; }
            nfs4AiPoliceTurn(car);
            state = car.i(0x6c0);
        }
        nfs4AiPoliceRadioStatus(w, car);
        return true;
    case 4:   // to the side of the road
        nfs4AiPrepareBrainScratch(w, car);
        nfs4AiPoliceCruiseSpeed(w, car, 0.0f, 6.5f);
        nfs4AiPoliceCentreVotes(w, car);
        nfs4AiWreckVotes(w, car);
        nfs4AiHazardVotes(w, car);
        nfs4AiClosingSpeedVotes(w, car);
        nfs4AiCloseAheadVotes(w);
        policeChooseLane(w, car);
        if (nfs4AiPoliceLaneOffRoad(w, car)) state = 5;
        else if (nfs4AiPoliceFindTarget(w, car)) state = 6;
        nfs4AiPoliceRadioStatus(w, car);
        return true;
    case 5:   // waiting at the side
        nfs4AiPrepareBrainScratch(w, car);
        car.desiredSpeed() = 0.0f;
        nfs4AiRestartStopped(w, car);
        if (w.rec(car.u(0x774)).b(0) == 5) nfs4AiPoliceTakeSpot(w, car);
        if (nfs4AiPoliceFindTarget(w, car)) { state = 6; return true; }
        if (!nfs4AiPoliceLaneOffRoad(w, car)) state = 4;
        return true;
    case 6:   // chase
        nfs4AiPrepareBrainScratch(w, car);
        nfs4AiPoliceTargetGeometry(w, car);
        if (nfs4AiPoliceBustCheck(w, car))
        {
            state = 8;
            nfs4AiPoliceStartBust(w, car);
        }
        else if (nfs4AiPoliceDropChase(w, car))
        {
            nfs4AiPoliceGiveUp(w, car);
            state = 1;
        }
        else
        {
            nfs4AiPoliceTurnToTarget(w, car);
            nfs4AiPoliceChaseSpeedHard(w, car);
            nfs4AiNoteExcessSpeed(w, w.rec(car.u(0x5b0)));
            nfs4AiCollectLaneVotes(w, car);
            nfs4AiPoliceChaseLaneVotes(w, car);
            policeChooseLane(w, car);
            nfs4AiPoliceLongChaseRadio(w, car);
        }
        nfs4AiPoliceRadioStatus(w, car);
        return true;
    case 7:   // escort / backup
        nfs4AiPrepareBrainScratch(w, car);
        nfs4AiPoliceTargetGeometry(w, car);
        nfs4AiPoliceTurnToTarget(w, car);
        nfs4AiPoliceChaseSpeedCalm(w, car);
        nfs4AiCollectLaneVotes(w, car);
        policeChooseLane(w, car);
        nfs4AiPoliceBackupUpdate(w, car, 0);
        nfs4AiPoliceRadioStatus(w, car);
        return true;
    case 8:   // busting
        car.desiredSpeed() = 0.0f;
        nfs4AiRestartStopped(w, car);
        if ((car.u(0x1a4) & 0xffff) == 0 && car.i(0x80) > 0x3f666666) car.b(5) = 1;
        if (car.u(0x5b4) != 0 && w.tick > w.rec(car.u(0x5b4)).i(8)) nfs4AiPoliceBusted(w, car);
        if (car.u(0x5b0) != 0) return true;
        policeRadio(w, car, 0xd, me);
        state = 1;
        car.b(5) = 0;
        return true;
    case 9:   // going home
    {
        nfs4AiPoliceCruiseSpeed(w, car, 2.0f, 0.0f);
        nfs4AiPrepareBrainScratch(w, car);
        nfs4AiTrafficFollow(w, car);
        nfs4AiCollectLaneVotes(w, car);
        policeChooseLane(w, car);
        const int kind = w.rec(car.u(0x774)).b(0);
        if (kind == 7 && car.u(0x5b0) != 0)
        {
            policeEscortPoint(w, car);
            nfs4AiPoliceBackupUpdate(w, car, 1);
        }
        else if (nfs4AiPoliceFindTarget(w, car)) { state = 6; return true; }
        if (nfs4AiPoliceInZone(w, car))
        {
            car.b(0x6c4) &= 0xef;
            car.i(0x6ec) = 1;
            const int k = w.rec(car.u(0x774)).b(0);
            state = k == 4 ? 0xa : k == 5 ? 4 : k == 7 ? 7 : 1;
            policeRadio(w, car, 8, me);
        }
        else
        {
            nfs4AiPoliceTurnHome(w, car, false);
            if (w.rec(car.u(0x774)).b(0) == 3)
            {
                if (nfs4AiPoliceNarrowAhead(w, car)) policeRadio(w, car, 0x1c, me);
                else if (nfs4AiPoliceAheadOfTarget(w, car)) policeRadio(w, car, 0x1b, me);
            }
        }
        nfs4AiPoliceRadioStatus(w, car);
        return true;
    }
    case 0xa:   // roadblock
        car.b(0x6c5) |= 4;
        if (nfs4AiPoliceRoadblockInPlace(w, car))
        {
            car.desiredSpeed() = 0.0f;
            nfs4AiRestartStopped(w, car);
            nfs4AiRestartStopped(w, car);
            policeRadio(w, car, 0x13, me);
        }
        else
        {
            nfs4AiPoliceCruiseSpeed(w, car, 0.0f, 6.5f);
            nfs4AiPoliceTurnHome(w, car, true);
            nfs4AiPoliceMarkZone(w, car);
        }
        nfs4AiPrepareBrainScratch(w, car);
        policeChooseLane(w, car);
        if (nfs4AiPoliceFindTarget(w, car)) state = 6;
        nfs4AiPoliceRadioStatus(w, car);
        return true;
    case 0xb:   // wrecked: wait, then reset
        if (car.u(0x5b4) != 0) nfs4AiPoliceGiveUp(w, car);
        car.desiredSpeed() = 0.0f;
        nfs4AiRestartStopped(w, car);
        car.i(0x838) = 0;
        if (car.i(0x6e0) != 0 && w.tick > car.i(0x6e0))
        {
            if (w.hostCall) w.hostCall(w, 0x448fc0, me, 6, 0, 0);   // reset the car
            state = 5;
        }
        return true;
    }
}

namespace {
void writeOrder(Nfs4Rec point, int kind, int slice, int range, int oncoming)
{
    point.b(0) = uint8_t(kind);
    point.u(0) = (point.u(0) & 0xffff) | (uint32_t(slice) << 16);           // +2 (16 bits)
    point.u(4) = (point.u(4) & 0xffff0000u) | (uint32_t(range) & 0xffff);   // +4 (16 bits)
    point.b(6) = uint8_t(oncoming);
}
}

void nfs4AiHeliOrder(const Nfs4AiWorld& w, int heli, int kind, uint32_t target, int slice, int range, int oncoming)
{
    const uint32_t obj = w.helis[heli];
    Nfs4Rec order = w.rec(w.rec(obj).u(0x298));
    writeOrder(order, kind, slice, range, oncoming);
    order.u(8) = target;
    order.b(1) = 0;
}

void nfs4AiPoliceOrder(const Nfs4AiWorld& w, Nfs4Rec police, int kind, uint32_t a8, uint32_t ac, uint32_t a10, int slice, int range, int oncoming)
{
    Nfs4Rec point = w.rec(police.u(0x774));
    point.u(8) = a8;
    point.u(0xc) = ac;
    point.u(0x10) = a10;
    writeOrder(point, kind, slice, range, oncoming);
    point.b(1) = 0;
}

void nfs4AiPoliceOrderRestart(Nfs4Rec police, const Nfs4AiWorld& w) { w.rec(police.u(0x774)).b(1) = 0; }

void nfs4AiPursuitStartFirst(const Nfs4AiWorld& w)
{
    const uint32_t ra = w.racerCars[0];
    Nfs4Rec rec = w.rec(w.rec(ra).u(0x5b4));
    if (rec.i(0) == 0)
    {
        rec.i(0) = 1;
        rec.i(4) = w.tick;
        rec.i(8) = 0xffffff;
        rec.i(0x3c) = 0;
        rec.i(0x64) = 0;
        rec.i(0x60) = 0;
        rec.u(0x10) = ra;
    }
    ++rec.i(0x24);
    rec.i(0x28) = 0;
    rec.i(0x14) = 0;
    if (w.hostCall) w.hostCall(w, 0x414710, rec.u(0x10), 0, 0, 0);   // speech
    if (w.heliCount != 0 && w.pursuedCount != 0)
    {
        if (w.hostCall) w.hostCall(w, 0x4153d0, rec.u(0x10), 0, 0, 0);   // speech
        nfs4AiHeliOrder(w, 0, 4, w.addr(rec), 0, 0, 0);
    }
}

void nfs4AiPoliceOrderHome(const Nfs4AiWorld& w, Nfs4Rec police)
{
    const Nfs4Rec home{const_cast<uint8_t*>(w.policeData) + 0xa0 + 20 * police.u(0x6c8)};   // the home points follow the 8 spawn points
    nfs4AiPoliceOrder(w, police, home.b(0), 0, 0, 0, int(home.u(0) >> 16), int(home.u(4) & 0xffff), home.b(6));
}

void nfs4AiRoadblockTimers(const Nfs4AiWorld& w, Nfs4Rec block)
{
    for (uint32_t k = 0; k < 3; ++k)
        block.i(0x30 + 0x9c * k) = w.tick + 0x140 + int(nfs4AiRandomScaled(w, 30)) * 64;
    block.i(0) = 2;
}

void nfs4AiHeliRetarget(const Nfs4AiWorld& w, Nfs4Rec heli)
{
    int best = 0;
    uint32_t bestRec = 0;
    for (int k = 0; k < w.racers; ++k)
    {
        const Nfs4Rec racer = w.rec(w.racerCars[k]);
        if (racer.u(0x5b4) == 0) continue;
        const Nfs4Rec rec = w.rec(racer.u(0x5b4));
        int d = nfs4AiSliceDelta(w, heli.slice(), w.rec(rec.u(0x10)).slice());
        if (d <= 0) d = -d;
        int score = 2000 - d;
        if (racer.b(0x1f8) & 4) score += 200;
        if (rec.i(0) == 1) score += 1000;
        for (int c = 0; c < rec.i(0x3c); ++c)
            if (w.rec(rec.u(0x40 + 4 * uint32_t(c))).b(0x1f8) & 4) score += 200;
        if (score > best) { best = score; bestRec = racer.u(0x5b4); }
    }
    const int idx = heli.i(0x1e8);
    if (best > 0)
    {
        if (heli.i(0x330) != 0 && w.hostCall) w.hostCall(w, 0x4153d0, w.rec(bestRec).u(0x10), 0, 0, 0);
        nfs4AiHeliOrder(w, idx, 5, bestRec, 0, 100, 0);
    }
    else nfs4AiHeliOrder(w, idx, 3, 0, 0, 0, 0);
    nfs4AiHeliOrder(w, idx, 3, 0, 0, 0, 0);   // the original always ends with this order
}

void nfs4AiHeliKeepOn(const Nfs4AiWorld& w, Nfs4Rec racer)
{
    for (int k = 0; k < w.heliCount; ++k)
    {
        const uint32_t obj = w.helis[k];
        const Nfs4Rec order = w.rec(w.rec(obj).u(0x298));
        if (order.u(8) != racer.u(0x5b4) || order.b(0) != 5) continue;
        if (w.rec(obj).i(0x288) == 3) nfs4AiHeliOrder(w, k, 5, racer.u(0x5b4), 0, 100, 0);
    }
}

void nfs4AiHeliChase(const Nfs4AiWorld& w, Nfs4Rec pursuit)
{
    const uint32_t obj = w.helis[0];
    if (w.heliCount <= 0 || w.rec(obj).u(0x298) == 0 || w.rec(w.rec(obj).u(0x298)).b(0) == 5) return;
    if (w.rec(obj).i(0x330) != 0 && w.hostCall) w.hostCall(w, 0x4153d0, pursuit.u(0x10), 0, 0, 0);
    nfs4AiHeliOrder(w, 0, 5, w.addr(pursuit), 0, 100, 0);
}

void nfs4AiPursuitEnded(const Nfs4AiWorld& w, Nfs4Rec racer)
{
    const uint32_t recAt = racer.u(0x5b4);
    if (recAt == 0) return;
    for (int k = 0; k < w.policeCount; ++k)
    {
        Nfs4Rec police = w.rec(w.policeCars[k]);
        const Nfs4Rec point = w.rec(police.u(0x774));
        if (point.u(0xc) != recAt) continue;
        const int kind = point.b(0);
        if (kind == 3 || kind == 5) nfs4AiPoliceOrderHome(w, police);
        else if (kind == 4)
        {
            if (point.u(8) != 0) nfs4AiRoadblockTimers(w, w.rec(point.u(8)));
            nfs4AiPoliceOrderHome(w, police);
        }
        else if (kind == 7) nfs4AiPoliceOrderRestart(police, w);
    }
    for (int k = 0; k < w.heliCount; ++k)
    {
        const uint32_t obj = w.helis[k];
        const Nfs4Rec order = w.rec(w.rec(obj).u(0x298));
        if (order.u(8) == recAt && order.b(0) == 5) nfs4AiHeliRetarget(w, w.rec(obj));
    }
}

void nfs4AiPoliceHomeIfKind3(const Nfs4AiWorld& w, Nfs4Rec police)
{
    if (w.rec(police.u(0x774)).b(0) == 3) nfs4AiPoliceOrderHome(w, police);
}

uint32_t nfs4AiRoadblockSlot(const Nfs4AiWorld& w)
{
    const uint32_t base = w.roadblocks, size = 0x210;
    for (uint32_t k = 0; k < 4; ++k)
    {
        Nfs4Rec slot = w.rec(base + size * k);
        if (slot.i(0) != 0) continue;
        slot.i(8) = 0;
        slot.i(0) = 1;
        return base + size * k;
    }
    for (uint32_t k = 0; k < 4; ++k)
    {
        Nfs4Rec slot = w.rec(base + size * k);
        if (slot.i(0) != 2) continue;
        for (int i = 0; i < slot.i(0x200); ++i) w.rec(slot.u(0x204 + 4 * uint32_t(i))).b(4) = 0;
        slot.i(0x200) = 0;
        slot.i(8) = 0;
        slot.i(0) = 1;
        return base + size * k;
    }
    return 0;
}

uint32_t nfs4AiDispatchPickPolice(const Nfs4AiWorld& w, Nfs4Rec pursuit, uint32_t place)
{
    if (pursuit.r == w.mem) return 0;
    int best = 0;
    uint32_t bestCar = 0;
    for (int k = 0; k < w.policeCount; ++k)
    {
        const uint32_t pa = w.policeCars[k];
        const Nfs4Rec police = w.rec(pa);
        int score = 0;
        const int kind = w.rec(police.u(0x774)).b(0);
        const bool free = kind == 0 || kind == 1 || kind == 2;
        if (police.u(0x5b4) == 0 && free && !(police.b(0x1f8) & 4))
        {
            int d;
            if (place != 0) d = nfs4AiSliceDelta(w, w.rec(place).i(4), police.slice());
            else
            {
                d = nfs4AiSliceDelta(w, nfs4AiLookaheadSlice(w, w.rec(pursuit.u(0x10)), 8.0f, 0, 0x3c), police.slice());
                if (d < 0) score += 200;
            }
            if (d <= 0) d = -d;
            if (d >= 1000) d = 1000;
            score += 1000 - d;
            if (police.b(0x6c5) & 1) score += 40;
        }
        if (score > best) { best = score; bestCar = pa; }
    }
    return bestCar;
}

void nfs4AiDispatchIntercept(const Nfs4AiWorld& w, Nfs4Rec police, Nfs4Rec pursuit)
{
    if (police.r == w.mem || pursuit.r == w.mem || pursuit.u(0x10) == 0) return;
    const Nfs4Rec racer = w.rec(pursuit.u(0x10));
    const int d = nfs4AiSliceDelta(w, police.slice(), racer.slice());
    const int half = (d - (d >> 31)) >> 1;
    const bool ahead = ((((racer.b(0x5a9) & 2) == 0) ? 1 : 0) ^ w.reverseRaw) != 0;
    const int off = ahead ? half : -half;
    int slice = racer.slice() + off;
    if (off >= 0) { if (slice >= w.sliceCount) slice -= w.sliceCount; }
    else if (slice < 0) slice += w.sliceCount;
    nfs4AiPoliceOrder(w, police, 3, 0, w.addr(pursuit), 0, slice, 0x14, 0);
}

namespace {
void roadblockAdd(const Nfs4AiWorld& w, Nfs4Rec slot, uint32_t police)
{
    slot.u(0xc + 4 * slot.u(8)) = police;
    ++slot.i(8);
    (void)w;
}
int roadblockSlice(const Nfs4AiWorld& w, int base, int step)
{   // base + step, wrapped
    int s = base + step;
    if (step >= 0) { if (s >= w.sliceCount) s -= w.sliceCount; }
    else if (s < 0) s += w.sliceCount;
    return s;
}
void roadblockPlaceObjects(const Nfs4AiWorld& w, uint32_t slotAt)
{   // three flares 3, 5, 7 slices before the roadblock and three barriers 1, 2, 3 slices before it, across the right half
    if (!w.propPool) { if (w.hostCall) w.hostCall(w, 0x408730, slotAt, 0, 0, 0); return; }
    Nfs4Rec slot = w.rec(slotAt);
    const int dir = w.reverseRaw ? 1 : -1;
    for (int i = 0; i < 3; ++i)
    {   // a flare at the slice centre + right * (0.1, 0.5, 0.9) * lanes right * lane width, 0.2 up
        const int s = roadblockSlice(w, slot.i(4), dir * (2 * i + 3));
        const float across = float(double(float(double(i) * 0.8 * 0.5 + 0.1)) * double(sliceI(w, s, 0x48)) * double(sliceF(w, s, 0x3c)));
        Nfs4Rec flare = w.rec(slotAt + 0x2c + 0x9c * uint32_t(i));
        flare.i(0) = 0;
        flare.i(4) = w.tick + 100000;
        for (int k = 0; k < 9; ++k) flare.f(8 + 4 * uint32_t(k)) = (k % 4 == 0) ? 1.f : 0.f;
        for (int k = 0; k < 3; ++k) flare.f(0x2c + 4 * uint32_t(k)) = sliceF(w, s, 4 * uint32_t(k)) + sliceF(w, s, 0x24 + 4 * uint32_t(k)) * across;
        flare.f(0x30) += 0.2f;
    }
    slot.i(0x200) = 0;
    for (int i = 0; i < 3; ++i)
    {   // the first barrier not in use: in use, onto the slice at (0.2, 0.5, 0.8) * lanes right * lane width
        uint32_t obj = 0;
        for (int k = 0; k < w.propPoolCount; ++k) if (w.rec(w.propPool[k]).b(4) == 0) { obj = w.propPool[k]; break; }
        slot.u(0x204 + 4 * uint32_t(i)) = obj;
        if (obj == 0) continue;
        const int s = roadblockSlice(w, slot.i(4), dir * (i + 1));
        Nfs4Rec b = w.rec(obj);
        b.b(4) = 1;
        b.i(8) = s;
        b.f(0xc) = float(double(float(double(i) * 0.6 * 0.5 + 0.2)) * double(sliceI(w, s, 0x48)) * double(sliceF(w, s, 0x3c)));
        b.i(0x10) = w.reverseRaw;
        ++slot.i(0x200);
    }
}
}

bool nfs4AiDispatchRoadblockHere(const Nfs4AiWorld& w, Nfs4Rec police)
{
    const uint32_t slotAt = nfs4AiRoadblockSlot(w);
    if (slotAt == 0) { nfs4AiPoliceOrderHome(w, police); return false; }
    Nfs4Rec slot = w.rec(slotAt);
    slot.i(4) = police.slice();
    roadblockAdd(w, slot, w.addr(police));
    nfs4AiPoliceOrder(w, police, 4, slotAt, 0, 0, slot.i(4), 9, 0);
    roadblockPlaceObjects(w, slotAt);
    return true;
}

bool nfs4AiDispatchRoadblockAhead(const Nfs4AiWorld& w, Nfs4Rec police)
{
    if (nfs4AiRandomScaled(w, w.bustViewMode == 1 ? 4 : 2) != 0) return false;
    const uint32_t slotAt = nfs4AiRoadblockSlot(w);
    if (slotAt == 0) return false;
    Nfs4Rec slot = w.rec(slotAt);
    const bool ahead = ((((police.b(0x5a9) & 2) == 0) ? 1 : 0) ^ w.reverseRaw) != 0;
    int slice = police.slice() + (ahead ? 3 : -3);
    if (ahead) { if (slice >= w.sliceCount) slice -= w.sliceCount; }
    else if (slice < 0) slice += w.sliceCount;
    slot.i(4) = slice;
    roadblockAdd(w, slot, w.addr(police));
    const uint32_t pursuit = w.rec(police.u(0x774)).u(0xc);
    nfs4AiPoliceOrder(w, police, 4, slotAt, pursuit, 0, slot.i(4), 2, 0);
    const uint32_t second = nfs4AiDispatchPickPolice(w, w.rec(pursuit), slotAt);
    if (second != 0)
    {
        nfs4AiPoliceOrder(w, w.rec(second), 4, slotAt, pursuit, 0, slot.i(4), 2, 0);
        roadblockAdd(w, slot, second);
    }
    roadblockPlaceObjects(w, slotAt);
    return true;
}

namespace {
void speech(const Nfs4AiWorld& w, uint32_t address, uint32_t eax, uint32_t edx = 0)
{
    if (w.hostCall) w.hostCall(w, address, eax, edx, 0, 0);
}
int sliceStep(const Nfs4AiWorld& w, Nfs4Rec car, int step)
{   // step slices along the car's way (5a9 bit 2 xor reverse), wrapped
    const bool ahead = ((((car.b(0x5a9) & 2) == 0) ? 1 : 0) ^ w.reverseRaw) != 0;
    int slice = car.slice() + (ahead ? step : -step);
    if (ahead) { if (slice >= w.sliceCount) slice -= w.sliceCount; }
    else if (slice < 0) slice += w.sliceCount;
    return slice;
}
}

uint32_t nfs4AiPoliceRadio(const Nfs4AiWorld& w, Nfs4Rec car, int event, Nfs4Rec about)
{
    const uint32_t* bit = w.radioEventBits;
    if (about.u(0x5ac) & bit[event]) return 0;
    about.u(0x5ac) |= bit[event];
    const uint32_t ca = w.addr(car), aa = w.addr(about);
    auto clear = [&](Nfs4Rec r, int e) { r.u(0x5ac) &= ~bit[e]; };
    switch (event)
    {
    case 0:
        speech(w, 0x4158d0, ca);
        nfs4AiPoliceOrder(w, about, 6, 0, 0, 0, about.slice(), 6, 1);
        break;
    case 1: speech(w, 0x4151f0, ca); break;
    case 3:
        speech(w, 0x415070, ca, aa);
        nfs4AiHeliKeepOn(w, about);
        clear(about, event);
        break;
    case 8: clear(about, event); break;
    case 4: speech(w, 0x414760, ca); clear(about, 0x18); break;
    case 5: case 6:
        speech(w, event == 5 ? 0x414d80 : 0x414b30, ca);
        clear(about, 0x18);
        nfs4AiHeliKeepOn(w, about);
        break;
    case 7:
    {
        if (car.b(0x6c4) & 0x10) speech(w, 0x414c70, ca);
        nfs4AiPoliceHomeIfKind3(w, car);
        nfs4AiPoliceOrderRestart(car, w);
        const Nfs4Rec r = w.rec(car.u(0x5b0));
        if ((r.b(0x1f8) & 1) && r.i(0x2ac) == 3) nfs4AiPursuitEnded(w, car);
        car.u(0x5ac) = 0;
        break;
    }
    case 9: speech(w, 0x415390, ca); car.u(0x5ac) = 0; break;
    case 0xa:
        speech(w, 0x4153b0, ca);
        car.u(0x5ac) = 0;
        if (!(car.b(0x1f8) & 4) && w.bustViewMode == 1 && w.humanSlots != 0)
            nfs4AiPoliceOrder(w, w.rec(w.humanSlotCars[0]), 8, 0, 0, ca, 0, 0, 0);
        break;
    case 0xb: case 0xc:
        speech(w, 0x414f00, ca);
        nfs4AiPursuitEnded(w, car);
        about.u(0x5ac) = 0;
        break;
    case 0xd:
        nfs4AiPoliceHomeIfKind3(w, car);
        nfs4AiPoliceOrderRestart(car, w);
        car.u(0x5ac) = 0;
        break;
    case 0xe: speech(w, 0x415b30, ca); break;
    case 0xf: speech(w, 0x415280, ca); break;
    case 0x10:
    {
        const int lane = *reinterpret_cast<const int32_t*>(w.wrecks + 0x50 * car.u(0x6c8) + 0x38);
        int side = lane < 6 ? 0 : lane > 7 ? 2 : 1;
        if (w.reverseRaw != 0) side = 2 - side;
        speech(w, 0x4156d0, ca, uint32_t(side));
        clear(about, 0x11);
        clear(car, 0x12);
        break;
    }
    case 0x11:
        speech(w, 0x415bb0, ca);
        nfs4AiPoliceOrderHome(w, car);
        clear(car, 0x10);
        break;
    case 0x12: case 0x14:
        if (event == 0x14) speech(w, 0x415c10, ca);
        nfs4AiPoliceOrderHome(w, car);
        car.u(0x5ac) = 0;
        break;
    case 0x13: speech(w, 0x4157e0, ca); break;
    case 0x15: nfs4AiPoliceOrderHome(w, about); clear(about, event); break;
    case 0x16:
        nfs4AiPoliceOrder(w, car, 5, 0, w.rec(about.u(0x774)).u(0xc), 0, car.slice(), 4, 0);
        clear(about, event);
        break;
    case 0x17:
        if (w.bustViewMode == 1) nfs4AiPursuitStartFirst(w);
        clear(about, event);
        break;
    case 0x18:
    {
        speech(w, 0x414fa0, ca);
        nfs4AiHeliChase(w, w.rec(car.u(0x5b4)));
        uint32_t picked;
        do
        {
            picked = nfs4AiDispatchPickPolice(w, w.rec(car.u(0x5b4)), 0);
            nfs4AiDispatchIntercept(w, w.rec(picked), w.rec(car.u(0x5b4)));
        } while (w.bustViewMode == 1 && picked != 0);
        clear(about, 0x1b);
        clear(about, 0x1c);
        break;
    }
    case 0x19:
        nfs4AiPoliceOrder(w, about, 7, 0, 0, ca, 0, 0, 0);
        speech(w, 0x415970, ca, aa);
        clear(about, event);
        break;
    case 0x1a:
        nfs4AiDispatchIntercept(w, car, w.rec(about.u(0x5b4)));
        clear(about, event);
        break;
    case 0x1b:
        if (nfs4AiRandomScaled(w, w.bustViewMode == 1 ? 6 : 3) == 0)
        {
            speech(w, 0x4155f0, 1, ca);
            nfs4AiPoliceOrder(w, car, 5, 0, w.rec(car.u(0x774)).u(0xc), 0, sliceStep(w, car, 10), 4, 0);
        }
        else speech(w, 0x4155f0, 0, ca);
        clear(car, 0x10);
        break;
    case 0x1c:
        if (car.u(0x774) != 0 && w.rec(car.u(0x774)).b(0) == 3)
            speech(w, 0x4154e0, nfs4AiDispatchRoadblockAhead(w, car) ? 1 : 0, ca);
        else if (car.u(0x774) != 0 && w.rec(car.u(0x774)).b(0) == 7)
            speech(w, 0x4154e0, nfs4AiDispatchRoadblockHere(w, car) ? 1 : 0, ca);
        clear(car, 0x13);
        break;
    case 0x1d:
        if (car.b(0x6c5) & 8) nfs4AiPoliceOrder(w, car, 5, 0, w.rec(about.u(0x774)).u(0xc), 0, car.slice(), 4, 0);
        else nfs4AiPoliceOrder(w, car, 2, 0, 0, 0, car.slice(), 10, int(car.u(0x5a8) & 0x200));
        break;
    default:   // 2 and out of range
        speech(w, 0x415360, ca, aa);
        break;
    }
    return 1;
}

void nfs4AiPolicePlace(const Nfs4AiWorld& w, Nfs4Rec police)
{
    int idx = police.i(0x6c8);
    Nfs4Rec home{const_cast<uint8_t*>(w.policeData) + 0xa0 + 20 * uint32_t(idx)};
    const Nfs4Rec point = w.rec(police.u(0x774));
    const int seg = w.sliceCount / (w.policeCount + 1);
    const int width = 2 * seg / 3;
    const uint32_t prod = *w.randomState * *w.randomMultiplier;
    const uint32_t x = (prod & 0xffff00) >> 8;
    const uint32_t halfSeg = uint32_t(seg / 2);
    if (w.bustViewMode == 1)
    {
        *w.randomLast = prod;
        *w.randomState = prod & 0xffff;
        int slice = idx * seg + int((halfSeg * x) >> 16);
        int from = w.brainI(0x14c) - width / 2;   // around the start
        if (from < 0) from = 0;
        if (nfs4AiSliceBetween(w, slice, from, width))
            slice = w.policeCount * seg + int((halfSeg * uint32_t(nfs4AiRandomScaled(w, 0x10000))) >> 16);
        if (idx == 0) nfs4AiPoliceOrder(w, police, 2, 0, 0, 0, slice, seg, 1);
        else nfs4AiPoliceOrder(w, police, 1, 0, 0, 0, slice, seg, idx & 1);
    }
    else
    {
        ++idx;
        const int slice = idx * seg + int((halfSeg * x) >> 16);
        const uint32_t prod2 = (prod & 0xffff) * *w.randomMultiplier;   // the first draw's state is never stored
        *w.randomState = prod2 & 0xffff;
        *w.randomLast = prod2;
        const uint32_t r5 = (((prod2 & 0xffff00) >> 8) * 5) >> 16;
        nfs4AiPoliceOrder(w, police, r5 == 0 ? 0 : 1, 0, 0, 0, slice, seg, idx & 1);
    }
    home.b(0) = point.b(0);
    home.w(2) = point.w(2);
    home.w(4) = point.w(4);
    home.b(6) = point.b(6);
}

void nfs4AiPoliceSetUp(const Nfs4AiWorld& w)
{
    uint8_t* data = const_cast<uint8_t*>(w.policeData);
    std::memset(w.policeScratch, 0, 0x14);
    std::memset(data + 0x160, 0, 0x680);
    std::memset(data, 0, 0xa0);
    std::memset(data + 0xa0, 0, 0xa0);
    std::memset(data + 0x140, 0, 0x20);
    const int next = w.bustViewMode == 1 ? 0 : w.tick + 0x280;
    for (int k = 0; k < w.racers; ++k)
    {
        Nfs4Rec rec{data + 0x160 + 0x68 * uint32_t(k)};
        Nfs4Rec racer = w.rec(w.racerCars[k]);
        racer.u(0x5b4) = w.addr(rec);
        rec.u(0x10) = w.racerCars[k];
        rec.i(0x38) = next;
    }
    for (int k = 0; k < w.policeCount; ++k)
    {
        Nfs4Rec police = w.rec(w.policeCars[k]);
        police.u(0x774) = w.addr(Nfs4Rec{data + 20 * uint32_t(k)});
        police.i(0x6c8) = k;
        const int model = w.rec(police.u(0x218)).i(0x14);
        if (model < 500 && model != w.policeModel16) police.b(0x6c5) |= 1;
    }
    const uint32_t slow = 0x4132cfdf;   // 11.18 m/s (25 mph)
    std::memcpy(data + 0x7e0, &slow, 4);
}

void nfs4AiCarEventInit(const Nfs4AiWorld& w)
{
    const uint32_t first = w.addr(Nfs4Rec{reinterpret_cast<uint8_t*>(w.carEventFree)}) - 0x180;   // 32 nodes of 12 bytes before the head
    for (uint32_t k = 0; k < 0x20; ++k)
    {
        Nfs4Rec node = w.rec(first + 12 * k);
        node.u(0) = 0;
        node.u(4) = 0;
        node.u(8) = k < 0x1f ? first + 12 * (k + 1) : 0;
    }
    *w.carEventFree = first;
}

void nfs4AiDispatchInit(const Nfs4AiWorld& w)
{
    uint32_t* bits = const_cast<uint32_t*>(w.radioEventBits);
    for (uint32_t i = 0; i < 0x1e; ++i) bits[i] = 1u << i;
    for (uint32_t i = 0; i < 0xb; ++i) bits[0x1e + i] = 1u << i;
    for (uint32_t i = 0; i < 0x13; ++i) bits[0x29 + i] = 1u << i;
    std::memset(w.mem + w.roadblocks, 0, 0x840);
    for (int k = 0; k < w.policeCount; ++k)
    {
        nfs4AiPolicePlace(w, w.rec(w.policeCars[k]));
        nfs4AiPoliceOrderHome(w, w.rec(w.policeCars[k]));
    }
    for (int k = 0; k < w.heliCount; ++k) nfs4AiHeliOrder(w, 0, 1, 0, 0x32, 1, 0);
}

void nfs4AiBuildSliceInfo(const uint8_t* sections, int sectionCount, bool wideClasses, const uint8_t* slices, int n, uint32_t* info)
{
    uint8_t* b = reinterpret_cast<uint8_t*>(info);
    auto w0 = [&](int s) -> uint16_t& { return *reinterpret_cast<uint16_t*>(b + 4 * s); };
    auto sw0 = [&](int s) { return int(int16_t(w0(s))); };
    auto e16 = [&](int i, int off) { uint16_t v; std::memcpy(&v, sections + 16 * i + off, 2); return v; };
    for (int s = 0; s < n; ++s) { b[4 * s + 3] = 0; b[4 * s + 2] = 1; w0(s) = 0xffff; }
    if (sectionCount <= 0 || n < int(int16_t(e16(sectionCount - 1, 2)))) return;
    for (int i = 0; i < sectionCount; ++i)
        for (int s = int16_t(e16(i, 0)); s < int(int16_t(e16(i, 2))); ++s) { b[4 * s + 3] = uint8_t(i + 1); b[4 * s + 2] = 0; }
    {   // the gaps between sections: counted from their start, belonging to the section before
        int count = 1;
        uint8_t cur = 1;
        for (int s = 0; s < n; ++s)
        {
            if (b[4 * s + 2] != 0) { b[4 * s + 3] = cur; w0(s) = uint16_t(count++); }
            else { cur = b[4 * s + 3]; count = 1; }
        }
    }
    {   // their second half counted from the end, belonging to the section after
        int count = 0x400, half = 0;
        uint8_t cur = uint8_t(sectionCount);
        for (int s = n - 1; s >= 0; --s)
        {
            const int v = sw0(s);
            if (v <= 0) { count = 1; half = 0; cur = b[4 * s + 3]; continue; }
            if (half == 0) half = (v + 1) / 2;
            if (sw0(s) > half) { b[4 * s + 3] = cur; w0(s) = uint16_t(count++); }
        }
    }
    for (int s = 0; s < n - 1; ++s)
    {   // the class by the distance to the nearest section
        const int v = sw0(s);
        if (v <= 0) continue;
        uint8_t c;
        if (wideClasses) c = v > 500 ? 9 : v > 375 ? 8 : v > 250 ? 7 : v > 125 ? 6 : 1;
        else c = v > 402 ? 5 : v > 301 ? 4 : v > 201 ? 3 : v > 100 ? 2 : 1;
        b[4 * s + 2] = c;
    }
    for (int s = 0; s < n; ++s)
    {
        const int i = int(b[4 * s + 3]) - 1;
        const uint8_t c = b[4 * s + 2];
        const bool odd = (s & 1) != 0;
        if (c == 0) w0(s) = e16(i, odd ? 4 : 6);
        else if (c == 1) w0(s) = e16(i, odd ? 8 : 0xa);
        else if (e16(i, 0xc) != 0xffff) w0(s) = e16(i, odd ? 0xc : 0xe);
        else { b[4 * s + 2] = 1; w0(s) = e16(i, odd ? 8 : 0xa); }
        if (slices[0x54 * size_t(s) + 0x50] == 2 || slices[0x54 * size_t(s) + 0x51] == 2) b[4 * s + 1] |= 2;
    }
    bool in = false;   // turning places shorter than 20 slices are dropped
    int start = 0, end = 0;
    for (int s = 0; s < n; ++s)
    {
        const bool turn = (b[4 * s + 1] & 2) != 0;
        if (in)
        {
            if (turn) { ++end; continue; }
            if (end - start < 20) for (int k = start; k <= end; ++k) b[4 * k + 1] &= 0xfd;
            in = false;
        }
        else if (turn) { in = true; start = end = s; }
    }
}

}
