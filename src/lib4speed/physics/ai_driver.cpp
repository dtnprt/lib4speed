#include "ai_driver.h"
#include "x87.h"

#include <cmath>
#include <initializer_list>

namespace lib4speed::physics {

namespace {

constexpr double kFixed = 1.0 / 65536.0;

// a slice centre in metres (16.16 to float, one rounding)
inline void sliceCentre(const AiRoad& road, int s, float out[3])
{
    for (int k = 0; k < 3; ++k) out[k] = float(double(road.centre(s, k)) * kFixed);
}

// +1 when the car drives in the direction of the road's slice numbers
inline int roadDirection(const AiRoad& road, const AiCar& car)
{
    const bool against = (car.aiFlags() & 0x10) != 0;
    return against != road.reverse ? -1 : 1;
}

inline int wrap(const AiRoad& road, int s)
{
    if (s >= road.count) return s - road.count;
    if (s < 0) return s + road.count;
    return s;
}

} // namespace

int sliceDelta(const AiRoad& road, int a, int b)
{
    const int half = road.count / 2;   // rounds towards zero like the original's sar after the sign fix
    int d = a - b;
    if (d > half) d -= road.count;
    else if (d < -half) d += road.count;
    return d;
}

int sliceAhead(const AiRoad& road, const AiCar& car, int n)
{
    return wrap(road, car.slice() + n * roadDirection(road, car));
}

int lookaheadSlice(const AiRoad& road, const AiCar& car, float k, int lo, int hi)
{
    const float speedK = car.trackSpeed() * k;
    int n = int(std::nearbyint(mulK(speedK, 1.0 / 6.0)));
    if (n < lo) n = lo;
    if (n > hi) n = hi;
    if (car.backing() == 1) n = -n;
    return sliceAhead(road, car, n);
}

float sliceDirectionDot(const AiRoad& road, int a, int b)
{
    auto dir = [&](int s, int off) { return float(double(int32_t(uint32_t(int8_t(road.slice(s)[off])) << 9)) * kFixed); };
    const float ax = dir(a, 0x14), az = dir(a, 0x16), bx = dir(b, 0x14), bz = dir(b, 0x16);
    return az * bz + bx * ax;
}

bool laneBlocked(const AiRoad& road, const AiCar& car)
{
    const int s = car.slice(), lane = car.lane();
    const int lo = 6 - road.lanesLeft(s), hi = road.lanesRight(s) + 7;
    if (lane < 0 || lane >= 14) return true;
    if (lane >= lo && lane <= hi) return false;
    for (int l : {lane - 1, lane + 1})
        if (l >= lo && l <= hi && l >= 0 && l < 14) return false;
    return true;
}

int racingLineSlice(const AiRoad& road, const AiCar& car)
{
    const int dir = roadDirection(road, car);
    const int far = lookaheadSlice(road, car, 1.70000005f, 4, 20);
    const int s = car.slice();
    if (road.trackId == 0 && s > 0x224 && s < 0x236) return far;   // Hometown: straight to the far point here
    int at = wrap(road, s + 4 * dir);
    float dot = 1.0f;
    while (sliceDelta(road, at, far) != 0 && std::fabs(dot) > 0.7)
    {
        at = wrap(road, at + dir);
        dot = sliceDirectionDot(road, s, at);
    }
    return at;
}

void targetOnRacingLine(const AiRoad& road, const AiCar& car, float out[3])
{
    const int s = racingLineSlice(road, car);
    float extra = 0;
    if (s < 0x210 && s > 0x204 && road.trackId == 0 && car.lateralOffset() < 0) extra = -10.0f;   // Hometown: further to the side here
    float centre[3], right[3], p[3];
    sliceCentre(road, s, centre);
    std::memcpy(right, car.roadBasis(), sizeof(right));
    const float offset = car.lateralOffset() + extra;
    for (int k = 0; k < 3; ++k) p[k] = right[k] * offset;
    for (int k = 0; k < 3; ++k) p[k] = centre[k] + p[k];
    for (int k = 0; k < 3; ++k) out[k] = p[k] - car.position()[k];
}

void targetSliceCentre(const AiRoad& road, const AiCar& car, float out[3])
{
    float centre[3];
    sliceCentre(road, car.slice(), centre);
    for (int k = 0; k < 3; ++k) out[k] = centre[k] - car.position()[k];
}

void approachLateralTarget(const AiCar& car, float rate)
{
    float& off = car.lateralOffset();
    const float target = car.lateralTarget();
    if (off == target) return;
    if (off < target)
    {
        off = off + rate;
        if (off > target) off = target;
    }
    else
    {
        off = off - rate;
        if (off < target) off = target;
    }
}

void integrateVelocity(const AiCar& car, const AiStep& step)
{
    const float* ax = car.axes();
    const float* rb = car.roadBasis();
    const float axT[9] = {ax[0], ax[3], ax[6], ax[1], ax[4], ax[7], ax[2], ax[5], ax[8]};
    const float rbT[9] = {rb[0], rb[3], rb[6], rb[1], rb[4], rb[7], rb[2], rb[5], rb[8]};
    float* a = car.accel();
    for (int k = 0; k < 3; ++k) a[k] = dotX(car.force(), axT + 3 * k);
    for (int k = 0; k < 3; ++k) a[k] = dotX(step.gravity, rbT + 3 * k) + a[k];
    float w[3];
    for (int k = 0; k < 3; ++k) w[k] = dotX(car.angularAccel(), axT + 3 * k);
    for (int k = 0; k < 3; ++k) car.angularAccel()[k] = w[k];
    float* v = car.velocity();
    for (int k = 0; k < 3; ++k) v[k] = a[k] * step.dt + v[k];
    if (step.damping != 0)
        for (int n = 0; n < step.substeps; ++n)
            for (int k = 0; k < 3; ++k) v[k] = v[k] * step.damping;
    float* av = car.angularVelocity();
    for (int k = 0; k < 3; ++k) av[k] = car.angularAccel()[k] * step.dt + av[k];
}

} // namespace lib4speed::physics
