#include "ai_driver.h"
#include "x87.h"
#include "original_data.h"

#include <cmath>
#include <algorithm>
#include <cstdlib>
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

inline uint32_t bitsOf(float f) { uint32_t b; std::memcpy(&b, &f, 4); return b; }
inline bool isZero(float f) { return (bitsOf(f) & 0x7fffffff) == 0; }

// x limited to [-lim, lim] the way the original does it (min first, then max; the comparisons keep the first value on a tie)
inline float clampSym(float x, float lim)
{
    const float y = x <= lim ? x : lim;
    const float lo = -lim;
    return y <= lo ? lo : y;
}

inline AiCar perf(const AiRoad& road, const AiCar& car) { return AiCar{road.record(*reinterpret_cast<uint32_t*>(car.r + 0x528))}; }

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

void targetFollowedCar(const AiRoad& road, const AiCar& car, float out[3])
{
    const AiCar other{road.record(car.followed())};
    for (int k = 0; k < 3; ++k) out[k] = other.position()[k] - car.position()[k];
    car.lateralOffset() = other.lateralPosition();
}

void targetAheadOfFollowedCar(const AiRoad& road, const AiCar& car, float out[3])
{
    const AiCar other{road.record(car.followed())};
    const float k04 = 0.400000006f;
    float p[3];
    for (int k = 0; k < 3; ++k) p[k] = other.velocity()[k] * k04;
    for (int k = 0; k < 3; ++k) p[k] = other.position()[k] + p[k];
    for (int k = 0; k < 3; ++k) out[k] = p[k] - car.position()[k];
    car.lateralOffset() = other.lateralPosition();
}

void targetSliceCentreSetSpeed(const AiRoad& road, const AiCar& car, float out[3])
{
    targetSliceCentre(road, car, out);
    const float length = std::sqrt((out[1] * out[1] + out[0] * out[0]) + out[2] * out[2]);
    car.desiredSpeed() = length * 32.0f;
}

bool steeringTarget(const AiRoad& road, const AiCar& car, float out[3])
{
    if (car.followed())
    {
        if (car.aiFlags() & 0x80) { targetFollowedCar(road, car, out); return true; }
        if ((car.b(0x200) & 0x20) && (car.b(0x711) & 2))
        {
            const int d = std::abs(sliceDelta(road, car.slice(), AiCar{road.record(car.followed())}.slice()));
            if (d < 4) { targetAheadOfFollowedCar(road, car, out); return true; }
        }
        if (car.aiFlags() & 0x20) { targetFollowedCar(road, car, out); return true; }
        targetOnRacingLine(road, car, out);
        return true;
    }
    if (car.aiFlags() & 8) { targetSliceCentreSetSpeed(road, car, out); return true; }
    if (laneBlocked(road, car))
    {   // off its lanes: slow there for long, it aims at the slice centre for a while; after 1000 ticks it is put back
        if (std::fabs(car.f(0x4f4)) < 3.0) ++car.stuckTicks();
        if (car.b(0x7d8) & 0x40) targetSliceCentre(road, car, out);
        else targetOnRacingLine(road, car, out);
        if (car.stuckTicks() > 1000) { road.resetCar(car.r); car.stuckTicks() = 0; }
        return true;
    }
    car.stuckTicks() = 0;
    if (car.trackSpeed() > 10.0) { car.backingCount() = 0; targetOnRacingLine(road, car, out); return true; }
    if (car.backingCount() > 8)
    {   // backed up too often without getting away: put back on the road (the original leaves the target unset here)
        road.resetCar(car.r);
        car.backingCount() = 0;
        out[0] = out[1] = out[2] = 0;
        return false;
    }
    if (car.backingCount() > 4)
    {
        const int s = car.slice(), lane = car.lane();
        if (6 - road.lanesLeft(s) > lane || road.lanesRight(s) + 7 < lane) { targetSliceCentre(road, car, out); return true; }
    }
    targetOnRacingLine(road, car, out);
    return true;
}

void headingError(const AiRoad& road, const AiCar& car, AiStep& step)
{
    step.damping = 0;
    const int32_t h = car.headingFixed();
    step.heading = h > 0 ? mulK(float(h), 0.00097656) : float(double(mulK(float(h + 0x200), 0.0009765625)) + 0.5);
    float target[3];
    step.hasTarget = steeringTarget(road, car, target);
    float angle = float(std::atan2(double(target[0]), double(target[2])) * 0.159154943092);
    if (angle < 0) angle = float(1.0 + double(angle));
    step.targetHeading = angle;
    float err = step.heading - step.targetHeading;
    if (err < -0.5) err = float(1.0 + double(err));
    if (err > 0.5) err = float(double(err) - 1.0);
    step.headingError = err;
}

int driverStyle(const AiRoad& road, const AiCar& car)
{
    const AiCar driver{road.record(*reinterpret_cast<uint32_t*>(car.r + 0x220))};
    const int index = driver.i(0x30);
    int style = index >= 0 && index < 14 ? originalData().driverStyle[index] : 1;
    if ((road.race.gameMode == 1 || road.race.gameMode == 2) && style == 0) style = 1;
    return style;
}

float brakeDecel(const AiRoad& road, const AiCar& car, float speedError)
{
    if (car.brakeState() == 0xff && isZero(car.desiredSpeed()) && std::fabs(speedError) < 0.5) return 0;   // standing still and meant to
    car.brakeState() = 0xff;
    float b = perf(road, car).f(0x1d8);                    // the car's maximum braking
    if (car.category() & 0x20) b = b * 2.0f;
    if (car.f(0x4f4) < 0) b = b * 2.0f;
    if (car.category() & 8) { (void)driverStyle(road, car); b = mulK(b, 1.25); }   // every style brakes alike
    if (!isZero(car.trackSpeed()) && speedError > -5.0) car.brakeState() = 0;
    return b;
}

float accelFromTable(const AiRoad& road, const AiCar& car)
{
    car.brakeState() = 0;
    const AiCar p = perf(road, car);
    if (car.category() & 1)
    {   // limited by the engine's top speed
        const float k = p.f(0x1cc);
        if (!(k * car.f(0x7bc) >= car.f(0x7c0))) return 0;
        if (!(car.f(0x7c0) <= k)) return 0;
    }
    int index = int(std::nearbyint(float(double(car.trackSpeed()) - 0.5)));
    if (index > 111) index = 111;
    if (index <= 0) index = 0;
    float a = p.f(0x2ec + 4 * uint32_t(index));
    const AiRace& race = road.race;
    if (race.skill == 0 && car.progress() > 100) a = a * 0.899999976f;
    if (race.reducedLowSpeedAccel && index < 45) a = a * 0.899999976f;
    if (car.i(0x6e4) > 0) a = a * 1.29999995f;
    if (race.catchUp && car.slot() != race.localPlayer && (!race.network || car.slot() < race.humanCount))
    {
        const int d = car.slice() - AiCar{race.carBySlot(race.localPlayer)}.slice();
        if (d <= -3 || d >= 15) a = d > -8 && d < 30 ? a * 2.0f : a * 3.0f;
    }
    if ((car.category() & 0x10) && index < 2 && double(a) > 12.0) a = 12.0f;
    if (race.demo && (car.category() & 0x20) && car.trackSpeed() > 20.0) a = mulK(a, 0.5);
    return a;
}

void motionResponse(const AiRoad& road, const AiCar& car, AiStep& step)
{
    const AiTuning& t = kAiTuning;
    const float scale = 1.0f;
    step.damping = 1.0f;
    bool spin = false;
    // yaw: the heading error drives the yaw rate, the yaw rate error the yaw acceleration
    const float yaw = clampSym(-step.headingError * t.yawGain, t.yawMax);
    const float yawRate = clampSym(yaw, std::fabs(car.planarSpeed() * t.yawPerSpeed));
    float lateral = clampSym(mulK(yaw, 10.0), t.latMax);
    lateral = clampSym(lateral, car.planarSpeed());
    lateral = clampSym(lateral, std::fabs(car.planarSpeed() * t.latPerSpeed));
    float yawAcc = clampSym(mulK(-(car.localAngular()[1] - yawRate) * t.yawAccGain, 0.5), t.yawAccMax);
    float latAcc = clampSym(-(car.localVelocity()[0] - lateral) * t.latAccGain, t.latAccMax);
    // along the road: accelerate below the desired speed, brake above
    const float speedError = std::fabs(car.desiredSpeed()) - car.f(0x4f4);
    float lon;
    if (1.0 < speedError)
    {
        lon = accelFromTable(road, car);
        if ((car.category() & 8) && car.progress() < 20 && lon == perf(road, car).f(0x2ec) && road.race.randomState)
        {   // at the start one random opponent gets a push sideways
            const uint32_t x = *road.race.randomState * road.race.randomMultiplier;
            *road.race.randomLast = x;
            *road.race.randomState = x & 0xffff;
            const uint32_t pick = (((x & 0xffff00) >> 8) * 14) >> 16;
            if (int(pick) == car.slot())
            {
                latAcc = float(double(latAcc) + 0.5);
                yawAcc = float(0.5 * double(latAcc)) + yawAcc;
                spin = true;
            }
        }
    }
    else
        lon = -brakeDecel(road, car, speedError);
    lon = lon * scale;
    latAcc = latAcc * scale;
    yawAcc = mulK(yawAcc, 0.5 <= double(scale) ? double(scale) : 0.5);
    // sliding: on a slippery surface some drivers now and then lose it
    const float slide = std::fabs(car.localVelocity()[0]) - t.slideStart;
    if (0 < slide)
    {
        car.slide()[0] = slide;
        car.slide()[1] = slide;
        const int cell = car.surfaceType() * 3 + car.weather();
        const double grip = cell >= 0 && cell < 48 ? originalData().aiSurfaceGrip[cell / 3][cell % 3] : 1.0;
        const double phase = double((road.race.tick >> 2) & 7) * 0.25;
        if (1.0 > grip && phase > grip && (car.category() & 8))
        {
            const int style = driverStyle(road, car);
            const uint8_t tickByte = uint8_t(road.race.tick);
            const bool lose = style == 0 || (style == 1 ? (tickByte & 0x20) != 0 : (tickByte & 0x60) == 0);
            if (lose)
            {
                // rounded once like the x87 (the lifted reference rounds twice and differs in the last bit about once in 10000 cases)
                latAcc = road.race.skill == 1 ? mulK(latAcc, 1.1) : mulK(latAcc, 10.0);
                yawAcc = road.race.skill == 1 ? mulK(yawAcc, 1.1) : mulK(yawAcc, 50.0);
            }
        }
    }
    else
        car.slide()[0] = car.slide()[1] = 0;
    if (spin) car.slide()[1] = 10.0f;
    car.force()[0] = latAcc;
    car.force()[1] = 0;
    car.force()[2] = lon;
    car.angularAccel()[0] = 0;
    car.angularAccel()[1] = yawAcc;
    car.angularAccel()[2] = 0;
    for (float& g : step.gravity) g = 0;
}

void slowMotion(const AiRoad& road, const AiCar& car, AiStep& step)
{
    const AiTuning& t = kAiTuning;
    const float he = step.headingError;
    float yawRate = clampSym(-he * t.slowYawGain, t.slowYawMax);
    yawRate = clampSym(yawRate, std::fabs(car.planarSpeed() * t.slowYawPerSpeed));
    // slow cars steer by moving sideways: the lateral speed follows the sine of the heading error
    const double sine = he >= 0 ? std::sin(double(mulK(he, 6.283184714)))
                                : -std::sin(double(mulK(float(1.0 + double(he)), 6.283184714)));
    float lateral = clampSym(float(sine * double(car.f(0x4f4))), t.slowLatMax);
    lateral = clampSym(lateral, std::fabs(car.planarSpeed() * t.slowLatPerSpeed));
    const float yawAcc = clampSym(-(car.localAngular()[1] - yawRate) * t.slowYawAccGain, t.slowYawAccMax);
    const float latAcc = clampSym(-(car.localVelocity()[0] - lateral) * t.slowLatAccGain, t.slowLatAccMax);
    // along the road: at most 16.4 m/s
    const double want = std::fabs(double(car.desiredSpeed()));
    const float limit = float(want > 16.4109 ? 16.4109 : want);
    float lon;
    if (car.backing() == 0)
    {
        const float err = limit - car.f(0x4f4);
        lon = 1.0 < err ? accelFromTable(road, car) : -brakeDecel(road, car, err);
    }
    else
        lon = -(-limit >= car.f(0x4f4) ? -brakeDecel(road, car, 0) : accelFromTable(road, car));   // backing: the force points backwards
    car.force()[0] = latAcc;
    car.force()[1] = 0;
    car.force()[2] = lon;
    car.angularAccel()[0] = 0;
    car.angularAccel()[1] = yawAcc;
    car.angularAccel()[2] = 0;
    for (float& g : step.gravity) g = 0;
}

void fastMotion(const AiRoad& road, const AiCar& car, AiStep& step)
{
    const AiTuning& t = kAiTuning;
    const int dir = ((car.aiFlags() & 0x10) != 0) != road.reverse ? -1 : 1;   // driving against the slice order
    const float scale = 1.0f;
    float yawAcc;
    const float sideSpeed = lateralSpeedAhead(road, car);
    float yawRate = clampSym(-step.headingError * t.fastYawGain, t.fastYawMax);
    // the lateral speed that brings the car to its lateral target
    float lateral = clampSym(-(car.lateralPosition() - car.lateralOffset()) * t.fastLatGain, t.fastLatMax);
    lateral = clampSym(lateral, car.planarSpeed() * 0.5f);
    if (car.trackSpeed() < t.fastLowSpeed)
    {
        lateral = clampSym(lateral, car.trackSpeed() * t.fastLatPerSpeed);
        yawRate = clampSym(yawRate, car.trackSpeed() * t.fastYawPerSpeed);
    }
    yawAcc = clampSym(-(car.localAngular()[1] - yawRate) * t.fastYawAccGain, t.fastYawAccMax);
    // sideways: the gain grows with the speed and the car's grip factor
    const float q = car.f(0x4f4) * 0.00150000001f + 1.0f;
    float latMax = t.fastLatAccMax * q, latGain = q * t.fastLatAccGain;
    if (!(1.0f >= car.f(0x7bc)))
    {
        latGain = car.f(0x7bc) * latGain;
        latMax = latMax * car.f(0x7bc);
    }
    const float latAcc = clampSym((sideSpeed - lateral) * float(-dir) * latGain, latMax) * scale;
    // along the road
    const float speedError = car.desiredSpeed() * float(dir) - float(dir) * car.f(0x7c0);
    float lon = 0 >= speedError ? -brakeDecel(road, car, speedError) : accelFromTable(road, car);
    const bool braking = lon < 0;
    if (car.f(0x4f4) > std::fabs(car.localVelocity()[0]) && lon > 0 && double(car.f(0x4f4)) > 44.703)
    {   // fast and pushing sideways: less acceleration
        const double half = std::fabs(double(car.f(0x4f4) * 0.5f));
        const float ratio = float(double(latAcc) / half);
        float drag = ratio < 0 ? -ratio : ratio;
        if (car.category() & 1)
        {
            const float g = perf(road, car).f(0x248);
            if (!isZero(g)) drag = float(3.45 / double(g));
        }
        lon = lon - drag;
    }
    if (car.f(0x4f4) < 0) lon = -lon;
    lon = lon * scale;
    const float slide = std::fabs(sideSpeed) - t.slideStart;
    if (slide > 0)
    {
        car.slide()[0] = mulK(slide, 0.15);
        car.slide()[1] = braking ? slide * 0.5f : 0.0f;
    }
    else
        car.slide()[0] = car.slide()[1] = 0;
    car.force()[0] = car.force()[1] = car.force()[2] = 0;
    car.angularAccel()[0] = 0;
    car.angularAccel()[1] = yawAcc;
    car.angularAccel()[2] = 0;
    step.gravity[0] = latAcc * float(dir);
    step.gravity[1] = 0;
    step.gravity[2] = float(dir) * lon;
}

float lateralSpeedAhead(const AiRoad& road, const AiCar& car)
{
    const uint8_t* rec = road.slice(sliceAhead(road, car, 2));
    float side[3];
    for (int k = 0; k < 3; ++k) side[k] = float(double(int32_t(uint32_t(int8_t(rec[0x18 + k])) << 9)) * kFixed);
    return dotX(car.velocity(), side);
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

namespace lib4speed::physics {

float sectionSpeed(const AiRoad& road, int slice)
{
    const uint32_t s = uint32_t(slice);
    auto between = [&](uint32_t lo, uint32_t hi, float in, float out) { return s > lo && s <= hi ? in : out; };
    switch (road.trackId)
    {
    case 0: return between(0x1e8, 0x276, 13.4109001f, 22.3514996f);
    case 1:
        if (s > 0x3e8) return 24.5866508f;
        if (s > 0x316) return 31.2921009f;
        return s > 0xaa ? 29.0569496f : 24.5866508f;
    case 2: case 5: case 6: return 22.3514996f;
    case 3: return between(0x528, 0x56e, 13.8889999f, 22.2224007f);
    case 4: return between(0x127, 0x153, 8.94060040f, 22.3514996f);
    case 7: return between(0x60d, 0x65e, 13.8889999f, 22.2224007f);
    case 8: return between(0x190, 0x3e8, 15.6460505f, 20.1163502f);
    default: return 20.1163502f;
    }
}

void engineRpmAndGear(const AiRoad& road, const AiCar& car, const AiStep& step)
{
    const AiCar p = perf(road, car);
    const int redline = p.i(0x1c4);
    const double want = std::fabs(double(car.desiredSpeed()));
    float shown, target;   // rpm while shifting, rpm the gear choice aims at
    if (double(sectionSpeed(road, car.slice())) + 10.0 >= want)
    {
        shown = mulK(float(redline), 0.2);
        target = mulK(float(redline), 0.5);
    }
    else
    {
        shown = mulK(float(redline), 0.4);
        target = car.trackSpeed() + 20.0f >= std::fabs(car.desiredSpeed()) ? mulK(float(redline), 0.8) : float(redline - 200);
    }
    int32_t& shiftTicks = car.i(0x64c);
    int32_t& rpm = car.i(0x590);
    int newRpm = 0;
    if (shiftTicks > 0)
    {
        newRpm = int(std::trunc(shown));
        shiftTicks -= step.substeps;
    }
    else
    {
        int gear = -1;
        if (car.backing() == 1)
        {
            newRpm = int(std::trunc(-p.f(0x94) * car.trackSpeed()));
            gear = 0;
        }
        else
        {
            float best = 100000.0f;
            for (int g = 2; g < p.i(8); ++g)
            {
                const float r = p.f(0x94 + 4 * uint32_t(g)) * car.trackSpeed();
                const float d = std::fabs(r - target);
                if (d < best) { best = d; newRpm = int(std::trunc(r)); gear = g; }
            }
        }
        if (newRpm < p.i(0x1c0)) newRpm = p.i(0x1c0);
        if (gear >= 0 && car.b(0x50b) != uint8_t(gear))   // (the original compares a leftover register when no gear qualifies)
        {
            shiftTicks = p.i(0x10);
            car.b(0x50b) = uint8_t(gear);
        }
    }
    if (newRpm > rpm) rpm = rpm + ((newRpm - rpm) >> 3);
    else if (newRpm < rpm) rpm = rpm - ((rpm - newRpm) >> 3);
}

void setBacking(const AiRoad& road, const AiCar& car, int mode, int ticks)
{
    uint8_t& flags = car.b(0x620);
    auto start = [&] {
        car.backing() = 1;
        ++car.backingCount();
        if (ticks) { car.i(0x7d0) = road.race.tick + ticks; flags |= 0x40; }
        else flags &= 0xbf;
    };
    if (mode == 0) { start(); return; }
    if (mode == 1) { car.backing() = 0; flags &= 0xbf; return; }
    if (car.backing() == 1)
    {
        car.backing() = 0;
        if ((flags & 0x40) && road.race.tick < car.i(0x7d0)) car.backing() = 1;
        return;
    }
    start();
}

void backingTimeout(const AiRoad& road, const AiCar& car)
{
    if (car.backing() != 1) return;
    if ((car.b(0x620) & 0x40) && road.race.tick > car.i(0x7d0)) { setBacking(road, car, 1, 0); return; }
    car.lateralOffset() = 0;
}

void dispatchMotionMode(const AiRoad& road, const AiCar& car, AiStep& step)
{
    if (car.i(0x164) & 0xffff) return;
    if (car.i(0xd0) < 0x3e99999a) { road.tumble(car.r); return; }   // the up axis below 0.3 (compared as integer bits)
    const int state = car.i(0x2c4);
    if ((car.category() & 1) && (state == 3 || state == 4))
    {
        if (road.unported) road.unported(car.r);
        engineRpmAndGear(road, car, step);
        return;
    }
    approachLateralTarget(car, 0.200000003f);
    engineRpmAndGear(road, car, step);
    backingTimeout(road, car);
    headingError(road, car, step);
    if (road.race.tick < car.i(0x65c) && (car.category() & 0x10)) car.desiredSpeed() = 0;
    const int cell = car.surfaceType() * 3 + car.weather();
    const float grip = cell >= 0 && cell < 48 ? originalData().aiSurfaceGrip[cell / 3][cell % 3] : 1.0f;
    if (car.backing() == 1 || car.f(0x4f4) < 0)
    {
        slowMotion(road, car, step);
        integrateVelocity(car, step);
        return;
    }
    bool normal = false;
    if (!(car.b(0x201) & 2))
    {
        const uint8_t* sl = road.slice(car.slice());
        const double left = double(-int32_t(uint32_t(sl[0x17]) << 15) * int32_t((sl[0x13] >> 4) & 15));
        const double right = double(int32_t(uint32_t(sl[0x1b]) << 15) * int32_t(sl[0x13] & 15));
        const float lat = car.lateralPosition();
        if (left > double(lat) || right < double(lat)) normal = true;          // off the lanes
        else if (grip * 0.0399999991f < std::fabs(step.headingError)) normal = true;   // pointing off the road on a slippery surface
        else if (double(car.trackSpeed()) < 0.5) normal = true;
        else if (road.race.tick < car.i(0x65c)) normal = true;
        else if (double(car.planarSpeed()) > 2.5 && car.f(0x4f4) * 0.5f < std::fabs(car.localVelocity()[0])) normal = true;   // sliding
    }
    if (normal) motionResponse(road, car, step);
    else if (double(car.trackSpeed()) < 13.4109) slowMotion(road, car, step);
    else fastMotion(road, car, step);
    integrateVelocity(car, step);
}

void aiStep(const AiRoad& road, const AiCar& car, AiStep& step)
{
    step.dt = 0.03125f;
    step.substeps = 1;
    if (car.b(0x620) & 4) return;
    if (car.b(0x8a) != 0 || !(double(car.f(0x10c)) >= 0.9))
    {   // in the air or tipped: no grip, the engine falls towards idle
        car.i(0x5b0) = 0;
        car.slide()[0] = car.slide()[1] = 0;
        car.i(0x594) = 0;
        const int idle = perf(road, car).i(0x1c0);
        int32_t& rpm = car.i(0x590);
        rpm = idle + 500 >= rpm ? idle : rpm - 500;
        road.tumble(car.r);
        return;
    }
    car.i(0x2e4) = 0;
    if (!road.race.started)
    {
        float* v = car.velocity();
        float* w = car.angularVelocity();
        v[0] = v[1] = v[2] = 0;
        w[0] = w[1] = w[2] = 0;
        return;
    }
    if (car.i(0x164) & 0xffff) return;
    const float* ax = car.axes();
    for (int k = 0; k < 3; ++k) car.localVelocity()[k] = dotX(car.velocity(), ax + 3 * k);
    for (int k = 0; k < 3; ++k) car.localAngular()[k] = dotX(car.angularVelocity(), ax + 3 * k);
    if (car.b(0x88) != 0 || (car.b(0x620) & 0x80)) { if (road.unported) road.unported(car.r); return; }
    dispatchMotionMode(road, car, step);
}

} // namespace lib4speed::physics
