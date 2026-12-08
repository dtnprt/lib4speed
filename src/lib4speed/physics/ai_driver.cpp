#include "ai_driver.h"
#include "x87.h"
#include "original_data.h"

#include <cmath>
#include <algorithm>
#include <cstdlib>
#include <initializer_list>

namespace lib4speed::physics {

const AiLayout* g_aiLayout = nullptr;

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

inline AiCar perf(const AiRoad& road, const AiCar& car) { return AiCar{road.record(*reinterpret_cast<uint32_t*>(car.r + car.at(0x528))), AiRecord::Perf}; }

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
    const AiCar driver{road.record(*reinterpret_cast<uint32_t*>(car.r + car.at(0x220))), AiRecord::Driver};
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

/* a finished racer rolls out: upright on the ground its forward speed decays (by 0.95 below 22.35 m/s, else 0.98; below 5 m/s
 * halved), the sideways speed by 0.85 and the yaw rate by half; the slide values show the decay; then back to the world */
void finishedRollOut(const AiCar& car)
{
    if (car.w(0x164) != 0 || car.i(0x10c) < 0x3f666666) return;
    car.f(0x5c0) = 0; car.f(0x5c4) = 0;
    car.i(0x594) = 0; car.i(0x5b0) = 0; car.i(0x51c) = 0;
    car.b(0x508) = 0; car.b(0x50c) = 0; car.b(0x50d) = 0;
    car.b(0x509) = 0xff;
    float* lv = car.localVelocity();
    float* la = car.localAngular();
    lv[2] = mulK(lv[2], double(car.f(0xb8)) >= 22.3515 ? 0.98 : 0.95);
    lv[0] = mulK(lv[0], 0.85);
    la[1] = mulK(la[1], 0.5);
    const double fwd = lv[2];
    if (fwd < 5.0 && fwd > -10.0) lv[2] = float(fwd * 0.5);
    else car.f(0x5c4) = mulK(std::fabs(lv[2]), 0.1);
    if (double(std::fabs(la[1])) > 0.2) car.f(0x5c4) = car.f(0x5c4) + std::fabs(la[1]);
    if (std::fabs(lv[0]) > std::fabs(lv[2]))
    {
        car.f(0x5c0) = std::fabs(lv[0]);
        car.f(0x5c4) = std::fabs(lv[0]);
        lv[0] = mulK(lv[0], 0.2);
    }
    const float* ax = car.axes();
    const float axT[9] = {ax[0], ax[3], ax[6], ax[1], ax[4], ax[7], ax[2], ax[5], ax[8]};
    for (int k = 0; k < 3; ++k) car.velocity()[k] = dotX(lv, axT + 3 * k);
    for (int k = 0; k < 3; ++k) car.angularVelocity()[k] = dotX(la, axT + 3 * k);
}

void dispatchMotionMode(const AiRoad& road, const AiCar& car, AiStep& step)
{
    if (car.i(0x164) & 0xffff) return;
    if (car.i(0xd0) < 0x3e99999a) { road.tumble(car.r); return; }   // the up axis below 0.3 (compared as integer bits)
    const int state = car.i(0x2c4);
    if ((car.category() & 1) && (state == 3 || state == 4))
    {
        finishedRollOut(car);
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

float halfWidthAcrossRoad(const AiCar& car)
{
    const float* across = car.roadBasis();
    const float* ax = car.axes();
    float w = std::fabs(dotX(across, ax)) * car.f(0x114);
    w = std::fabs(dotX(across, ax + 3)) * car.f(0x118) + w;
    return std::fabs(dotX(across, ax + 6)) * car.f(0x11c) + w;
}

float lateralPositionOnSlice(const AiRoad& road, const AiCar& car)
{
    float c[3], d[3];
    sliceCentre(road, car.slice(), c);
    for (int k = 0; k < 3; ++k) d[k] = car.position()[k] - c[k];
    return dotX(car.roadBasis(), d);
}

int laneAt(const AiRoad& road, int slice, float lateral)
{
    const uint8_t* rec = road.slice(slice);
    const bool left = 0 > lateral;
    const float side = float(double(int32_t(uint32_t(rec[left ? 0x17 : 0x1b]) << 15)) * kFixed);   // the side's width (m)
    const int quarters = int(std::nearbyint(side * 4.0f));
    const float perLane = quarters > 0 && quarters < 80 ? 4.0f / float(quarters) : 0.0f;   // the original's table of 4 / n (entry 0 is 0)
    int lane = (left ? 6 : 7) + int(std::nearbyint(perLane * lateral));
    if (lane < 0) lane = 0;
    if (lane > 13) lane = 13;
    return lane;
}

int headingOf(const float frame[9])
{
    const float turns = float(std::atan2(double(frame[6]), double(frame[8])) * 0.159154958);
    return int(std::trunc(double(turns) * 1024.0));
}

void trackPosition(const AiRoad& road, const AiCar& car)
{
    car.f(0x21c) = halfWidthAcrossRoad(car);
    car.lateralPosition() = lateralPositionOnSlice(road, car);
    car.lane() = laneAt(road, car.slice(), car.lateralPosition());
    car.headingFixed() = headingOf(car.v(0x190));
    const float along = dotX(car.velocity(), car.roadBasis() + 6);
    car.f(0x7c0) = along;
    car.trackSpeed() = 0 < along ? along : -along;
    const uint8_t* rec = road.slice(car.slice());
    float fwd[3];
    for (int k = 0; k < 3; ++k) fwd[k] = float(double(int32_t(uint32_t(int8_t(rec[0x14 + k])) << 9)) * kFixed);
    const bool backwards = !(0 < dotX(car.axes() + 6, fwd));
    car.i(0x5f4) = int(road.reverse) ^ int(backwards);
}

void updateProgress(const AiRoad& road, const AiCar& car)
{
    if (car.i(0x208) > 0) { car.progress() = 0; return; }
    car.progress() = car.i(0x204) * road.count + (road.reverse ? road.count - car.slice() : car.slice());
}

std::array<AiTrackTuning, 9> buildAiTrackTuning(const AiTuningOptions& o)
{
    // converted from the original's initialiser with tools/lab/convert_ai_tuning.py (game mode, per track)
    std::array<AiTrackTuning, 9> t{};
    float delta = 0;   // the race options make the opponents of the modes 1 and 2 a little slower
    if (o.option4c8) delta = -0.00499999989f;
    if (o.option4cc) delta = delta + -0.00499999989f;
    if (o.option4c4) delta = delta + -0.00499999989f;
    if (o.reverse) delta = delta + -0.00499999989f;
    auto set = [&](int i, int a, int b, int c, int d, float normal, float aggressive, float minSpeed) {
        AiTrackTuning& r = t[size_t(i)];
        if (o.option4fc8) { r.maxTraffic = 15; r.hideTicks = 0; } else { r.maxTraffic = a; r.hideTicks = b; }
        r.c = c; r.d = d; r.normal = normal; r.aggressive = aggressive; r.minSpeed = minSpeed;
    };
    switch (o.gameMode)
    {
    case 0:
        set(0, 8, 40, 0, 1, 0.8199999928474426f, 0.9399999976158142f, 13.410900115966797f);
        set(1, 6, 120, 0, 1, 0.8399999737739563f, 0.9599999785423279f, 13.410900115966797f);
        set(2, 9, 80, 0, 1, 0.8399999737739563f, 0.9599999785423279f, 13.410900115966797f);
        set(3, 5, 100, 0, 1, 0.8199999928474426f, 0.9399999976158142f, 13.410900115966797f);
        set(4, 7, 40, 0, 1, 0.8399999737739563f, 0.9599999785423279f, 13.410900115966797f);
        set(5, 6, 120, 0, 1, 0.8199999928474426f, 0.9399999976158142f, 13.410900115966797f);
        set(6, 5, 80, 0, 1, 0.8399999737739563f, 0.9599999785423279f, 13.410900115966797f);
        set(7, 5, 80, 0, 1, 0.8199999928474426f, 0.9399999976158142f, 13.410900115966797f);
        set(8, 12, 20, 0, 1, 0.8399999737739563f, 0.9599999785423279f, 13.410900115966797f);
        break;
    case 1:
        if (o.mode470 == 1)
        {
            set(0, 0, 0, 0, o.mode470, 0, float((delta + 0.98)), 13.410900115966797f);
            set(1, 0, 0, 0, 1, 0, float((double(delta) + 0.99)), 13.410900115966797f);
            set(2, 0, 0, 0, 1, 0, float((1.0 + double(delta))), 13.410900115966797f);
            set(3, 0, 0, 0, 1, 0, float((delta + 0.98)), 13.410900115966797f);
            set(4, 0, 0, 0, 1, 0, float((double(delta) + 0.99)), 13.410900115966797f);
            set(5, 0, 0, 0, 1, 0, float((delta + 0.98)), 13.410900115966797f);
            set(6, 0, 0, 0, 1, 0, float((double(delta) + 0.99)), 13.410900115966797f);
            set(7, 0, 0, 0, 1, 0, float((delta + 0.98)), 13.410900115966797f);
            set(8, 0, 0, 0, 1, 0, float((double(delta) + 0.99)), 13.410900115966797f);
        }
        else
        {
            set(0, 0, 0, 0, 1, 0, 0.9200000166893005f, 13.410900115966797f);
            set(1, 0, 0, 0, 1, 0, 0.9399999976158142f, 13.410900115966797f);
            set(2, 0, 0, 0, 1, 0, 0.9399999976158142f, 13.410900115966797f);
            set(3, 0, 0, 0, 1, 0, 0.9200000166893005f, 13.410900115966797f);
            set(4, 0, 0, 0, 1, 0, 0.9399999976158142f, 13.410900115966797f);
            set(5, 0, 0, 0, 1, 0, 0.9200000166893005f, 13.410900115966797f);
            set(6, 0, 0, 0, 1, 0, 0.9399999976158142f, 13.410900115966797f);
            set(7, 0, 0, 0, 1, 0, 0.9200000166893005f, 13.410900115966797f);
            set(8, 0, 0, 0, 1, 0, 0.9399999976158142f, 13.410900115966797f);
        }
        break;
    case 2:
        if (o.mode470 == 1)
        {
            set(0, 0, 0, 0, o.mode470, 0, float((delta + 0.98)), 13.410900115966797f);
            set(1, 0, 0, 0, 1, 0, float((double(delta) + 0.99)), 13.410900115966797f);
            set(2, 0, 0, 0, 1, 0, float((1.0 + double(delta))), 13.410900115966797f);
            set(3, 0, 0, 0, 1, 0, float((delta + 0.98)), 13.410900115966797f);
            set(4, 0, 0, 0, 1, 0, float((double(delta) + 0.99)), 13.410900115966797f);
            set(5, 0, 0, 0, 1, 0, float((delta + 0.98)), 13.410900115966797f);
            set(6, 0, 0, 0, 1, 0, float((double(delta) + 0.99)), 13.410900115966797f);
            set(7, 0, 0, 0, 1, 0, float((delta + 0.98)), 13.410900115966797f);
            set(8, 0, 0, 0, 1, 0, float((1.0 + double(delta))), 13.410900115966797f);
        }
        else
        {
            set(0, 0, 0, 0, 1, 0, 0.9200000166893005f, 13.410900115966797f);
            set(1, 0, 0, 0, 1, 0, 0.9399999976158142f, 13.410900115966797f);
            set(2, 0, 0, 0, 1, 0, 0.9399999976158142f, 13.410900115966797f);
            set(3, 0, 0, 0, 1, 0, 0.9200000166893005f, 13.410900115966797f);
            set(4, 0, 0, 0, 1, 0, 0.9399999976158142f, 13.410900115966797f);
            set(5, 0, 0, 0, 1, 0, 0.9200000166893005f, 13.410900115966797f);
            set(6, 0, 0, 0, 1, 0, 0.9399999976158142f, 13.410900115966797f);
            set(7, 0, 0, 0, 1, 0, 0.9399999976158142f, 13.410900115966797f);
            set(8, 0, 0, 0, 1, 0, 1.0f, 13.410900115966797f);
        }
        break;
    case 3:
        set(0, 8, 40, 0, 1, 0.7799999713897705f, 0.8799999952316284f, 13.410900115966797f);
        set(1, 6, 120, 0, 1, 0.8199999928474426f, 0.8999999761581421f, 13.410900115966797f);
        set(2, 9, 80, 0, 1, 0.800000011920929f, 0.8500000238418579f, 13.410900115966797f);
        set(3, 5, 100, 0, 1, 0.800000011920929f, 0.8500000238418579f, 13.410900115966797f);
        set(4, 7, 40, 0, 1, 0.800000011920929f, 0.8500000238418579f, 13.410900115966797f);
        set(5, 6, 120, 0, 1, 0.800000011920929f, 0.8500000238418579f, 13.410900115966797f);
        set(6, 5, 80, 0, 1, 0.800000011920929f, 0.8500000238418579f, 13.410900115966797f);
        set(7, 5, 80, 0, 1, 0.800000011920929f, 0.8500000238418579f, 13.410900115966797f);
        set(8, 12, 20, 0, 1, 0.800000011920929f, 0.8299999833106995f, 13.410900115966797f);
        break;
    default: break;
    }
    if (o.demo) set(3, 1, 100, 0, 1, 0.899999976f, 1.0f, 13.4109001f);
    return t;
}

namespace {
inline float addL(float a, double k) { return float(static_cast<long double>(a) + static_cast<long double>(k)); }   // x87: the sum is exact before the one rounding
}

float plannedSpeedAt(const AiRoad& road, int slice)
{
    if (road.speeds.empty()) return 64.0f;
    const size_t i = size_t(uint32_t(slice) >> 1);
    return i < road.speeds.size() ? float(road.speeds[i]) : 0.0f;
}

float maxPlannedSpeed(const AiRoad& road)
{
    float m = 0;
    for (int s = 0; s < road.count; ++s)
        if (plannedSpeedAt(road, s) > m) m = plannedSpeedAt(road, s);
    return m;
}

float trackSpeedScale(const AiRoad& road)
{
    const AiTrackTuning& t = road.tuning[size_t(std::min(std::max(road.trackId, 0), 8))];
    const int mode = road.race.gameMode;
    if (mode == 1 || mode == 2 || road.race.skill != 0) return t.aggressive;
    return t.normal;
}

namespace {
int driverIndex(const AiRoad& road, const AiCar& car)
{
    const int i = AiCar{road.record(*reinterpret_cast<uint32_t*>(car.r + car.at(0x220))), AiRecord::Driver}.i(0x30);
    return std::min(std::max(i, 0), 13);
}
}

float styleSpeedFactor(const AiRoad& road, const AiCar& car)
{
    if (road.race.gameMode == 2 && road.race.playerCount < 1) return 1.0f;
    float f = 1.0f;
    const int style = driverStyle(road, car);
    if (style == 0) f = f * 0.939999998f;
    else if (style == 1) f = f * 0.970000029f;
    const OriginalData& od = originalData();
    const int d = driverIndex(road, car);
    const int phase = (road.race.tick >> 7) & 3;
    if (od.driverSteady[d] == 0)
    {   // this driver's pace goes up and down every 128 ticks
        if (phase == 1) f = mulK(f, 1.05);
        if (phase == 3) f = mulK(f, 0.95);
    }
    const int pace = od.driverPace[d];
    if (car.b(0x620) & 0x20) return addL(mulK(float(pace), 0.05), 0.95) * f;   // another car follows this one
    if (pace == 0) return mulK(f, 0.95);
    if (pace == 1) return mulK(f, 0.97);
    return f;
}

float positionSpeedFactor(const AiRoad& road, const AiCar& car)
{
    const AiRace& race = road.race;
    if (!race.leader) return 1.0f;
    const int mode = race.gameMode;
    const bool fastMode = (mode == 1 || mode == 2) && race.mode470 == 1;
    const int leaderProgress = AiCar{race.leader}.progress();
    float f;
    if (race.leaderPhase == 2)
    {   // all opponents are ahead of the leading human
        if (race.skill == 1) f = 0.949999988f;
        else if (mode == 3) f = 0.850000024f;
        else if (car.i(0x2bc) >= 6 && race.playerCount == 0) f = 0.800000012f;
        else f = 0.899999976f;
    }
    else if (race.leaderPhase == 0)
    {   // no opponent ahead of him: the ones far behind speed up
        const int gap = fastMode ? 5 : race.skill == 1 ? 10 : 15;
        if (gap + car.progress() < leaderProgress) f = (mode == 1 || mode == 2) ? 1.14999998f : 1.10000002f;
        else f = 1.0f;
    }
    else
    {   // some are ahead: the ones far ahead slow down
        const int gap = fastMode ? 100 : race.skill == 1 ? 70 : 50;
        f = gap + leaderProgress <= car.progress() ? 0.850000024f : 1.0f;
    }
    if (mode == 2 && road.trackId == 8 && !(1.0 <= double(f))) f = 1.0f;
    if (race.playerCount > 1 && !(1.0 >= double(f))) f = 1.0f;
    return f;
}

float catchUpFactor(const AiRoad& road, const AiCar& car)
{
    (void)car;
    // with the catch up option it reads the opponent's standings row; those rows are only filled with two or more
    // human players (split screen / network messages). With one player the row is empty and the factor is exactly 1,
    // as here. The split screen / network part (factor 1 + 0.03 * (2 - gap), relocation) is not ported.
    if (!road.race.catchUp || road.race.playerCount < 2) return 1.0f;
    return 1.0f;
}

void desiredSpeed(const AiRoad& road, const AiCar& car)
{
    const float scale = trackSpeedScale(road);
    float& want = car.desiredSpeed();
    if (!(car.aiFlags() & 0x10))
    {
        const float v = plannedSpeedAt(road, car.slice());
        want = v;
        const float topFactor = car.f(0x700);
        if (double(v) > 67.0545 && 1.0 < double(topFactor)) want = addL(addL(v, -67.0545) * topFactor, 67.0545);   // fast cars go faster on the fast parts
    }
    else
        want = road.maxPlannedSpeed;
    const float limit = perf(road, car).f(0x1cc) * scale;
    if (want > limit) want = limit;
    const float style = styleSpeedFactor(road, car);
    const float position = positionSpeedFactor(road, car);
    float k = catchUpFactor(road, car) * (((style * 1.0f) * position) * scale);
    k = k * 1.0f;
    car.f(0x7bc) = 1.0 < double(k) ? 1.0f : k;
    if (road.race.raceOptionFlags & 0x20) car.f(0x7bc) = 1.0f;
    want = car.f(0x7bc) * want;
    if (road.reverse) want = -want;
    if (car.aiFlags() & 0x10) want = -want;
}

void updateLeader(AiRace& race, const AiCar& human)
{
    int best = 0;
    if (human.i(0x1f4) == int(race.humans.size()) - 1)
        for (uint8_t* h : race.humans)
        {
            AiCar c{h};
            if (c.category() & 0x20) c.progress() = 1;
            if (best <= c.progress()) { best = c.progress(); race.leader = h; }
        }
    int phase = 0, ahead = 0;
    if (!race.opponents.empty())
    {
        for (uint8_t* o : race.opponents)
            if (best < AiCar{o}.progress()) { phase = 1; ++ahead; }
        if (ahead == int(race.opponents.size())) phase = 2;
    }
    race.leaderPhase = phase;
}

namespace {
inline int32_t& sI(const AiRoad& road, uint32_t a) { return *reinterpret_cast<int32_t*>(road.race.scratch + a); }
inline uint16_t& sU16(const AiRoad& road, uint32_t a) { return *reinterpret_cast<uint16_t*>(road.race.scratch + a); }
inline uint8_t* sCar(const AiRoad& road, uint32_t a) { const uint32_t ref = uint32_t(sI(road, a)); return ref ? road.record(ref) : nullptr; }
// the work area (offsets): lane votes 0x00 (left, own, right), lane scores 0x60, the nearest cars ahead 0xa8 / their distance 0xb4,
// behind 0xc0 / 0xcc, "in the car's own lane" flags 0xd8 (ahead) / 0xde (behind), a police car behind 0xec
constexpr uint32_t kVotes = 0x00, kScores = 0x60, kAhead = 0xa8, kAheadDist = 0xb4, kBehind = 0xc0, kBehindDist = 0xcc;
constexpr uint32_t kAheadOwn = 0xd8, kBehindOwn = 0xde, kPoliceBehind = 0xec;
inline int againstSliceOrder(const AiRoad& road, const AiCar& car) { return ((car.aiFlags() & 0x10) == 0 ? 1 : 0) ^ int(road.reverse); }
}

int sideRule(const AiRoad& road)
{
    if (road.trackId >= 11) return 1;
    return road.trackId >= 0 && road.trackId < 9 ? road.tuning[size_t(road.trackId)].d : 0;
}

int racingLaneAt(const AiRoad& road, int slice)
{
    if (road.speeds.empty()) return 7;
    const size_t i = size_t((road.count + 1) / 2) + size_t(uint32_t(slice));
    return i < road.speeds.size() ? road.speeds[i] >> 4 : 0;
}

void laneSpan(const AiRoad& road, const AiCar& car)
{
    const int s = car.slice();
    car.lane() = laneAt(road, s, car.lateralPosition());
    car.i(0x63c) = laneAt(road, s, addL(car.lateralPosition() - car.f(0x21c), 0.5));
    car.i(0x640) = laneAt(road, s, addL(car.lateralPosition() + car.f(0x21c), -0.5));
}

void laneSideScore(const AiRoad& road, const AiCar& car)
{
    const int rule = sideRule(road);
    const int lane = car.lane();
    const bool keep = (againstSliceOrder(road, car) != 0 && rule == 1) || (againstSliceOrder(road, car) == 0 && rule == -1);
    int32_t &left = sI(road, kVotes), &own = sI(road, kVotes + 4), &right = sI(road, kVotes + 8);
    if (keep)
    {
        if (lane - 1 >= 7) ++left; else left -= 3;
        if (lane >= 7) ++own; else own -= 3;
        if (lane + 1 >= 7) ++right;
        return;
    }
    if (lane - 1 < 7) ++left;
    else
    {
        if (lane >= 7) own -= 3; else ++own;
    }
    if (lane + 1 >= 7) right -= 3; else ++right;
}

void scanCarsAround(const AiRoad& road, const AiCar& car)
{
    int reach = int(std::trunc(mulK(mulK(car.trackSpeed(), 2.0), 0.1667)));
    if (reach < 10) reach = 10;
    const int dir = againstSliceOrder(road, car) ? 1 : -1;
    struct Near { uint8_t* r; int d; };
    std::vector<Near> near;
    for (size_t k = 0; k < road.race.cars.size(); ++k)
    {
        if (int(k) == car.slot()) continue;
        const AiCar o{road.race.cars[k]};
        if (o.b(0x89) == 0 || (o.category() & 0x40)) continue;
        const int d = sliceDelta(road, o.slice(), car.slice()) * dir;
        if ((d > 0 ? d : -d) <= reach) near.push_back({o.r, d});
    }
    sI(road, kAheadDist + 4) = reach; sI(road, kAheadDist + 8) = reach; sI(road, kAheadDist) = reach;
    sI(road, kBehindDist) = -reach; sI(road, kBehindDist + 4) = -reach; sI(road, kBehindDist + 8) = -reach;
    for (const Near& n : near)
    {
        const AiCar o{n.r};
        const int me = car.lane();
        int lo, hi, own;
        if (o.i(0x63c) != o.i(0x640)) { lo = o.i(0x63c) - me + 1; own = o.lane() - me + 1; hi = o.i(0x640) - me + 1; }
        else lo = hi = own = o.lane() - me + 1;
        for (int k = lo; k <= hi; ++k)
        {
            if (k < 0 || k > 2) continue;
            const uint32_t k4 = 4 * uint32_t(k);
            if (n.d >= 0)
            {
                if (n.d >= sI(road, kAheadDist + k4)) continue;
                sI(road, kAhead + k4) = int32_t(road.address(n.r));
                sI(road, kAheadDist + k4) = n.d;
                sU16(road, kAheadOwn + 2 * uint32_t(k)) = k == own ? 1 : 0;
            }
            else
            {
                if (n.d <= sI(road, kBehindDist + k4)) continue;
                sI(road, kBehindDist + k4) = n.d;
                sI(road, kBehind + k4) = int32_t(road.address(n.r));
                sU16(road, kBehindOwn + 2 * uint32_t(k)) = k == own ? 1 : 0;
                if (AiCar{sCar(road, kBehind + k4)}.category() & 0x20) sI(road, kPoliceBehind) = 1;
            }
        }
    }
}

void prepareBrainScratch(const AiRoad& road, const AiCar& car)
{
    std::memset(road.race.scratch, 0, 0xa8);
    std::memset(road.race.scratch + kAhead, 0, 0x48);
    laneSpan(road, car);
    laneSideScore(road, car);
    scanCarsAround(road, car);
}

void passTimer(const AiRoad& road, const AiCar& car)
{
    if (!(car.b(0x620) & 8) || road.race.tick <= car.i(0x644)) return;
    car.b(0x620) &= 0xf7;
    int32_t& side = car.i(0x660);
    if (side == 1) side = 0;
    else if (side == 2) side = 1;
}

void startPass(const AiRoad& road, const AiCar& car)
{
    car.b(0x620) |= 8;
    car.i(0x644) = road.race.tick + 0x40;
    int32_t& side = car.i(0x660);
    side = side == 0 ? 1 : side == 1 ? 2 : 0;
}

bool farAheadOfPlayer(const AiRoad& road, const AiCar& car, int margin)
{
    const int n = int(road.race.opponents.size());
    int limit = n >= 5 ? 400 : 200;
    if (n < 2) limit = 50;
    if (road.reverse) limit -= 26;
    return car.i(0x1fc) * 14 + car.progress() <= limit + margin;
}

void honk(const AiRoad& road, const AiCar& car, int a, int length, int pitch)
{
    if (!road.race.hornTable) return;
    for (int k = 0; k < 4; ++k)
    {
        uint8_t* slot = road.race.hornTable + 0x38 * k;
        AiCar sl{slot};
        if (uint32_t(sl.i(0)) != road.address(car.r) || sl.i(0x20) != 0) continue;
        sl.i(0x24) = length; sl.i(0x2c) = a; sl.i(0x20) = length; sl.i(0x28) = -pitch;
    }
}

void blockedAhead(const AiRoad& road, const AiCar& car)
{
    const AiRace& race = road.race;
    if (race.tick > 0x480 && race.tick < 0x4c0 && !race.cars.empty())
    {   // at the start: a player who holds the handbrake at the line gets the opponents' attention
        const AiCar p{race.cars[0]};
        if (p.b(0x50d) != 0 && road.count - 3 < p.slice() && p.slice() < road.count && !race.humans.empty())
        {
            car.i(0x6e4) = 50000;
            car.followed() = road.address(race.humans[0]);
        }
    }
    if (!(car.category() & 8)) return;
    if (car.i(0x6e4) > 0) --car.i(0x6e4);
    passTimer(road, car);
    uint8_t* ahead = sCar(road, kAhead + 4);
    if (!ahead || sI(road, kAheadDist + 4) > 1) return;
    if (addL(car.trackSpeed(), 8.9406) >= std::fabs(car.desiredSpeed())) return;
    if (farAheadOfPlayer(road, car, 0)) return;
    if (!(car.b(0x620) & 8)) startPass(road, car);
    if (!(AiCar{ahead}.category() & 4) || (uint8_t(race.tick) & 0xc0) != 0 || !race.randomState) return;
    const uint32_t x = *race.randomState * race.randomMultiplier;
    *race.randomLast = x;
    *race.randomState = x & 0xffff;
    switch ((((x & 0xffff00) >> 8) * 20 >> 16) & 3)
    {   // honk at the human in the way
    case 0: honk(road, car, 3, 0x18, 8); break;
    case 1: honk(road, car, 3, 0x10, 5); break;
    case 2: honk(road, car, 2, 0x50, 8); break;
    default: honk(road, car, 1, 0x64, 8); break;
    }
}

void followSpeedAhead(const AiRoad& road, const AiCar& car)
{
    uint8_t* ar = sCar(road, kAhead + 4);
    if (!ar) return;
    const AiCar a{ar};
    if (a.category() & 0x20) return;
    if ((car.f(0x7c0) < 0) != (a.f(0x7c0) < 0)) return;
    const double diff = double(std::fabs(car.desiredSpeed()) - a.trackSpeed());
    if (!(diff > 0)) return;
    const int dist = sI(road, kAheadDist + 4);
    if (dist <= 1) car.desiredSpeed() = a.f(0x7c0);
    else if (dist == 2)
    {
        const double h = diff * 0.5, w = double(car.desiredSpeed());
        car.desiredSpeed() = 0 < w ? float(static_cast<long double>(w) - h) : float(static_cast<long double>(w) + h);
    }
}

void laneSpeedScore(const AiRoad& road, const AiCar& car)
{
    if (originalData().driverPace[driverIndex(road, car)] > 2) return;
    const int reach = int(std::nearbyint(addL(mulK(mulK(car.trackSpeed(), 0.8), 0.16666666666666666), -0.5)));
    for (int k = 0; k < 3; ++k)
    {
        uint8_t* ar = sCar(road, kAhead + 4 * uint32_t(k));
        if (!ar) continue;
        const float other = AiCar{ar}.f(0x7c0);
        const float closing = car.f(0x7c0) - other, wanted = car.desiredSpeed() - other;
        const int dist = sI(road, kAheadDist + 4 * uint32_t(k));
        int32_t& score = sI(road, kScores + 4 * uint32_t(k));
        if (0 < closing) score += int(std::nearbyint(mulK(closing, -0.5)));
        if (0 < wanted) score += int(std::nearbyint(mulK(wanted, -0.1)));
        if (dist >= reach) continue;
        if (0 < closing) score += int(std::nearbyint(mulK(closing, -1.3)));
        if (0 < wanted) score += int(std::nearbyint(mulK(wanted, -0.5)));
    }
}

namespace {
constexpr uint32_t kFreeScore = 0x6c, kTrafficScore = 0x78, kLineScore = 0x84, kBlockScore = 0x90, kKeepScore = 0x24;
inline bool wildDriver(const AiRoad& road, const AiCar& car) { return originalData().driverPace[driverIndex(road, car)] > 2; }
}

void watchFollowed(const AiRoad& road, const AiCar& car)
{
    if (!wildDriver(road, car) || car.i(0x6e4) <= 0 || car.i(0x7d4) != 0 || car.followed() == 0) return;
    for (uint32_t k = 0; k < 3; ++k)
    {
        if (uint32_t(sI(road, kAhead + 4 * k)) != car.followed()) continue;
        const int d = sI(road, kAheadDist + 4 * k);
        if (d >= 0 && d < 5) { car.b(0x621) |= 0x80; return; }
    }
}

void laneTrafficScore(const AiRoad& road, const AiCar& car)
{
    if (farAheadOfPlayer(road, car, 0)) return;
    for (uint32_t k = 0; k < 3; ++k)
    {
        uint8_t* a = sCar(road, kAhead + 4 * k);
        if (!a) { sI(road, kFreeScore + 4 * k) += 5; continue; }
        if (sI(road, kAheadDist + 4 * k) >= 3) continue;
        int p = (AiCar{a}.category() & 0x20) ? -24 : -6;   // a police car counts four times
        if (sU16(road, kAheadOwn + 2 * k) == 0) p /= 2;    // it only touches the lane
        sI(road, kTrafficScore + 4 * k) += p;
    }
}

void racingLineScore(const AiRoad& road, const AiCar& car)
{
    if ((car.aiFlags() & 0x10) || farAheadOfPlayer(road, car, 0)) return;
    const int s = sliceAhead(road, car, 4);
    int lane = racingLaneAt(road, s);
    if (lane == 0) return;
    int w;
    if (car.category() & 4)
    {   // a human's car: the planned lane moved onto the road
        for (int guard = 0; guard < 64; ++guard)
        {
            if (lane >= 7 - road.lanesLeft(s) && lane <= road.lanesRight(s) + 6) break;
            lane += lane < 7 ? 1 : -1;
        }
        w = 2;
    }
    else if (driverStyle(road, car) == 0) w = 6;
    else w = wildDriver(road, car) ? 12 : 10;
    if (lane < car.lane()) sI(road, kLineScore) += w;
    else if (lane == car.lane()) sI(road, kLineScore + 4) += w;
    else sI(road, kLineScore + 8) += w;
}

void humanBehindScore(const AiRoad& road, const AiCar& car)
{
    if (!wildDriver(road, car) || farAheadOfPlayer(road, car, 0)) return;
    // (the original also tests a global that nothing ever sets: always open)
    for (uint32_t k = 0; k < 3; ++k)
    {
        uint8_t* b = sCar(road, kBehind + 4 * k);
        if (!b || sU16(road, kBehindOwn + 2 * k) == 0 || !(AiCar{b}.category() & 4)) continue;
        const int d = -sI(road, kBehindDist + 4 * k);
        if (d < 10 && d > 0) sI(road, kBlockScore + 4 * k) += 15;
    }
}

void keepLaneBonus(const AiRoad& road)
{
    for (uint32_t k = 0; k < 3; ++k)
        if (sI(road, kKeepScore + 4 * k) != 0) sI(road, kKeepScore + 4 * k) += 22;
}

namespace {
constexpr uint32_t kBackScore = 0x18, kEdgeScore = 0x24, kClosingScore = 0x30, kHazardScore = 0x3c;
constexpr uint32_t kOncomingScore = 0x48, kSlowerScore = 0x54, kSideScore = 0x0c, kTargetLane = 0xe4, kSqueeze = 0xe8;
inline bool onRoad(const AiRoad& road, int slice, int lane) { return lane >= 7 - road.lanesLeft(slice) && lane <= road.lanesRight(slice) + 6; }
inline bool justOffRoad(const AiRoad& road, int slice, int lane) { return lane == 6 - road.lanesLeft(slice) || lane == road.lanesRight(slice) + 7; }
inline bool offRoad(const AiRoad& road, int slice, int lane) { return lane < 6 - road.lanesLeft(slice) || lane > road.lanesRight(slice) + 7; }
inline int32_t sliceI(const AiRoad& road, int slice, int off) { int32_t v; std::memcpy(&v, road.slice(slice) + off, 4); return v; }
}

int laneBit(int lane)
{
    int v = lane + 1;
    if (v < 0) v = 0;
    else if (v >= 16) v = 15;
    return 1 << (15 - v);
}

bool laneOpen(const AiRoad& road, int slice, int bit) { return ((sliceI(road, slice, 0xa) >> 16) & bit) != 0; }

void backOntoRoad(const AiRoad& road, const AiCar& car, int ahead)
{
    const int lane = car.lane();
    if ((car.category() & 1) && !road.reverse && road.trackId == 6 && car.slice() > 0x126 && car.slice() < 0x169)
    {   // a stretch of one track where the edge is better avoided
        sI(road, kBackScore) -= 40;
        return;
    }
    if (onRoad(road, ahead, lane) || !onRoad(road, car.slice(), lane)) return;
    if (lane < 7) sI(road, kBackScore + 8) += 40;
    else sI(road, kBackScore) += 40;
}

void lanesClosingAhead(const AiRoad& road, const AiCar& car, int ahead)
{
    const int bits[3] = {laneBit(car.lane() - 1), laneBit(car.lane()), laneBit(car.lane() + 1)};
    const int here = car.slice();
    if (ahead == here) return;
    int path[20] = {};
    int n = 1;
    for (; n < 20; ++n)
    {
        path[n] = sliceAhead(road, car, n);
        if (path[n] == ahead) break;
    }
    for (uint32_t k = 0; k < 3; ++k)
    {
        if (!laneOpen(road, here, bits[k]))
        {   // the lane is closed right here: squeeze away from it
            sI(road, kClosingScore + 4 * k) -= 1000;
            sI(road, kSqueeze) = k == 0 ? 1 : k == 2 ? -1 : 0;
            return;
        }
        for (int i = 1; i < n; ++i)
            if (!laneOpen(road, path[i], bits[k])) { sI(road, kClosingScore + 4 * k) -= 65; break; }
    }
}

void roadEdgeScore(const AiRoad& road, const AiCar& car)
{
    const int s = car.slice(), lane = car.lane();
    const int L = road.lanesLeft(s), R = road.lanesRight(s);
    const uint8_t* sl = road.slice(s);
    const int half = int(std::nearbyint(double(car.f(0x114)) * 65536.0));
    const int leftEdge = sliceI(road, s, 0x1c) - L * int32_t(uint32_t(sl[0x17]) << 15);
    const int rightEdge = sliceI(road, s, 0x20) - R * int32_t(uint32_t(sl[0x1b]) << 15);
    if (justOffRoad(road, s, lane - 1))
    {
        sI(road, kEdgeScore) -= 30;
        if (leftEdge < half) sI(road, kEdgeScore) -= 50;
    }
    if (justOffRoad(road, s, lane))
    {
        sI(road, kEdgeScore + 4) -= 30;
        if (lane < 7 ? leftEdge < half : rightEdge < half) sI(road, kEdgeScore + 4) -= 50;
    }
    if (justOffRoad(road, s, lane + 1))
    {
        sI(road, kEdgeScore + 8) -= 30;
        if (rightEdge < half) sI(road, kEdgeScore + 8) -= 50;
    }
    if (offRoad(road, s, lane - 1)) sI(road, kEdgeScore) -= 1000;
    if (offRoad(road, s, lane)) sI(road, kEdgeScore + 4) -= 1000;
    if (offRoad(road, s, lane + 1)) sI(road, kEdgeScore + 8) -= 1000;
}

void hazardScore(const AiRoad& road, const AiCar& car)
{
    if (!road.race.hazards) return;
    for (int i = 0; i < 8; ++i)
    {
        const AiCar h{road.race.hazards + 0x50 * i};
        if (h.i(0) == 0) continue;
        const int d = sliceDelta(road, h.i(0x34), car.slice()) * (againstSliceOrder(road, car) ? 1 : -1);
        if (d <= 0 || d > 5) continue;
        for (uint32_t k = 0; k < 3; ++k)
        {
            if (car.lane() + int(k) - 1 != h.i(0x38)) continue;
            sI(road, kHazardScore + 4 * k) -= 50;
            if (k == 1) car.desiredSpeed() = mulK(car.desiredSpeed(), 0.9);
        }
    }
}

void closingSpeedScore(const AiRoad& road, const AiCar& car)
{
    for (uint32_t k = 0; k < 3; ++k)
    {
        uint8_t* orec = sCar(road, kAhead + 4 * k);
        if (!orec) continue;
        const AiCar o{orec};
        const bool own = sU16(road, kAheadOwn + 2 * k) != 0;
        const int dist = sI(road, kAheadDist + 4 * k);
        if ((car.f(0x7c0) < 0) != (o.f(0x7c0) < 0))
        {   // oncoming: the sooner it meets, the worse
            const float diff = car.f(0x7c0) - o.f(0x7c0);
            if (!(1.0f < std::fabs(diff))) continue;
            const float meet = float(dist * 6 * 65536) * (1.0f / 65536.0f) / diff;
            const int r = int(std::nearbyint(addL(meet * -35.0f * 0.125f, -0.5)));
            int p = -35 - r;
            if (!own) p /= 2;
            if (p < 0) sI(road, kOncomingScore + 4 * k) += p;
            continue;
        }
        const float gap = std::fabs(car.desiredSpeed()) - std::fabs(o.f(0x7c0));
        if (!(0 < gap) || dist >= 10) continue;
        int p = gap < 3.0f ? int(std::nearbyint(addL(mulK(mulK(gap, -5.0), 0.33333333333333331), -0.5))) - 3 : -8;
        p += std::max(dist - 5, 0);
        if (!own) p /= 2;
        if (p < 0) sI(road, kSlowerScore + 4 * k) += p;
    }
}

void sideNeighbourScore(const AiRoad& road)
{
    if (sI(road, kAhead) != 0 && sI(road, kAheadDist) < 2) sI(road, kSideScore) -= 4;
    if (sI(road, kAhead + 8) != 0 && sI(road, kAheadDist + 8) < 2) sI(road, kSideScore + 8) -= 4;
}

void lookAhead(const AiRoad& road, const AiCar& car)
{
    int n = int(std::nearbyint(addL(mulK(mulK(car.trackSpeed(), 2.5), 0.16666666666666666), -0.5)));
    if (n <= 9) n = 9;
    const int ahead = sliceAhead(road, car, n);
    backOntoRoad(road, car, ahead);
    lanesClosingAhead(road, car, ahead);
    roadEdgeScore(road, car);
    if (car.category() & 4) return;
    hazardScore(road, car);
    closingSpeedScore(road, car);
    sideNeighbourScore(road);
}

void chooseLane(const AiRoad& road, const AiCar& car)
{
    int left = 0, own = 0, right = 0;
    for (uint32_t k = 0; k < 14; ++k)
    {
        left += sI(road, kVotes + 12 * k);
        own += sI(road, kVotes + 12 * k + 4);
        right += sI(road, kVotes + 12 * k + 8);
    }
    int lane = car.lane(), best = own;
    if (left > own) { lane = car.lane() - 1; best = left; }
    if (best < right) lane = car.lane() + 1;
    sI(road, kTargetLane) = std::min(std::max(lane, 0), 13);
}

void targetLateral(const AiRoad& road, const AiCar& car)
{
    const int s = car.slice(), t = sI(road, kTargetLane);
    const uint8_t* sl = road.slice(s);
    const float half = car.f(0x114);
    const float wl = float(int32_t(uint32_t(sl[0x17]) << 15)) * (1.0f / 65536.0f), wr = float(int32_t(uint32_t(sl[0x1b]) << 15)) * (1.0f / 65536.0f);
    float& x = car.f(0x7b4);
    if (justOffRoad(road, s, t))
    {   // the lane beside the road: as far out as the car fits
        if (t < 7) { x = wl * float(t - 6); x = x - half; }
        else { x = wr * float(t - 7); x = half + x; }
    }
    else if (t < 7) { x = wl * float(t - 6); x = x - wl * 0.5f; }
    else { x = wr * float(t - 7); x = wr * 0.5f + x; }
    const float hi = float(sliceI(road, s, 0x20)) * (1.0f / 65536.0f) - half;
    if (x > hi) x = hi;
    const float lo = half - float(sliceI(road, s, 0x1c)) * (1.0f / 65536.0f);
    if (x < lo) x = lo;
    if (sI(road, kSqueeze) != 0)
    {
        const int q = (car.aiFlags() & 0x10) ? -sI(road, kSqueeze) : sI(road, kSqueeze);
        x = float(q) * half + x;
    }
}

bool skipTickForRate(int tick, int rate, int id)
{
    const int every = 32 / rate;
    return (tick / 2 + id) % every != 0;
}

bool brainRate(const AiRoad& road, const AiCar& car)
{
    int32_t& st = car.i(0x62c);
    if (st == 2)
    {
        if (car.b(0x620) & 1) return false;
        st = 1;
        return true;
    }
    if (st != 1) st = 1;
    if (car.b(0x620) & 1) { st = 2; return false; }
    return !skipTickForRate(road.race.tick, 8, car.i(0));
}

bool brainGate(const AiRoad& road, const AiCar& car)
{
    if (!brainRate(road, car)) return false;
    const int st = car.i(0x630);
    if (st == 1)
    {   // hidden: traffic and police come back
        if (!hiddenCarReturns(road, car)) return false;
        unhideCar(road, car);
        car.i(0x630) = 2;
        return true;
    }
    if (st == 2)
    {
        if (!trafficLeaves(road, car)) return true;
        hideCar(road, car);
        car.i(0x630) = 1;
        return false;
    }
    car.i(0x630) = 2;
    if (car.b(0x620) & 2)
    {   // a car that starts hidden: parked 100 m above the first slice
        const int32_t off[3] = {0, 100 << 16, 0};
        if (road.placeCar) road.placeCar(car.r, 0, off, road.reverse);
        hideCar(road, car);
        car.i(0x630) = 1;
    }
    return false;
}

void stuckWatchdog(const AiRoad& road, const AiCar& car)
{
    const int tick = road.race.tick;
    if (car.i(0x708) < car.progress() || AiCar{road.record(uint32_t(car.i(0x628)))}.i(0x2c) != 0 || tick <= 0x480 || road.race.catchUp)
    {
        car.i(0x708) = car.progress();
        car.i(0x704) = tick;
        return;
    }
    if (car.i(0x704) + 0x180 >= tick) return;
    car.i(0x704) = tick;
    if (road.resetCar) road.resetCar(car.r);
}

bool slowAfterHit(const AiRoad& road, const AiCar& car)
{
    if (car.i(0x16c) == 0) return false;
    if (road.race.skill == 1 && car.i(0x168) < 0x41700000) return false;   // aggressive drivers mind only hits of 15 and more
    int slow = 0;
    if (double(car.f(0x168)) > 5.0) slow = int(car.f(0x168));
    if (driverStyle(road, car) == 0) slow |= ((road.race.tick >> 5) & 7) == 0 ? 1 : 0;
    if (slow == 0) return false;
    car.desiredSpeed() = mulK(car.desiredSpeed(), 0.9);
    return true;
}

void markFollowed(const AiRoad& road, const AiCar& car)
{
    car.b(0x620) &= 0xdf;
    for (uint8_t* c : road.race.chasers)
        if (AiCar{c}.followed() == road.address(car.r)) { car.b(0x620) |= 0x20; return; }
}

bool driverWaits(const AiRoad& road, const AiCar& car)
{
    return AiCar{road.record(uint32_t(car.i(0x628)))}.i(0x1c) == 2;
}

bool sliceInRange(const AiRoad& road, int slice, int from, int length)
{
    int to = from + length;
    if (length >= 0) { if (to >= road.count) to -= road.count; }
    else if (to < 0) to += road.count;
    const uint32_t s = uint32_t(slice), a = uint32_t(from), b = uint32_t(to);
    if (b >= a) return s >= a && s <= b;
    return s >= a || s <= b;
}

bool policeNear(const AiRoad& road, const AiCar& car)
{
    bool near = false;
    for (uint8_t* p : road.race.police)
    {
        if (!p) continue;
        const AiCar cop{p};
        int reach = road.race.reducedLowSpeedAccel ? 12 : 25;
        if (road.race.raceOptionB && cop.i(0x660) == 0) reach /= 2;
        if (cop.b(0x710) & 0x10) reach = 25;
        near = sliceInRange(road, car.slice(), sliceAhead(road, cop, -reach), 65);
    }
    return near;
}

void resetDrivetrainState(const AiCar& car)
{
    car.b(0x506) = 2; car.b(0x50b) = 2; car.b(0x507) = 0;
    for (int o : {0x2e8, 0x2ec, 0x2f0, 0x2f4, 0x2f8, 0x2fc, 0x4ec, 0x4f0, 0x4f4, 0x4f8, 0x4fc, 0x500, 0x594, 0x5b0, 0x5c0, 0x5c4, 0x2e4}) car.i(o) = 0;
}

void restartStopped(const AiRoad& road, const AiCar& car)
{
    (void)road;
    if (car.w(0x164) != 0 || !(double(car.f(0x10c)) > 0.9)) return;
    car.i(0x64c) = 0;
    resetDrivetrainState(car);
    for (int k = 0; k < 3; ++k) { car.f(0xe4 + 4 * k) = car.f(0xe4 + 4 * k) * 0.5f; }
    for (int k = 0; k < 3; ++k) { car.f(0xa4 + 4 * k) = car.f(0xa4 + 4 * k) * 0.5f; }
    car.b(0x509) = 0xff;
}

void finishedSpeed(const AiRoad& road, const AiCar& car)
{
    const int s = car.slice();
    const bool pastLine = road.reverse ? s < road.count - 20 : s > 20;
    const uint8_t* sl = road.slice(s);
    const int L = road.lanesLeft(s), R = road.lanesRight(s);
    const int leftLimit = -(L * int32_t(uint32_t(sl[0x17]) << 15)), rightLimit = R * int32_t(uint32_t(sl[0x1b]) << 15);
    const float x = car.lateralPosition(), half = car.f(0x114);
    const int a = int(std::nearbyint(double(x - half) * 65536.0)), b = int(std::nearbyint(double(x + half) * 65536.0));
    const bool off = a < leftLimit || a > rightLimit || b < leftLimit || b > rightLimit;
    car.desiredSpeed() = off || pastLine ? 0.0f : 11.0f;
    if (road.reverse) car.b(0x7b3) ^= 0x80;
}

void pullOverSpeed(const AiRoad& road, const AiCar& car)
{
    car.desiredSpeed() = justOffRoad(road, car.slice(), car.lane()) ? 0.0f : 11.0f;
    if (road.reverse) car.b(0x7b3) ^= 0x80;
    if (car.i(0x5f4) != 0) car.b(0x7b3) ^= 0x80;
}

void pullOverScore(const AiRoad& road, const AiCar& car)
{
    if (justOffRoad(road, car.slice(), car.lane())) sI(road, kVotes + 0x28) += 150;
    else if (car.lane() < 7) sI(road, kVotes + 0x24) += 150;
    else sI(road, kVotes + 0x2c) += 150;
}

void restartBrain(const AiRoad& road, const AiCar& car)
{
    car.i(0x6e0) = 1;
    AiCar{road.record(uint32_t(car.i(0x628)))}.i(0x1c) = 0;
    if ((car.b(0x621) & 0x40) && road.resetCar) road.resetCar(car.r);
}

namespace {
void steerTarget(const AiRoad& road, const AiCar& car) { chooseLane(road, car); targetLateral(road, car); }

void waitOrFinish(const AiRoad& road, const AiCar& car, bool longerWait)
{
    if (driverWaits(road, car))
    {
        car.i(0x6e0) = 5;
        car.i(0x6ec) = road.race.tick + 0x140;
        if (longerWait && (car.b(0x621) & 0x40)) car.i(0x6ec) += 0x140;
    }
    if ((car.category() & 1) && (car.i(0x2c4) == 3 || car.i(0x2c4) == 4)) car.i(0x6e0) = 4;
}
}

void brain(const AiRoad& road, const AiCar& car)
{
    if (!brainGate(road, car)) return;
    car.b(0x621) &= 0x7f;
    const uint32_t state = uint32_t(car.i(0x6e0));
    const int tick = road.race.tick;
    AiCar driver{road.record(uint32_t(car.i(0x628)))};
    switch (state > 7 ? 0u : state)
    {
    case 0:
        car.i(0x6e0) = 1;
        car.f(0x700) = mulK(addL(perf(road, car).f(0x1cc), -67.0545), 0.045774224105044226);   // how much faster than 67 m/s the car can go
        [[fallthrough]];
    case 1:   // racing
        stuckWatchdog(road, car);
        if (slowAfterHit(road, car)) return;
        prepareBrainScratch(road, car);
        markFollowed(road, car);
        desiredSpeed(road, car);
        blockedAhead(road, car);
        followSpeedAhead(road, car);
        laneSpeedScore(road, car);
        watchFollowed(road, car);
        laneTrafficScore(road, car);
        racingLineScore(road, car);
        humanBehindScore(road, car);
        lookAhead(road, car);
        keepLaneBonus(road);
        steerTarget(road, car);
        waitOrFinish(road, car, true);
        if (policeNear(road, car)) car.i(0x6e0) = 2;
        return;
    case 2:   // police near: no passing games
        stuckWatchdog(road, car);
        if (slowAfterHit(road, car)) return;
        prepareBrainScratch(road, car);
        markFollowed(road, car);
        desiredSpeed(road, car);
        laneTrafficScore(road, car);
        lookAhead(road, car);
        keepLaneBonus(road);
        steerTarget(road, car);
        waitOrFinish(road, car, false);
        if (!policeNear(road, car)) car.i(0x6e0) = 1;
        return;
    case 3:
        if (road.unportedBrain) road.unportedBrain(car.r);
        return;
    case 4:   // finished
        finishedSpeed(road, car);
        prepareBrainScratch(road, car);
        steerTarget(road, car);
        break;
    case 5:   // the driver waits: pull over, then restart when stopped (the votes are not cleared here)
        laneSpan(road, car);
        pullOverSpeed(road, car);
        pullOverScore(road, car);
        steerTarget(road, car);
        if (car.w(0x164) != 0 || !(double(car.f(0x10c)) > 0.9)) break;
        if (!(car.trackSpeed() < 3.0f) && tick <= car.i(0x6ec)) break;
        if (road.race.restartCounts)
        {
            int32_t& n = road.race.restartCounts[5 * car.slot()];
            n = std::min(n + 1, 5);
        }
        if (driver.i(0x2c) != 0) { car.i(0x6e0) = 6; break; }
        restartBrain(road, car);
        break;
    case 6:   // stopped
        car.desiredSpeed() = 0;
        restartStopped(road, car);
        if (!driverWaits(road, car)) car.i(0x6e0) = 1;
        if (driver.i(0x2c) == 0) restartBrain(road, car);
        break;
    default:
        break;
    }
    car.i(0x704) = tick;
}

void initSlotTable(const AiRoad& road, const AiCar& car)
{
    if ((car.category() & 4) || !road.race.restartCounts) return;
    int32_t* t = road.race.restartCounts + 5 * car.slot();
    const float k = 0.939999998f;
    std::memcpy(&t[-1], &k, 4);
    t[0] = 0;
    int hits = 15, length = 60, style;
    switch (originalData().driverPace[driverIndex(road, car)])
    {
    case 0: length = 0x40; style = 5; hits = 110; break;
    case 1: length = 0x60; style = 4; hits = 100; break;
    case 3: length = 0x80; style = 1; hits = 20; break;
    case 4: length = 0x80; style = 1; break;
    case 5: length = 0xc0; style = 1; hits = 10; break;
    default: length = 0x60; style = 3; hits = 60; break;
    }
    t[1] = hits;
    t[2] = length;
    if (road.race.skill == 1) style -= 1;
    t[3] = style;
}

void objectHitReaction(const AiRoad& road, const AiCar& car)
{
    if ((car.i(0x168) & 0x7fffffff) == 0 || !(double(car.trackSpeed()) < 10.0)) return;
    setBacking(road, car, 2, 0x80);
}

void wallHitReaction(const AiRoad& road, const AiCar& car, const float* wallNormal)
{
    if ((car.i(0x168) & 0x7fffffff) == 0 || !(double(car.trackSpeed()) < 10.0)) return;
    if (!(double(dotX(car.v(0xd8), wallNormal)) < -0.5)) return;   // the wall is ahead
    setBacking(road, car, 2, 0x80);
}

void carHitReaction(const AiRoad& road, const AiCar& car)
{
    uint8_t* otherRec = road.record(uint32_t(car.i(0x16c)));
    if (!otherRec) return;
    const AiCar other{otherRec};
    const AiRace& race = road.race;
    if ((other.category() & 1) && (car.category() & 0x20) && car.i(0x168) > 0x40000000 && road.unportedPoliceHit) road.unportedPoliceHit(car.r, otherRec);
    if (!race.demo && car.i(0x6e4) <= 0 && (other.category() & 4) && (car.category() & 8) && !(other.category() & 0x20) && race.skill == 1
        && !farAheadOfPlayer(road, car, 100))
    {   // an aggressive driver hit by a human often enough takes revenge: it follows him for a while
        car.i(0x6e4) = 0;
        if (road.address(otherRec) != car.followed()) { car.i(0x6e8) = 0; car.followed() = road.address(otherRec); }
        ++car.i(0x6e8);
        if (race.restartCounts && car.i(0x6e8) > race.restartCounts[5 * car.slot() + 1])
        {
            car.i(0x6e8) = 0;
            car.i(0x6e4) = race.restartCounts[5 * car.slot() + 2];
        }
        if ((other.category() & 8) && (race.gameMode == 1 || race.gameMode == 2)) car.i(0x6e4) = 0;
    }
    if (!(car.category() & 2)) return;
    const int imp = int(std::nearbyint(car.f(0x168)));
    int d;
    if ((other.category() & 0x20) && (other.category() & 4)) d = imp << 4;
    else if (other.category() & 4) d = imp * 2 * 7;
    else d = imp * 7;
    car.i(0x65c) = race.tick + d;
}

int crtRand(const AiRace& race)
{
    if (!race.crtSeed) return 0;
    *race.crtSeed = *race.crtSeed * 0x41c64e6du + 0x3039u;
    return int((*race.crtSeed >> 16) & 0x7fff);
}

void raceStats(const AiRoad& road, const AiCar& car)
{
    const AiRace& race = road.race;
    const AiCar perf = physics::perf(road, car);
    const int statLap = car.i(0x234);
    if (statLap < 8 && car.f(0x4f4) > car.f(0x298 + 4 * uint32_t(statLap)))
    {
        float& top = car.f(0x298 + 4 * uint32_t(statLap));
        if (car.category() & 8)
        {   // a computer racer's top speed is shown a little below its car's maximum
            if (race.playerCount >= 2)
            {
                const float k = float(double(float(car.slot())) * double(0.100000001f));
                const float limit = perf.f(0x1cc) - k;
                top = car.f(0x4f4) > limit ? limit : car.f(0x4f4);
            }
            else
            {
                const float limit = float(double(perf.f(0x1cc)) - double(crtRand(race)) * 1.52587890625e-05 * 3.0);
                top = limit >= car.f(0x4f4) ? car.f(0x4f4) : float(double(perf.f(0x1cc)) - double(crtRand(race)) * 1.52587890625e-05 * 3.0);
            }
        }
        else
            top = car.f(0x4f4);
        if (top > car.f(0x2b8)) car.f(0x2b8) = top;
    }
    if ((car.category() & 1) && car.i(0x204) != car.i(0x234) && car.i(0x2c4) != 3)
    {   // a lap is done: its time, the gap to the leader's time of that lap
        const uint32_t at = 0x240 + 4 * uint32_t(car.i(0x234));
        car.i(at) = race.tick - car.i(0x238);
        car.i(0x238) = race.tick;
        int leaderTime = 0;
        for (uint8_t* o : race.cars)
            if (AiCar{o}.i(0x2bc) == 1) leaderTime = AiCar{o}.i(at);
        car.i(0x23c) = car.i(at) - leaderTime;
        car.i(0x234) = car.i(0x204);
        if (car.i(0x204) == race.laps && !(car.category() & 0x80) && car.i(0x2c4) != 4)
        {   // finished
            car.i(0x228) = race.tick;
            car.i(0x2c4) = 3;
            car.i(0x238) -= 0x200;
            car.i(0x224) = race.laps * road.count;
        }
    }
    if ((car.category() & 0x20) && (car.category() & 4) && race.arrestsToWin == car.i(0x2cc) && car.i(0x2c4) != 3)
    {
        car.i(0x224) = 0;
        car.i(0x2c4) = 3;
        car.i(0x228) = race.tick;
        car.i(0x238) = race.tick;
    }
    if (car.i(0x1c) != car.i(0x22c))
    {
        car.i(0x22c) = car.i(0x1c);
        if (car.i(0x2c4) != 3 && car.i(0x2c4) != 4)
        {
            car.i(0x228) = race.tick;
            const int s = road.reverse ? road.count - car.i(0x22c) : car.i(0x22c);
            car.i(0x224) = (car.i(0x234) - car.i(0x208)) * road.count + s;
        }
    }
}

namespace {
/* the ranking's comparison: > 0 when b goes before a. Finished racers first by their finish time, then by progress and the tick it was reached */
int rankCompare(const AiCar& a, const AiCar& b)
{
    const bool aDone = (a.category() & 1) && a.i(0x2c4) == 3, bDone = (b.category() & 1) && b.i(0x2c4) == 3;
    if (aDone && bDone) return b.i(0x238) > a.i(0x238) ? -1 : 1;
    if (aDone) return -1;
    if (bDone) return 1;
    if (a.i(0x224) > b.i(0x224)) return -1;
    if (a.i(0x224) != b.i(0x224)) return 1;
    return b.i(0x228) > a.i(0x228) ? -1 : 1;
}
}

void rankCars(const AiRoad& road)
{
    const AiRace& race = road.race;
    std::vector<uint8_t*> list;
    for (uint8_t* c : race.racers) AiCar{c}.i(0x2bc) = 0;
    for (uint8_t* c : race.racers)
    {
        const AiCar r{c};
        if (r.category() & 0x80) continue;
        if ((r.category() & 1) && r.i(0x2c4) == 4) continue;
        if ((r.category() & 4) && race.playerCount > 1 && race.retired && race.retired[r.slot()]) continue;
        list.push_back(c);
    }
    // the C library's qsort: below 16 elements a shell sort with the gaps 3 and 1 (the gap 3 pass sorts only the elements 0, 3, 6, ...)
    const size_t n = list.size();
    if (n > 1)
        for (size_t gap = 3; gap >= 1; gap -= 2)
        {
            for (size_t i = gap; i < n; i += gap)
                for (size_t j = i; j > 0 && rankCompare(AiCar{list[j - gap]}, AiCar{list[j]}) > 0; j -= gap)
                    std::swap(list[j - gap], list[j]);
            if (gap == 1) break;
        }
    for (size_t k = 0; k < n; ++k) AiCar{list[k]}.i(0x2bc) = int(k + 1);
}

std::vector<int> pickDrivers(int32_t raceSeed, int firstIndex, int count) { return pickLeastUsed(raceSeed, firstIndex, count, 7); }

std::vector<int> pickLeastUsed(int32_t raceSeed, int firstIndex, int count, int kDrivers)
{
    if (kDrivers <= 0) return std::vector<int>(size_t(std::max(count, 0)), 0);
    std::vector<uint8_t> used(size_t(kDrivers), 0);   // cleared once per race setup
    std::vector<int> out;
    for (int k = 0; k < count; ++k)
    {
        const int at = int((int64_t(raceSeed) + firstIndex + k) % 256);   // a signed remainder, as the original's idiv
        int h = originalData().shuffle[at & 255] % kDrivers;
        const int start = h;
        int level = 0;
        while (used[h] > level)
        {
            h = (h + 1) % kDrivers;
            if (h == start) ++level;
        }
        ++used[h];
        out.push_back(h);
    }
    return out;
}

void sortCars(AiRoad& road)
{
    AiRace& race = road.race;
    auto insertion = [](std::vector<uint8_t*>& v, uint32_t key) {
        for (size_t i = 1; i < v.size(); ++i)
        {
            uint8_t* c = v[i];
            const int32_t k = AiCar{c}.i(key);
            size_t j = i;
            for (; j > 0 && k < AiCar{v[j - 1]}.i(key); --j) v[j] = v[j - 1];
            v[j] = c;
        }
    };
    insertion(race.bySlice, 0x1c);
    if (road.reverse) std::reverse(race.bySlice.begin(), race.bySlice.end());
    for (size_t k = 0; k < race.bySlice.size(); ++k) AiCar{race.bySlice[k]}.i(0x1fc) = int(k);
    insertion(race.byProgress, 8);
}

uint32_t smallRandom(const AiRace& race)
{
    if (!race.randomState) return 0;
    const uint32_t x = *race.randomState * race.randomMultiplier;
    if (race.randomLast) *race.randomLast = x;
    *race.randomState = x & 0xffff;
    return (x & 0xffff00) >> 8;
}

int trafficHideTicks(const AiRoad& road)
{
    int t = road.tuning[size_t(std::min(std::max(road.trackId, 0), 8))].hideTicks;
    if (road.race.reducedLowSpeedAccel) t += 200;
    if (road.race.raceOptionB) t += 400;
    return t;
}

void hideCar(const AiRoad& road, const AiCar& car)
{
    car.i(0x6d8) = road.race.cars.empty() ? 0 : int32_t(road.address(road.race.cars[0]));
    const uint32_t r = smallRandom(road.race);
    car.i(0x650) = int32_t(((uint32_t(trafficHideTicks(road)) * r) >> 16) + 1);
    car.b(0x89) = 0;
    if (road.race.hiddenCount) ++*road.race.hiddenCount;
    car.b(0x620) |= 4;
}

void unhideCar(const AiRoad& road, const AiCar& car)
{
    if (road.race.hiddenCount) --*road.race.hiddenCount;
    car.b(0x620) &= 0xfb;
    car.b(0x89) = 1;
    if (car.category() & 0x10) placeTraffic(road, car);
    if ((car.category() & 0x20) && road.unportedPoliceUnhide) road.unportedPoliceUnhide(car.r);
}

bool nearHuman(const float* pos, const AiCar* human)
{
    if (!human) return false;
    const float* o = human->v(0x98);
    const float dz = std::fabs(pos[2] - o[2]), dx = std::fabs(pos[0] - o[0]);
    const float d = dx <= dz ? dx * 0.25f + dz : dz * 0.25f + dx;
    return d <= 366.f;
}

uint8_t* humanNearPoint(const AiRoad& road, const float* pos)
{
    for (uint8_t* h : road.race.humans)
    {
        const AiCar hc{h};
        if (nearHuman(pos, &hc)) return h;
    }
    return nullptr;
}

uint8_t* humanNearSlice(const AiRoad& road, int slice)
{
    for (uint8_t* h : road.race.humans)
    {
        int d = sliceDelta(road, AiCar{h}.slice(), slice);
        if (d <= 0) d = -d;
        if (d < 50) return h;
    }
    return nullptr;
}

bool trafficMayReturn(const AiRoad& road, const AiCar& car)
{
    if (road.race.tick < 0x780) return false;
    if (car.i(0x650) <= 0) { car.i(0x650) = 2; return false; }
    if (--car.i(0x650) != 0) return false;
    const int onRoad = int(road.race.traffic.size()) - (road.race.hiddenCount ? *road.race.hiddenCount : 0);
    return onRoad < road.tuning[size_t(std::min(std::max(road.trackId, 0), 8))].maxTraffic;
}

bool hiddenCarReturns(const AiRoad& road, const AiCar& car)
{
    if (car.category() & 0x10) return trafficMayReturn(road, car);
    if (car.category() & 0x20) return road.unportedPoliceSpawn ? road.unportedPoliceSpawn(car.r) : false;
    return false;
}

bool trafficLeaves(const AiRoad& road, const AiCar& car)
{
    if (!(car.b(0x620) & 2) || !(car.category() & 0x10)) return false;
    float pos[3];
    std::memcpy(pos, car.v(0x98), sizeof(pos));
    uint8_t* watcher = car.i(0x6d8) ? road.record(uint32_t(car.i(0x6d8))) : nullptr;
    const AiCar w{watcher};
    if (watcher && nearHuman(pos, &w)) return false;
    uint8_t* h = humanNearPoint(road, pos);
    car.i(0x6d8) = int32_t(h ? road.address(h) : 0);
    return h == nullptr;
}

uint8_t* leastWatchedHuman(const AiRoad& road)
{
    const AiRace& race = road.race;
    uint8_t* best = race.cars.empty() ? nullptr : race.cars[0];
    int fewest = 10000;
    for (uint8_t* h : race.humans)
    {
        int n = 0;
        for (uint8_t* t : race.traffic)
            if (!(AiCar{t}.b(0x620) & 4) && uint32_t(AiCar{t}.i(0x6d8)) == road.address(h)) ++n;
        if (n < fewest) { fewest = n; best = h; }
    }
    return best;
}

void trafficSpawnSlice(const AiRoad& road, const AiCar& car)
{
    uint8_t* refRec = car.i(0x6d8) ? road.record(uint32_t(car.i(0x6d8))) : nullptr;
    int dir = 1;
    const bool oncoming = (car.aiFlags() & 0x10) != 0;
    if (refRec)
    {
        const AiCar ref{refRec};
        const bool slow = !(double(ref.trackSpeed()) > 13.4109);
        if (ref.i(0x5f4) != 0) dir = oncoming && slow ? 1 : -1;
        else dir = oncoming || !slow ? 1 : -1;
    }
    else return;   // the original would read through a null pointer here
    const AiCar ref{refRec};
    int k = 61 * dir, slice;
    do
    {
        slice = sliceAhead(road, ref, k);
        k += 20 * dir;
    } while (humanNearSlice(road, slice));
    car.i(0x1c) = slice;
}

void trafficSpeed(const AiRoad& road, const AiCar& car)
{
    float v = sectionSpeed(road, car.slice()) + 1.0f;
    const float cap = 40.f;
    if (v > cap) v = cap;
    car.f(0x7b0) = v;
    if (road.reverse) car.b(0x7b3) ^= 0x80;
    if (car.aiFlags() & 0x10) car.b(0x7b3) ^= 0x80;
}

void gridPlace(const AiRoad& road, int index, int racers, int& slice, int32_t offset[3])
{
    slice = road.reverse ? (racers - 1 - index) * 3 + 1 : index * 3 + 1;
    int odd = index & 1;
    if (road.reverse) odd = !odd;
    bool rightOnly;
    if (road.trackId < 11)
        rightOnly = road.trackId >= 0 && road.trackId < 9 && road.tuning[size_t(road.trackId)].c != 0;
    else
        rightOnly = (road.slice(1)[0x13] & 0xf) == 0;
    const uint8_t* sl = road.slice(slice);
    const int32_t wr = int32_t(uint32_t(sl[0x1b]) << 15), wl = int32_t(uint32_t(sl[0x17]) << 15);
    int32_t x;
    if (rightOnly)
    {   // both columns on the right half of the road
        const int32_t base = int32_t((sl[0x13] & 0xf) / 2) * wr;
        x = odd ? base + wr / 2 : base - wr / 2;
    }
    else x = odd ? wr / 2 : -wl / 2;   // one column in each half
    offset[0] = x; offset[1] = 0x8000; offset[2] = 0;
}

int stoppedTrafficCount(const AiRoad& road)
{
    int n = 0;
    for (uint8_t* t : road.race.traffic)
    {
        const AiCar o{t};
        if (!(o.b(0x620) & 4) && o.i(0x6dc) == 4) ++n;
    }
    return n;
}

bool policeStopNear(const AiRoad& road, const AiCar& car, int margin)
{
    const int reach = 2 * stoppedTrafficCount(road) + margin + 0x16;
    for (uint8_t* p : road.race.chasers)
    {
        const AiCar c{p};
        if (c.i(0x734) == 0 && !(c.b(0x710) & 0x10)) continue;
        if (std::abs(sliceDelta(road, c.slice(), car.slice())) < reach) return true;
    }
    return false;
}

void trafficVotesTimesTen(const AiRoad& road)
{
    for (uint32_t k = 0; k < 3; ++k) sI(road, kVotes + 4 * k) *= 10;
}

void trafficPass(const AiRoad& road, const AiCar& car)
{
    if (car.b(0x620) & 8) { passTimer(road, car); return; }
    if (!(car.b(0x621) & 0x10)) return;
    if (uint8_t* orec = sCar(road, kAhead + 4); orec && sI(road, kAheadDist + 4) == 7)
    {   // a human coming the other way seven slices ahead: make room, honk when it is fast
        const AiCar o{orec};
        if ((car.f(0x7c0) < 0) != (o.f(0x7c0) < 0) && (o.category() & 4))
        {
            const float diff = car.f(0x7c0) - o.f(0x7c0);
            if (std::fabs(diff) > 20.0f) startPass(road, car);
            if (std::fabs(diff) > 23.0f) honk(road, car, 1, 0x64, 8);
        }
    }
    if (sI(road, kPoliceBehind) == 0) return;
    for (uint32_t k = 0; k < 3; ++k)
        if (uint8_t* orec = sCar(road, kAhead + 4 * k); orec && (AiCar{orec}.category() & 4)) { startPass(road, car); return; }
}

void trafficFollow(const AiRoad& road, const AiCar& car)
{
    uint8_t* orec = sCar(road, kAhead + 4);
    if (!orec) return;
    const AiCar o{orec};
    float& want = car.f(0x7b0);
    if ((car.f(0x7c0) < 0) != (o.f(0x7c0) < 0)) { want = mulK(want, 0.4); return; }
    if (!(std::fabs(want) - o.f(0x7c4) > 0)) return;
    int n = std::abs(int(std::lrint(addL(mulK(o.f(0x7c0), 0.579374276), -0.5))));
    if (n < 4) n = 4;
    const int dist = sI(road, kAheadDist + 4);
    if (n < dist || o.f(0x7c4) < 3.0f) return;
    const float d = float(double(n - dist) * 10.0 / double(n));   // the closer, the slower than the car ahead
    want = want > 0 ? o.f(0x7c0) - d : o.f(0x7c0) + d;
}

void trafficSlow(const AiRoad& road, const AiCar& car)
{
    float& want = car.f(0x7b0);
    want = 6.70545006f;   // 0x40d6930c, 15 mph
    if (want > 40.0f) want = 40.0f;
    if (road.reverse) car.b(0x7b3) ^= 0x80;
    if (car.aiFlags() & 0x10) car.b(0x7b3) ^= 0x80;
}

void trafficPullOutward(const AiRoad& road, const AiCar& car)
{
    const uint8_t* sl = road.slice(car.slice());
    const int lane = car.lane();
    if (6 - ((sl[0x13] >> 4) & 0xf) > lane || (sl[0x13] & 0xf) + 7 < lane) sI(road, kVotes + 0x28) += 100;
    else if (lane < 7) sI(road, kVotes + 0x24) += 100;
    else sI(road, kVotes + 0x2c) += 100;
}

bool trafficOffRoadSide(const AiRoad& road, const AiCar& car)
{
    const int x = int(std::lrint(double(car.lateralPosition()) * 65536.0));
    const uint8_t* sl = road.slice(car.slice());
    if (x < 0x10000 - int((sl[0x13] >> 4) & 0xf) * int(uint32_t(sl[0x17]) << 15)) return true;
    return x > int(sl[0x13] & 0xf) * int(uint32_t(sl[0x1b]) << 15) - 0x10000;
}

void trafficBrain(const AiRoad& road, const AiCar& car)
{
    if (!brainGate(road, car)) return;
    int32_t& state = car.i(0x6dc);
    switch (uint32_t(state) > 5 ? 0u : uint32_t(state))
    {
    case 0:
        state = 1;
        [[fallthrough]];
    case 1:   // driving in its lane
        trafficSpeed(road, car);
        prepareBrainScratch(road, car);
        trafficVotesTimesTen(road);
        trafficPass(road, car);
        trafficFollow(road, car);
        lookAhead(road, car);
        steerTarget(road, car);
        if (policeStopNear(road, car, 0)) state = 3;
        return;
    case 3:   // police at work ahead: slow, to the side of the road
        prepareBrainScratch(road, car);
        trafficSlow(road, car);
        trafficPullOutward(road, car);
        hazardScore(road, car);
        closingSpeedScore(road, car);
        sideNeighbourScore(road);
        steerTarget(road, car);
        if (!policeStopNear(road, car, 2)) state = 1;
        else if (trafficOffRoadSide(road, car)) state = 4;
        return;
    case 4:   // stopped at the side
        car.f(0x7b0) = 0;
        restartStopped(road, car);
        if (!policeStopNear(road, car, 2)) state = 1;
        return;
    default:
        return;
    }
}

void trafficLane(const AiRoad& road, const AiCar& car)
{
    const AiRace& race = road.race;
    const int s = car.slice();
    const uint8_t* rec = road.slice(s);
    const int on = (car.aiFlags() & 0x10) ? 1 : 0;
    const int rule = sideRule(road);
    const int rev = road.reverse ? 1 : 0;
    auto draw = [&race] {   // the generator without the last product
        if (!race.randomState) return 0u;
        const uint32_t x = *race.randomState * race.randomMultiplier;
        *race.randomState = x & 0xffff;
        return (x & 0xffff00) >> 8;
    };
    float lateral;
    if (((1 - on) ^ rev) != 0 && rule == 1 ? true : ((on ^ rev) != 0 && rule == -1))
    {   // the lanes on the left
        const double w = double(int(rec[0x1b]) << 15) * 1.52587890625e-05;
        const uint32_t n = (((rec[0x13] & 0xfu) * draw()) >> 16) + 1;
        lateral = float(double(n) * w - w * 0.5);
    }
    else
    {
        const double w = double(int(rec[0x17]) << 15) * 1.52587890625e-05;
        const uint32_t n = ((((rec[0x13] >> 4) & 0xfu) * draw()) >> 16) + 1;
        lateral = float(-w * double(n) + w * 0.5);
    }
    car.f(0x7b4) = lateral;
    {
        const uint32_t x = race.randomState ? *race.randomState * race.randomMultiplier : 0;
        if (race.randomState) *race.randomState = x & 0xffff;
        static const float jitter[4] = {-0.600000024f, -0.200000003f, 0.300000012f, 1.20000005f};
        car.f(0x654) = jitter[(((x & 0xffff00) >> 8) << 2) >> 16];
        if (race.randomLast) *race.randomLast = x;
    }
    car.f(0x7b4) = car.f(0x654) + car.f(0x7b4);
    trafficSpeed(road, car);
    car.f(0x7c0) = car.f(0x7b0);
    car.f(0x7c4) = std::fabs(car.f(0x7c0));
    trafficPutOnRoad(road, car);
}

void trafficPutOnRoad(const AiRoad& road, const AiCar& car)
{
    const bool backwards = (road.reverse ? 1 : 0) ^ ((car.aiFlags() & 0x10) ? 1 : 0);
    const int32_t off[3] = {int32_t(std::lrint(double(car.f(0x7b4)) * 65536.0)), 0x10000, 0};
    if (road.placeCar) road.placeCar(car.r, car.slice(), off, backwards);
    const float speed = car.f(0x7c4);
    for (int k = 0; k < 3; ++k) car.velocity()[k] = car.f(0xd8 + 4 * uint32_t(k)) * speed;
    for (int k = 0; k < 3; ++k) car.angularVelocity()[k] = 0;
    car.w(0x164) = 0;
    car.f(0x5c0) = 0; car.f(0x5c4) = 0;
    car.i(0x64c) = 0;
}

void placeTraffic(const AiRoad& road, const AiCar& car)
{
    const uint32_t r = smallRandom(road.race);
    const uint32_t pct = (r * 100) >> 16;
    if (pct > 0x45 || road.race.noOncoming) car.b(0x621) &= 0xef;
    else car.b(0x621) |= 0x10;
    uint8_t* ref = road.race.humans.size() > 1 ? leastWatchedHuman(road) : road.race.leader;
    car.i(0x6d8) = int32_t(ref ? road.address(ref) : 0);
    trafficSpawnSlice(road, car);
    trafficLane(road, car);
}

} // namespace lib4speed::physics
