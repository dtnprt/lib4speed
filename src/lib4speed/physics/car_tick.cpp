#include "x87.h"
#include "car_tick.h"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace lib4speed::physics {

namespace {
inline int32_t bits(float v) { int32_t i; std::memcpy(&i, &v, 4); return i; }
inline float fromBits(uint32_t b) { float f; std::memcpy(&f, &b, 4); return f; }
inline float absf(float v) { return std::fabs(v); }
constexpr float kDt = 0.03125f;   // 1/32 s

// out = (v0*m0 + v1*m3) + v2*m6, (v0*m1 + v1*m4) + v2*m7, (v0*m2 + v1*m5) + v2*m8: each product and sum rounded to single precision
void mul3(const float m[9], const float v[3], float out[3])
{
    for (int i = 0; i < 3; ++i)
    {
        const float a = v[0] * m[i];
        const float b = v[1] * m[3 + i];
        const float c = v[2] * m[6 + i];
        out[i] = (a + b) + c;
    }
}

// the original's transposed copy of the orientation matrix
void transpose(const float m[9], float r[9])
{
    r[0] = m[0]; r[4] = m[4]; r[8] = m[8];
    r[1] = m[3]; r[2] = m[6]; r[5] = m[7];
    r[3] = m[1]; r[6] = m[2]; r[7] = m[5];
}
} // namespace

float hypotApprox(float a, float b)
{
    // big and small of the two (stored as floats), then an octagon approximation with the factors 0.088, 0.186, 0.287, 0.374
    float big, small;
    if (a > b) { big = a; small = b; }
    else { big = b; small = a; }
    const double bigD = double(big), smallD = double(small);
    auto fl = [](double v) { return double(float(v)); };
    if (!(fl(bigD * 0.25) <= smallD))
        return float(fl(smallD * 0.088) + bigD);
    if (!(fl(bigD * 0.5) <= smallD))
        return float(fl(smallD * 0.186) + bigD);
    if (!(fl(bigD * 0.75) <= smallD))
        return float(fl(smallD * 0.287) + bigD);
    return float(fl(smallD * 0.374) + bigD);
}

float yawTorqueTerm(const CarParams& p, const CarState& c, const CarWorld& w)
{
    float m = 0.f;
    if (w.airborne == 0)
    {
        const float yaw = absf(c.angularVelocity[1]);
        m = -((yaw * 32.0f) * (p.massA * p.massB));
        const float speed = absf(c.planarSpeed);
        const float lin = speed * 0.0125000002f + -0.25f;
        const double f = double(lin) >= 0.1 ? double(lin) : 0.1;
        float k = float(f);
        k = bits(k) <= bits(1.0f) ? k : 1.0f;
        m = m * k;
        if (c.pedalGear.selector.state == 0)
            m = m * 0.5f;
    }
    return -m;
}

void wheelLoads(const CarParams& p, const CarWorld& w, CarState& c)
{
    float k = w.contact;
    if (bits(k) > bits(1.0f))
        k = 1.0f;
    else if (bits(k) < bits(0.75f))
        k = 0.75f;
    for (int i = 0; i < 4; ++i)
        c.wheelLoad[size_t(i)] = k;
    const bool arcade = p.arcadeRace != 0 || (p.raceOptionFlags & 1) != 0;
    for (int i = 0; i < 4; ++i)
    {
        const float s = w.wheelSurfaceGrip[size_t(i)];
        float& load = c.wheelLoad[size_t(i)];
        if (w.surface == 2)
        {
            double t = double(mulK(float(double(s * k) * 0.25), 0.8));
            load = float(t + double(load));
            load = s * load;
        }
        else if (w.surface == 1)
        {
            double t = double(mulK(float(double(s * k) * 0.25), 0.85));
            load = float(t + double(load));
            load = s * load;
        }
        else
        {
            load = ((s * k) * 0.25f) + load;
            load = s * load;
        }
        if (arcade)
            load = load * 1.40999997f;
    }
    const float vz = c.localVelocity[2];
    if (p.nfs4WheelGrip)
    {   // NFS4 car_wheel_loads: one factor k for all wheels
        float k = (1.0f - p.bodyDamage * 0.5f) * p.stiffness;
        if (absf(vz) > 10.0f)
        {
            if (p.arcadeRace != 0)
                k = k * 1.40999997f;
            c.wheelGrip[0] = c.wheelGrip[1] = (vz * k) + 1.0f;
            c.wheelGrip[2] = c.wheelGrip[3] = ((vz * k) * (p.airBrake ? 1.75f : 1.5f)) + 1.0f;
        }
        else
        {
            const float g = p.arcadeRace != 0 ? (k * 1.40999997f) + 1.0f : 1.0f + k;
            for (float& v : c.wheelGrip) v = g;
        }
        return;
    }
    if (bits(absf(vz)) > bits(10.0f))
    {
        float t = p.stiffness;
        if (p.arcadeRace != 0)
            t = t * 1.40999997f;
        c.wheelGrip[0] = (vz * t) + 1.0f;
        c.wheelGrip[1] = (vz * t) + 1.0f;
        const float t2 = p.stiffness * 1.5f;
        c.wheelGrip[3] = (vz * t2) + 1.0f;
        c.wheelGrip[2] = (vz * t2) + 1.0f;
    }
    else if (p.arcadeRace != 0)
    {
        const float g = (p.stiffness * 1.40999997f) + 1.0f;
        for (float& v : c.wheelGrip) v = g;
    }
    else
    {
        const float g = p.stiffness + 1.0f;
        for (float& v : c.wheelGrip) v = g;
    }
}

void stepCar(const CarParams& p, const CarWorld& w, CarState& c)
{
    float R[9];
    transpose(c.matrix, R);
    c.force[0] = c.force[1] = c.force[2] = 0.f;
    Wheel wheel[4] = {};
    // ground table value of this tick
    // (car+0x20c): given by the world
    if (p.tick >= 0x200)
        mul3(R, c.velocity, c.localVelocity);
    else
        c.localVelocity[0] = c.localVelocity[1] = c.localVelocity[2] = 0.f;
    if (w.airborne == 0)
        mul3(R, c.angularVelocity, c.localAngular);
    // slip ratio and signed planar speed
    c.slipRatio = absf(c.localVelocity[2]) > 5.0f ? c.localVelocity[0] / c.localVelocity[2] : 0.f;
    {
        float speed = p.exactPlanarSpeed ? float(std::sqrt(double(c.localVelocity[2]) * double(c.localVelocity[2]) + double(c.localVelocity[0]) * double(c.localVelocity[0])))
                                         : hypotApprox(absf(c.localVelocity[0]), absf(c.localVelocity[2]));
        if (!(0.0f <= c.localVelocity[2]))
            speed = -speed;
        c.planarSpeed = speed;
    }
    const float m58 = (-(c.localVelocity[0] * 32.0f)) * 0.5f;
    const float m54 = (-(c.localVelocity[1] * 32.0f)) * 0.5f;
    const float m50 = (-(c.localVelocity[2] * 32.0f)) * 0.5f;
    const float yawTerm = yawTorqueTerm(p, c, w);
    {
        const float g[3] = {0.f, fromBits(0xc11cf5c3), 0.f};
        mul3(R, g, c.gravityLocal);
    }
    float slipU[4], slipY[4], slipV[4];
    if (w.airborne != 0)
    {
        for (int i = 0; i < 4; ++i) { slipU[i] = 0.f; slipY[i] = 0.f; slipV[i] = 0.f; }
    }
    else
    {
        slipU[0] = slipU[1] = m58 + yawTerm;
        slipU[2] = slipU[3] = m58 - yawTerm;
        for (int i = 0; i < 4; ++i) { slipY[i] = m54; slipV[i] = m50; }
    }
    // pedals, steering and gears
    PedalGearState& pg = c.pedalGear;
    {
        pg.selector.localVelocity[0] = c.localVelocity[0]; pg.selector.localVelocity[1] = c.localVelocity[1];
        pg.forwardSpeed = c.localVelocity[2];
        pg.selector.rpm = c.engine.rpm;
        pg.airborne = w.airborne;
        for (int i = 0; i < 3; ++i) { pg.velocity[i] = c.velocity[i]; pg.angularVelocity[i] = c.angularVelocity[i]; }
        pg.carState = c.carState;
        PedalGearData d = p.pedalGear;
        d.tick = p.tick;
        stepPedalsAndGears(d, pg);
        c.localVelocity[0] = pg.selector.localVelocity[0]; c.localVelocity[1] = pg.selector.localVelocity[1]; c.localVelocity[2] = pg.forwardSpeed;
        for (int i = 0; i < 3; ++i) { c.velocity[i] = pg.velocity[i]; c.angularVelocity[i] = pg.angularVelocity[i]; }
    }
    // countersteer torque and the low speed brake
    AssistState as;
    auto fillAssist = [&]() {
        as.airborne = w.airborne; as.throttleByte = pg.controls.throttle; as.brakeByte = pg.controls.brake; as.throttle01 = pg.controls.throttle01; as.brake01 = pg.controls.brake01;
        as.vx = c.localVelocity[0]; as.vz = c.localVelocity[2]; as.gear = pg.selector.state; as.steer = pg.controls.steer; as.slipRatio = c.slipRatio; as.overRev = pg.overRev;
        as.surface = w.surface; as.clutchSlip = c.engine.clutchSlip;
        for (int i = 0; i < 3; ++i) { as.velocity[i] = c.velocity[i]; as.angularVelocity[i] = c.angularVelocity[i]; }
        as.pitchRoll = c.pitchRoll; as.torqueArm = c.force[2]; as.torqueArm2 = c.force[1];
        as.gripScale = p.gripScale; as.steerScale = p.steerScale; as.driverGrip = p.driverGrip; as.playerCount = p.playerCount; as.gameMode = p.gameMode; as.tilt = c.gravityLocal[2];
        for (int i = 0; i < 4; ++i) as.wheelDamage[i] = p.wheelDamage[i];
    };
    auto storeAssist = [&]() {
        c.localVelocity[0] = as.vx; c.localVelocity[2] = as.vz;
        for (int i = 0; i < 3; ++i) { c.velocity[i] = as.velocity[i]; c.angularVelocity[i] = as.angularVelocity[i]; }
        c.pitchRoll = as.pitchRoll; c.force[2] = as.torqueArm; c.force[1] = as.torqueArm2;
    };
    fillAssist();
    const float steerTorque = steeringTorque(as);
    lowSpeedBrake(as);
    storeAssist();
    // engine and drive force
    float driveForce;
    {
        EngineState& es = c.engine;
        es.gear = pg.selector.state; es.previousGear = pg.previousGear; es.shiftUp = pg.shiftUp; es.shiftTimer = int16_t(pg.shiftTimer); es.overRev = pg.overRev; es.clutchCounter = c.clutchCounter;
        EngineInput in;
        in.throttle01 = pg.controls.throttle01; in.throttleByte = pg.controls.throttle; in.brakeByte = pg.controls.brake; in.requestedGear = pg.selector.requested;
        in.forwardSpeed = c.localVelocity[2]; in.planarSpeed = c.planarSpeed; in.slipRatio = c.slipRatio; in.airborne = w.airborne; in.surface = w.surface;
        EngineData ed = p.engine;
        driveForce = stepEngine(ed, in, es);
        pg.selector.state = es.gear; pg.previousGear = es.previousGear; pg.shiftUp = es.shiftUp; pg.shiftTimer = uint16_t(es.shiftTimer); pg.overRev = es.overRev; c.clutchCounter = es.clutchCounter;
    }
    wheel[0].front = wheel[1].front = 1;
    wheel[2].front = wheel[3].front = 0;
    float demand[4];
    demand[0] = demand[1] = driveForce * p.driveSplitFront;
    demand[2] = demand[3] = driveForce - demand[0];
    const bool frozen = w.airborne != 0 || w.flag524 != 0 || w.flag184 != 0 || !(double(w.contact) >= 0.5);
    if (frozen)
    {
        c.slideRear = 0.f; c.slideFront = c.slideRear;
        for (int i = 0; i < 3; ++i) c.angularAcceleration[i] = 0.f;
        c.acceleration[0] = c.acceleration[2] = 0.f;   // the original leaves acceleration[1] as it is
        return;
    }
    c.carState = 0;
    // brake force
    {
        float m28 = pg.controls.brake01 * p.maxBrake;
        float lim = c.localVelocity[2] * 32.0f;
        lim = 0.0f <= lim ? lim : -lim;
        m28 = m28 <= lim ? m28 : lim;
        if (0.0f < c.localVelocity[2])
            m28 = -m28;
        const float front = pg.overRev != 0 ? (p.brakeBias + 0.0500000007f) * m28 : m28 * p.brakeBias;
        demand[0] = demand[0] + front;
        demand[1] = demand[1] + front;
        demand[3] = (m28 - front) + demand[3];
        demand[2] = (m28 - front) + demand[2];
    }
    wheelLoads(p, w, c);
    // static wheel loads with the weight transfer
    float load[4];
    for (int i = 0; i < 4; ++i)
    {
        load[i] = (-c.gravityLocal[1]) * p.gripScale;
        load[i] = c.wheelLoad[size_t(i)] * load[i];
    }
    if (!(0.0f < load[0] || 0.0f < load[1] || 0.0f < load[2] || 0.0f < load[3]))
        return;
    const float m34 = load[0] * p.weightTransfer;
    const float m30 = load[1] * p.weightTransfer;
    const float m28w = (1.0f - p.weightTransfer) * load[3];
    const float m2cw = (1.0f - p.weightTransfer) * load[2];
    fillAssist();
    pitchRollTerm(as);
    storeAssist();
    wheel[0].limit = (m34 - c.pitchRoll) * c.wheelGrip[0];
    wheel[1].limit = (m30 - c.pitchRoll) * c.wheelGrip[1];
    wheel[3].limit = ((load[3] - m28w) + c.pitchRoll) * c.wheelGrip[3];
    wheel[2].limit = ((load[2] - m2cw) + c.pitchRoll) * c.wheelGrip[2];
    wheel[0].steerTurns = wheel[1].steerTurns = steerTorque;
    wheel[2].steerTurns = wheel[3].steerTurns = 0.f;
    c.slideEvents = 0;
    TyreCar tc;
    for (int i = 0; i < 4; ++i)
    {
        wheel[i].demand = demand[i];
        wheel[i].slipU = slipU[i]; wheel[i].slipV = slipV[i];
        wheel[i].grip = c.wheelGrip[size_t(i)];
        tc.surface = w.surface; tc.throttle01 = pg.controls.throttle01; tc.gear = pg.selector.state; tc.overRev = pg.overRev; tc.forwardSpeed = c.localVelocity[2]; tc.steer = pg.controls.steer;
        tc.slipRatio = c.slipRatio; tc.clutchSlip = c.engine.clutchSlip; tc.slideEvents = c.slideEvents; tc.clutchCounter = c.clutchCounter; tc.slideFront = c.slideFront; tc.slideRear = c.slideRear;
        tc.gripTick = w.gripTick; tc.rpm = c.engine.rpm; tc.gripScale = p.gripScale; tc.limitCap = p.steerScale; tc.absOn = p.absOn; tc.redline = p.engine.redlineRpm;
        tc.driverGrip = p.driverGrip; tc.tick = p.tick; tc.arcadeRace = p.arcadeRace; tc.raceOptionFlags = p.raceOptionFlags; tc.playerCount = p.playerCount; tc.gameMode = p.gameMode; tc.understeer = p.understeer; tc.keepRearSlideOverRev = p.keepRearSlideOverRev; tc.nfs4Friction = p.nfs4Friction; tc.gripLoss = p.gripLoss; tc.slideCapValue = p.slideCapValue;
        wheelForce(tc, wheel[i]);
        c.slideEvents = tc.slideEvents; c.clutchCounter = tc.clutchCounter; c.slideFront = tc.slideFront; c.slideRear = tc.slideRear;
    }
    const float up = c.matrix[4];
    for (int i = 0; i < 4; ++i)
    {
        wheel[i].forceX = up * wheel[i].forceX;
        wheel[i].forceZ = up * wheel[i].forceZ;
    }
    c.slideFront = (2.0f - up) * c.slideFront;
    c.slideRear = (2.0f - up) * c.slideRear;
    c.force[2] = ((wheel[0].forceZ + wheel[1].forceZ) * 0.5f) + ((wheel[3].forceZ + wheel[2].forceZ) * 0.5f);
    c.force[0] = ((wheel[0].forceX + wheel[1].forceX) * 0.5f) + ((wheel[3].forceX + wheel[2].forceX) * 0.5f);
    fillAssist();
    torqueArmScale(as);
    storeAssist();
    {
        const float lean = (-c.gravityLocal[2]) * 0.100000001f;
        c.pitchRoll = (c.force[2] * p.rollFactor) + lean;
    }
    mul3(c.matrix, c.force, c.acceleration);
    for (int i = 0; i < 3; ++i)
        c.velocity[i] = (c.acceleration[i] * kDt) + c.velocity[i];
    fillAssist();
    standstillTurnStop(as);
    storeAssist();
    mul3(R, c.velocity, c.localVelocity);
    fillAssist();
    lateralDamping(as);
    storeAssist();
    fillAssist();
    overRevDrag(as);
    storeAssist();
    mul3(c.matrix, c.localVelocity, c.velocity);
    // body rotation
    {
        float t = ((wheel[0].forceX + wheel[1].forceX) * 0.5f) - ((wheel[3].forceX + wheel[2].forceX) * 0.5f);
        t = (((p.massA * p.massB) * p.yawTorqueScale) * kDt) * t;   // * 1 is exact: NFS3 unchanged
        const float v[3] = {0.f, t, 0.f};
        mul3(c.matrix, v, c.angularAcceleration);
    }
    for (int i = 0; i < 3; ++i)
        c.angularVelocity[i] = (c.angularAcceleration[i] * kDt) + c.angularVelocity[i];
    mul3(R, c.angularVelocity, c.localAngular);
    {
        BodyStability b;
        b.throttle01 = pg.controls.throttle01; b.brake01 = pg.controls.brake01; b.steer = pg.controls.steer;
        b.vx = c.localVelocity[0]; b.vy = c.localVelocity[1]; b.vz = c.localVelocity[2]; b.slipRatio = c.slipRatio; b.gear = pg.selector.state; b.yawFactor = p.yawFactor;
        b.yawRate = c.localAngular[1];
        for (int i = 0; i < 3; ++i) b.worldVelocity[i] = c.velocity[i];
        stabilizeBody(b);
        c.localAngular[1] = b.yawRate;
        for (int i = 0; i < 3; ++i) c.velocity[i] = b.worldVelocity[i];
    }
    mul3(c.matrix, c.localAngular, c.angularVelocity);
    fillAssist();
    neutralDamping(as);
    storeAssist();
}

} // namespace lib4speed::physics
