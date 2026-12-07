#include "car_memory.h"

#include <cstdio>

namespace lib4speed::physics {

void loadCar(const GameMemory& m, uint32_t car, CarParams& p, CarWorld& w, CarState& c, const SurfaceIndexFn& surfaceIndex)
{
    const uint32_t perf = m.u32(car + 0x528), drv = m.u32(car + 0x220);
    EngineData& d = p.engine;
    d.idleRpm = m.i32(perf + 0x1c0); d.redlineRpm = m.i32(perf + 0x1c4); d.maxSpeed = m.f32(perf + 0x1c8); d.gearCount = m.i32(perf + 8); d.shiftDelay = m.i32(perf + 0x10); d.engineType = m.i32(perf + 0x29c);
    for (int i = 0; i < 41; ++i) d.torqueCurve[size_t(i)] = m.f32(perf + 0x114 + 4 * uint32_t(i));
    for (int i = 0; i < 8; ++i)
    {
        d.rpmPerSpeed[size_t(i)] = m.f32(perf + 0x94 + 4 * uint32_t(i)); d.shiftBlipUp[size_t(i)] = m.i32(perf + 0x14 + 4 * uint32_t(i)); d.shiftBlipBrake[size_t(i)] = m.i32(perf + 0x34 + 4 * uint32_t(i));
        d.torqueFactor[size_t(i)] = m.f32(car + 0x56c + 4 * uint32_t(i));
    }
    for (int i = 0; i < 16; ++i) d.speedPerRpm[size_t(i)] = m.f32(car + 0x54c + 4 * uint32_t(i));
    d.engineBrake = m.f32(perf + 0x250); d.dragCoefficient = m.f32(car + 0x58c); d.airborneRpmBoost = m.i32(perf + 0x1c);
    PedalGearData& pgd = p.pedalGear;
    for (int i = 0; i < 8; ++i) { pgd.controls.brakeIncrease[size_t(i)] = m.f32(perf + 0x1f0 + 4 * uint32_t(i)); pgd.controls.brakeDecrease[size_t(i)] = m.f32(perf + 0x210 + 4 * uint32_t(i)); }
    pgd.controls.turnIn = m.f32(perf + 0x240); pgd.controls.turnOut = m.f32(perf + 0x244); pgd.controls.smoothSteering = m.u32(drv + 0x24) != 0; pgd.controls.smoothBrake = m.u32(drv + 0x2c) != 0;
    pgd.selector.idleRpm = d.idleRpm; pgd.redline = d.redlineRpm; pgd.gearCount = d.gearCount; pgd.shiftDelay = d.shiftDelay; pgd.speedPerRpm = d.speedPerRpm;
    const uint32_t slotEntry = 0x6fd548 + m.u32(car + 0x1f0) * 0x6c;
    const bool human = m.u32(slotEntry) == 1;
    pgd.humanDriven = human; d.humanDriven = human;
    pgd.wrecked = (m.u8(car + 0x200) & 1) != 0 && m.u32(car + 0x2c4) == 3;
    pgd.raceStartedFlag = int(m.u32(0x7d3680));
    p.driveSplitFront = m.f32(perf + 0x1d0); p.maxBrake = m.f32(perf + 0x1d8); p.brakeBias = m.f32(perf + 0x1dc); p.weightTransfer = m.f32(perf + 0x234); p.steerScale = m.f32(perf + 0x23c); p.gripScale = m.f32(perf + 0x248);
    p.stiffness = m.f32(perf + 0x24c); p.rollFactor = m.f32(perf + 0x254); p.yawFactor = m.f32(perf + 0x258); p.absOn = m.u8(perf + 0x1d4) != 0; p.driverGrip = m.f32(drv + 0x58); p.driverSkill = m.f32(drv + 0x54);
    p.massA = m.f32(car + 0xb0); p.massB = m.f32(car + 0x100);
    p.playerCount = m.i32(0x6fd3b0); p.gameMode = m.i32(0x6fd3b8); p.flag6fd4a4 = m.i32(0x6fd4a4); p.flags6fd4fc = m.u8(0x6fd4fc); p.tick = m.i32(0x7d3684);
    d.driverSkill = p.driverSkill; d.playerCount = p.playerCount; d.gameMode = p.gameMode; pgd.tick = p.tick;
    // world
    w.contact = m.f32(car + 0x134); w.flag524 = int(m.u32(car + 0x524)); w.flag184 = int(m.u32(car + 0x184)); w.surface = m.i32(car + 0x160); w.airborne = m.u16(car + 0x164);
    w.gripTick = m.f32(0x55ed30 + 4 * m.u32(car + 0x18c));
    for (int i = 0; i < 4; ++i)
        w.wheelSurfaceGrip[size_t(i)] = (surfaceIndex && w.airborne == 0) ? m.f32(0x55ed30 + 4 * surfaceIndex(car, i)) : 1.f;
    // state
    for (int i = 0; i < 9; ++i) c.matrix[i] = m.f32(car + 0x190 + 4 * uint32_t(i));
    for (int i = 0; i < 3; ++i)
    {
        c.velocity[i] = m.f32(car + 0xa4 + 4 * uint32_t(i)); c.angularVelocity[i] = m.f32(car + 0xe4 + 4 * uint32_t(i)); c.localVelocity[i] = m.f32(car + 0x4ec + 4 * uint32_t(i)); c.localAngular[i] = m.f32(car + 0x4f8 + 4 * uint32_t(i));
        c.force[i] = m.f32(car + 0x4e0 + 4 * uint32_t(i)); c.acceleration[i] = m.f32(car + 0x2e8 + 4 * uint32_t(i)); c.angularAcceleration[i] = m.f32(car + 0x2f4 + 4 * uint32_t(i)); c.gravityLocal[i] = m.f32(0x7a3a40 + 4 * uint32_t(i));
    }
    c.planarSpeed = m.f32(car + 0x5a4); c.slipRatio = m.f32(car + 0x5b0); c.pitchRoll = m.f32(car + 0x5bc); c.slideFront = m.f32(car + 0x5c0); c.slideRear = m.f32(car + 0x5c4);
    for (int i = 0; i < 4; ++i) { c.wheelGrip[size_t(i)] = m.f32(car + 0x5c8 + 4 * uint32_t(i)); c.wheelLoad[size_t(i)] = m.f32(car + 0x5d8 + 4 * uint32_t(i)); }
    c.slideEvents = m.i32(car + 0x59c); c.clutchCounter = m.i32(car + 0x514); c.carState = m.i32(car + 0x2e4);
    PedalGearState& pg = c.pedalGear;
    pg.controls.throttleTarget = m.u8(car + 0x504); pg.controls.brakeTarget = m.u8(car + 0x505); pg.controls.steerTarget = m.i32(car + 0x518); pg.controls.throttle = m.u8(car + 0x508); pg.controls.brake = m.u8(car + 0x509);
    pg.controls.steer = m.i32(car + 0x51c); pg.selector.state = m.u8(car + 0x50b); pg.selector.requested = m.u8(car + 0x506); pg.selector.pending = m.u8(car + 0x507); pg.previousGear = m.u8(car + 0x50a);
    pg.shiftUp = m.u8(car + 0x50c); pg.shiftTimer = m.u16(car + 0x510); pg.overRev = m.u8(car + 0x50d);
    c.engine.rpm = m.i32(car + 0x590); c.engine.clutchSlip = m.i32(car + 0x594); c.engine.rpmCut = m.i32(car + 0x598);
}

void storeCarState(const GameMemory& m, uint32_t car, const CarState& c, const CarWorld& w)
{
    for (int i = 0; i < 3; ++i)
    {
        m.f32(car + 0xa4 + 4 * uint32_t(i)) = c.velocity[i]; m.f32(car + 0xe4 + 4 * uint32_t(i)) = c.angularVelocity[i]; m.f32(car + 0x4ec + 4 * uint32_t(i)) = c.localVelocity[i]; m.f32(car + 0x4f8 + 4 * uint32_t(i)) = c.localAngular[i];
        m.f32(car + 0x4e0 + 4 * uint32_t(i)) = c.force[i]; m.f32(car + 0x2e8 + 4 * uint32_t(i)) = c.acceleration[i]; m.f32(car + 0x2f4 + 4 * uint32_t(i)) = c.angularAcceleration[i]; m.f32(0x7a3a40 + 4 * uint32_t(i)) = c.gravityLocal[i];
    }
    m.f32(car + 0x5a4) = c.planarSpeed; m.f32(car + 0x5b0) = c.slipRatio; m.f32(car + 0x5bc) = c.pitchRoll; m.f32(car + 0x5c0) = c.slideFront; m.f32(car + 0x5c4) = c.slideRear;
    for (int i = 0; i < 4; ++i) { m.f32(car + 0x5c8 + 4 * uint32_t(i)) = c.wheelGrip[size_t(i)]; m.f32(car + 0x5d8 + 4 * uint32_t(i)) = c.wheelLoad[size_t(i)]; }
    m.i32(car + 0x59c) = c.slideEvents; m.i32(car + 0x514) = c.clutchCounter; m.u32(car + 0x2e4) = uint32_t(c.carState);
    const PedalGearState& pg = c.pedalGear;
    m.u8(car + 0x504) = pg.controls.throttleTarget; m.u8(car + 0x505) = pg.controls.brakeTarget; m.i32(car + 0x518) = pg.controls.steerTarget; m.u8(car + 0x508) = pg.controls.throttle; m.u8(car + 0x509) = pg.controls.brake;
    m.i32(car + 0x51c) = pg.controls.steer; m.u8(car + 0x50b) = pg.selector.state; m.u8(car + 0x506) = pg.selector.requested; m.u8(car + 0x507) = pg.selector.pending; m.u8(car + 0x50a) = pg.previousGear;
    m.u8(car + 0x50c) = pg.shiftUp; m.u16(car + 0x510) = pg.shiftTimer; m.u8(car + 0x50d) = pg.overRev;
    m.i32(car + 0x590) = c.engine.rpm; m.i32(car + 0x594) = c.engine.clutchSlip; m.i32(car + 0x598) = c.engine.rpmCut;
    m.f32(car + 0x20c) = w.gripTick;   // the tick refreshes the car's surface grip from the table (first statement of sub_4ad7a3)
}

const std::vector<StateField>& tickOutputFields()
{
    static const std::vector<StateField> f = [] {
        std::vector<StateField> v;
        auto add3 = [&](const char* n, uint32_t o) { for (uint32_t i = 0; i < 3; ++i) v.push_back({n, o + 4 * i, 4}); };
        add3("velocity", 0xa4); add3("angularVelocity", 0xe4); add3("localVelocity", 0x4ec); add3("localAngular", 0x4f8); add3("force", 0x4e0); add3("acceleration", 0x2e8); add3("angularAcceleration", 0x2f4);
        for (uint32_t o : {0x5a4u, 0x5b0u, 0x5bcu, 0x5c0u, 0x5c4u, 0x20cu}) v.push_back({"scalar", o, 4});
        for (uint32_t i = 0; i < 4; ++i) { v.push_back({"wheelGrip", 0x5c8 + 4 * i, 4}); v.push_back({"wheelLoad", 0x5d8 + 4 * i, 4}); }
        for (uint32_t o : {0x59cu, 0x514u, 0x2e4u, 0x590u, 0x594u, 0x598u, 0x518u, 0x51cu}) v.push_back({"int", o, 4});
        for (uint32_t o : {0x504u, 0x505u, 0x506u, 0x507u, 0x508u, 0x509u, 0x50au, 0x50bu, 0x50cu, 0x50du}) v.push_back({"byte", o, 1});
        v.push_back({"shiftTimer", 0x510, 2});
        return v;
    }();
    return f;
}

void dumpCarParams(const CarParams& p)
{
    std::printf("PF engine.idleRpm %.9g\n", double(p.engine.idleRpm));
    std::printf("PF engine.redlineRpm %.9g\n", double(p.engine.redlineRpm));
    std::printf("PF engine.maxSpeed %.9g\n", double(p.engine.maxSpeed));
    std::printf("PF engine.gearCount %.9g\n", double(p.engine.gearCount));
    std::printf("PF engine.shiftDelay %.9g\n", double(p.engine.shiftDelay));
    std::printf("PF engine.engineType %.9g\n", double(p.engine.engineType));
    std::printf("PF engine.engineBrake %.9g\n", double(p.engine.engineBrake));
    std::printf("PF engine.driverSkill %.9g\n", double(p.engine.driverSkill));
    std::printf("PF engine.humanDriven %.9g\n", double(p.engine.humanDriven));
    std::printf("PF engine.playerCount %.9g\n", double(p.engine.playerCount));
    std::printf("PF engine.gameMode %.9g\n", double(p.engine.gameMode));
    std::printf("PF engine.airborneRpmBoost %.9g\n", double(p.engine.airborneRpmBoost));
    std::printf("PF engine.dragCoefficient %.9g\n", double(p.engine.dragCoefficient));
    std::printf("PF engine.soundVariant %.9g\n", double(p.engine.soundVariant));
    std::printf("PF engine.torqueCurve"); for (int i = 0; i < 41; ++i) std::printf(" %.9g", double(p.engine.torqueCurve[size_t(i)])); std::printf("\n");
    std::printf("PF engine.rpmPerSpeed"); for (int i = 0; i < 8; ++i) std::printf(" %.9g", double(p.engine.rpmPerSpeed[size_t(i)])); std::printf("\n");
    std::printf("PF engine.shiftBlipUp"); for (int i = 0; i < 8; ++i) std::printf(" %.9g", double(p.engine.shiftBlipUp[size_t(i)])); std::printf("\n");
    std::printf("PF engine.shiftBlipBrake"); for (int i = 0; i < 8; ++i) std::printf(" %.9g", double(p.engine.shiftBlipBrake[size_t(i)])); std::printf("\n");
    std::printf("PF engine.torqueFactor"); for (int i = 0; i < 8; ++i) std::printf(" %.9g", double(p.engine.torqueFactor[size_t(i)])); std::printf("\n");
    std::printf("PF engine.speedPerRpm"); for (int i = 0; i < 16; ++i) std::printf(" %.9g", double(p.engine.speedPerRpm[size_t(i)])); std::printf("\n");
    std::printf("PF pedalGear.controls.brakeIncrease"); for (int i = 0; i < 8; ++i) std::printf(" %.9g", double(p.pedalGear.controls.brakeIncrease[size_t(i)])); std::printf("\n");
    std::printf("PF pedalGear.controls.brakeDecrease"); for (int i = 0; i < 8; ++i) std::printf(" %.9g", double(p.pedalGear.controls.brakeDecrease[size_t(i)])); std::printf("\n");
    std::printf("PF pedalGear.controls.turnIn %.9g\n", double(p.pedalGear.controls.turnIn));
    std::printf("PF pedalGear.controls.turnOut %.9g\n", double(p.pedalGear.controls.turnOut));
    std::printf("PF pedalGear.controls.smoothSteering %.9g\n", double(p.pedalGear.controls.smoothSteering));
    std::printf("PF pedalGear.controls.smoothBrake %.9g\n", double(p.pedalGear.controls.smoothBrake));
    std::printf("PF pedalGear.controls.throttleIncrease %.9g\n", double(p.pedalGear.controls.throttleIncrease));
    std::printf("PF pedalGear.controls.throttleDecrease %.9g\n", double(p.pedalGear.controls.throttleDecrease));
    std::printf("PF pedalGear.controls.throttleDecreaseBoost %.9g\n", double(p.pedalGear.controls.throttleDecreaseBoost));
    std::printf("PF pedalGear.selector.idleRpm %.9g\n", double(p.pedalGear.selector.idleRpm));
    std::printf("PF pedalGear.redline %.9g\n", double(p.pedalGear.redline));
    std::printf("PF pedalGear.gearCount %.9g\n", double(p.pedalGear.gearCount));
    std::printf("PF pedalGear.shiftDelay %.9g\n", double(p.pedalGear.shiftDelay));
    std::printf("PF pedalGear.humanDriven %.9g\n", double(p.pedalGear.humanDriven));
    std::printf("PF pedalGear.wrecked %.9g\n", double(p.pedalGear.wrecked));
    std::printf("PF pedalGear.speedPerRpm"); for (int i = 0; i < 16; ++i) std::printf(" %.9g", double(p.pedalGear.speedPerRpm[size_t(i)])); std::printf("\n");
    std::printf("PF driveSplitFront %.9g\n", double(p.driveSplitFront));
    std::printf("PF maxBrake %.9g\n", double(p.maxBrake));
    std::printf("PF brakeBias %.9g\n", double(p.brakeBias));
    std::printf("PF weightTransfer %.9g\n", double(p.weightTransfer));
    std::printf("PF steerScale %.9g\n", double(p.steerScale));
    std::printf("PF gripScale %.9g\n", double(p.gripScale));
    std::printf("PF stiffness %.9g\n", double(p.stiffness));
    std::printf("PF rollFactor %.9g\n", double(p.rollFactor));
    std::printf("PF yawFactor %.9g\n", double(p.yawFactor));
    std::printf("PF absOn %.9g\n", double(p.absOn));
    std::printf("PF massA %.9g\n", double(p.massA));
    std::printf("PF massB %.9g\n", double(p.massB));
    std::printf("PF driverGrip %.9g\n", double(p.driverGrip));
    std::printf("PF driverSkill %.9g\n", double(p.driverSkill));
    std::printf("PF playerCount %.9g\n", double(p.playerCount));
    std::printf("PF gameMode %.9g\n", double(p.gameMode));
    std::printf("PF flag6fd4a4 %.9g\n", double(p.flag6fd4a4));
    std::printf("PF flags6fd4fc %.9g\n", double(p.flags6fd4fc));
}

} // namespace lib4speed::physics
