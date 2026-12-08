#include "car_data.h"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace lib4speed::physics {

namespace {
const std::vector<double>* item(const CarSpec& s, int k)
{
    const auto it = s.raw.find(k);
    return it == s.raw.end() || it->second.empty() ? nullptr : &it->second;
}
double one(const CarSpec& s, int k, double fallback)
{
    const auto* v = item(s, k);
    return v ? (*v)[0] : fallback;
}
} // namespace

bool buildCarParams(const CarSpec& spec, const CarDataOptions& opt, CarParams& out, std::string& error)
{
    const auto* torque = item(spec, 10);
    if (!torque || (torque->size() != 21 && torque->size() < 41))
    {
        error = "carp.txt: torque curve (10) missing";
        return false;
    }
    const bool nfs4Curve = torque->size() == 21;   // NFS4: 21 points in 500 rpm steps
    const int rpmItem = opt.automaticGearbox ? 76 : 7, effItem = opt.automaticGearbox ? 78 : 9, countItem = opt.automaticGearbox ? 75 : 3;
    const auto* rpmPerSpeed = item(spec, rpmItem);
    const auto* efficiency = item(spec, effItem);
    if (!rpmPerSpeed || !efficiency || rpmPerSpeed->size() < 8 || efficiency->size() < 8)
    {
        error = "carp.txt: gear tables missing";
        return false;
    }
    CarParams p;
    EngineData& e = p.engine;
    const double mass = one(spec, 2, 1500);
    e.idleRpm = int(one(spec, 12, 900));
    e.redlineRpm = int(one(spec, 13, 6000));
    e.maxSpeed = float(one(spec, 14, 78));
    e.gearCount = int(one(spec, countItem, 6));
    e.shiftDelay = int(one(spec, 4, 6));
    e.engineType = int(one(spec, 47, 0));   // "spoiler function type" (perf+0x29c): 8 on the F355 slows the rpm step of an upshift
    for (size_t i = 0; i < 41; ++i)
        e.torqueCurve[i] = i < torque->size() ? float((*torque)[i]) : 0.f;
    if (nfs4Curve)
    {
        e.torqueRpmScale = 0.002f;
        e.torqueMaxIndex = 20.0f;
    }
    const auto* blipUp = item(spec, 5);
    const auto* blipBrake = item(spec, 6);
    for (size_t i = 0; i < 8; ++i)
    {
        e.rpmPerSpeed[i] = float((*rpmPerSpeed)[i]);
        e.shiftBlipUp[i] = blipUp && blipUp->size() > i ? int((*blipUp)[i]) : 0;
        e.shiftBlipBrake[i] = blipBrake && blipBrake->size() > i ? int((*blipBrake)[i]) : 0;
        e.speedPerRpm[i] = (std::fabs(e.rpmPerSpeed[i]) > 0.f) ? float(1.0 / double(e.rpmPerSpeed[i])) : 0.01f;
        e.torqueFactor[i] = (e.rpmPerSpeed[i] / float(mass) * 0.1f) * float((*efficiency)[i]);   // single precision, in this order
    }
    e.airborneRpmBoost = e.shiftBlipUp[2];
    e.engineBrake = float(one(spec, 32, 0.3));
    e.driverSkill = float(opt.driverSkill);
    e.playerCount = opt.playerCount;
    e.gameMode = opt.gameMode;
    e.humanDriven = opt.automaticGearbox;   // slot entry == 1: the automatic transmission (else the gear cap)
    // drag: the thrust at the top speed in the top gear balances the drag (times 0.98)
    {
        const int top = e.gearCount - 1;
        const float maxSpeed = e.maxSpeed;
        const int rpmTop = int(std::nearbyint(double(maxSpeed) * double(e.rpmPerSpeed[size_t(top)])));
        const int idx = nfs4Curve ? std::max(0, std::min(20, rpmTop / 500))   // NFS4: not yet checked against the original
                                  : std::max(0, std::min(40, rpmTop / 256));
        float t = e.torqueCurve[size_t(idx)];
        t = t * e.torqueFactor[size_t(top)];
        t = t / float((*efficiency)[size_t(top)]);
        const bool fixedFeel = opt.playerCount > 1 || opt.gameMode == 1 || opt.gameMode == 2;
        float c = fixedFeel ? t / 0.666666687f : t / float((1.0 + opt.driverSkill) / 3.0);
        c = c / (((maxSpeed * 0.367571592f) * maxSpeed) * maxSpeed);
        c = c * 0.980000019f;
        e.dragCoefficient = c;
    }
    p.driveSplitFront = float(one(spec, 16, 0));
    p.maxBrake = float(one(spec, 18, 10));
    p.brakeBias = float(one(spec, 19, 0.55));
    p.weightTransfer = float(one(spec, 25, 0.5));
    p.steerScale = float(one(spec, 27, 17));
    p.gripScale = float(one(spec, 30, 3.3));
    p.stiffness = float(one(spec, 31, 0));
    p.rollFactor = float(one(spec, 33, 0.4));
    p.yawFactor = float(one(spec, 34, 6));
    p.absOn = one(spec, 17, 1) != 0;
    p.massA = float(mass);
    // inverse yaw inertia car+0x100 from the body box of the model : 1 / (m K (halfWidth^2 + halfLength^2)); K is the double 0.0833333, not 1/12
    {
        const float mk = float(double(float(mass)) * 0.0833333), w = float(spec.halfSize[0]), l = float(spec.halfSize[2]);
        p.massB = 1.f / (mk * (w * w + l * l));
    }
    p.driverGrip = float(opt.driverGrip);
    p.driverSkill = float(opt.driverSkill);
    p.playerCount = opt.playerCount;
    p.gameMode = opt.gameMode;
    // pedals, steering and gears
    PedalGearData& g = p.pedalGear;
    const auto* bi = item(spec, 22);
    const auto* bd = item(spec, 23);
    for (size_t i = 0; i < 8; ++i)
    {
        g.controls.brakeIncrease[i] = bi && bi->size() > i ? float((*bi)[i]) : 16.f;
        g.controls.brakeDecrease[i] = bd && bd->size() > i ? float((*bd)[i]) : 32.f;
    }
    g.controls.turnIn = float(one(spec, 28, 16));
    g.controls.turnOut = float(one(spec, 29, 32));
    g.controls.smoothSteering = true;
    g.controls.smoothBrake = true;
    g.selector.idleRpm = e.idleRpm;
    g.redline = e.redlineRpm;
    g.gearCount = e.gearCount;
    g.shiftDelay = e.shiftDelay;
    g.speedPerRpm = e.speedPerRpm;
    g.humanDriven = opt.automaticGearbox;
    out = p;
    return true;
}

} // namespace lib4speed::physics
