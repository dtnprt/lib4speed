#include "vehicle.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstdio>

namespace lib4speed {

namespace {
constexpr float kGravity = 9.81f;
constexpr float kStep = 1.f / 120.f;
float clamp01(float x) { return std::min(std::max(x, 0.f), 1.f); }
float smoothstep01(float x) { x = clamp01(x); return x * x * (3.f - 2.f * x); }
}

void Vehicle::init(const CarSpec& spec, const Road* road, const glm::vec3& groundPosition, const glm::vec3& forward, const Ground* ground)
{
    m_spec = spec;
    m_road = road;
    m_ground = ground && !ground->empty() ? ground : nullptr;
    m_pos = groundPosition;
    m_forward = glm::normalize(forward);
    m_up = glm::vec3(0, 1, 0);
    m_vlong = m_vlat = m_yawRate = 0;
    m_gear = 2;
    m_reverse = false;
    m_rpm = float(spec.minRpm);
    const double L = spec.wheelBase;
    m_b = L * spec.frontGripBias;       // centre of gravity to the rear axle: the front carries frontGripBias of the weight
    m_a = L - m_b;                      // centre of gravity to the front axle
    m_iz = spec.mass * m_a * m_b * 1.15;
    // air drag from the data: at the top speed the engine force in the top gear balances drag and rolling resistance
    const int top = int(spec.gearRatio.size()) - 1;
    const double rpmTop = spec.maxSpeed * std::fabs(spec.velocityToRpm[size_t(top)]);
    const double fTop = spec.torqueAt(rpmTop) * spec.gearRatio[size_t(top)] * spec.finalGear * std::min(1.0, spec.gearEfficiency.size() > size_t(top) ? spec.gearEfficiency[size_t(top)] : 1.0) / spec.rearWheelRadius();
    m_cdA = std::max(0.25, (fTop - 0.015 * spec.mass * kGravity) / (0.5 * 1.2 * spec.maxSpeed * spec.maxSpeed));
    if (m_road && !m_road->empty())
    {
        m_sample = m_road->query(m_pos, 0);
        m_hint = m_sample.index;
        m_pos.y = m_sample.groundY;
        m_up = m_sample.up;
        m_forward = glm::normalize(m_forward - m_up * glm::dot(m_forward, m_up));
    }
}

void Vehicle::respawn()
{
    if (!m_road || m_road->empty())
        return;
    m_sample = m_road->query(m_pos, m_hint);
    m_pos = m_sample.centre;
    m_pos.y = m_sample.groundY;
    m_forward = m_sample.forward;
    m_up = m_sample.up;
    m_vlong = m_vlat = m_yawRate = 0;
    m_gear = 2;
    m_reverse = false;
}

void Vehicle::step(float dt, const VehicleInput& input)
{
    m_accumulator += std::min(dt, 0.1f);
    while (m_accumulator >= kStep)
    {
        substep(kStep, input);
        m_accumulator -= kStep;
    }
    // smoothed accelerations for the body pitch and roll
    const float k = std::min(1.f, 6.f * dt);
    m_axVis += (m_ax - m_axVis) * k;
    m_ayVis += (m_ay - m_ayVis) * k;
}

void Vehicle::substep(float dt, const VehicleInput& in)
{
    const CarSpec& sp = m_spec;
    const float mass = float(sp.mass);
    const float L = float(sp.wheelBase), a = float(m_a), b = float(m_b);

    // ---- pedals: from near standstill the brake pedal selects reverse
    if (!m_reverse && in.brake > 0.1f && in.throttle < 0.1f && m_vlong < 0.8f)
        m_reverse = true;
    else if (m_reverse && ((in.throttle > 0.1f && m_vlong > -0.8f) || m_vlong > 0.6f))
        m_reverse = false;
    const float driveInput = m_reverse ? in.brake : in.throttle;
    const float brakeInput = m_reverse ? in.throttle : in.brake;
    m_driveInput = driveInput;

    // ---- steering: the rate follows the pedal, the lock shrinks with speed (a full lock is the turning circle of carp.txt)
    const float target = std::min(std::max(in.steer, -1.f), 1.f);
    // keyboard friendly: the lock builds up over ~0.9 s and returns quicker
    const float rate = (std::fabs(target) > std::fabs(m_steerNorm) || target * m_steerNorm < 0.f) ? 1.1f : 2.6f;
    m_steerNorm += std::min(std::max(target - m_steerNorm, -rate * dt), rate * dt);
    // the full lock is the turning circle of carp.txt at low speed; with speed it shrinks so that FULL steering asks for a lateral acceleration that falls from ~0.9 g to ~0.4 g (a digital
    // steering key must not be able to spin the car): lock = atan(L * aSteer / v^2) * slip allowance
    const float lock0 = float(std::atan(sp.wheelBase / std::max(3.0, sp.turningCircleRadius)));
    const float v = std::fabs(m_vlong);
    const float aSteer = 9.0f + (4.0f - 9.0f) * smoothstep01((v - 10.f) / 50.f);
    // the allowance covers the slip angles the tires need (more at speed, where the car understeers): tuned with --drive-test so that full steering gives ~1.0 g at 40 km/h, ~0.7 g at 100 km/h
    // and ~0.35-0.4 g at 200 km/h, with a 0.4 s key tap turning the car by only a few degrees at 100 km/h
    static const float slipBase = std::getenv("L4S_STEER_SLIP") ? float(std::atof(std::getenv("L4S_STEER_SLIP"))) : 1.9f;
    const float slipAllowance = slipBase + 2.7f * smoothstep01((v - 28.f) / 33.f);
    const float lockV = std::atan(L * aSteer / (std::max(v, 4.f) * std::max(v, 4.f))) * slipAllowance;
    m_steerAngle = m_steerNorm * std::min(lock0, lockV);

    // ---- gearbox (automatic)
    const int top = int(sp.gearRatio.size()) - 1;
    const int gi = m_reverse ? 0 : m_gear;
    m_shiftTimer = std::max(0.f, m_shiftTimer - dt);
    if (!m_reverse)
    {
        const float rpmHere = float(m_vlong * sp.velocityToRpm[size_t(m_gear)]);
        if (m_shiftTimer <= 0.f)
        {
            if (rpmHere > 0.96f * float(sp.redlineRpm) && m_gear < top)
            {
                ++m_gear;
                m_shiftTimer = float(sp.shiftDelayTicks) / 60.f;
            }
            else if (m_gear > 2 && m_vlong * sp.velocityToRpm[size_t(m_gear - 1)] < 0.82 * sp.redlineRpm && rpmHere < 0.42f * float(sp.redlineRpm))
            {
                --m_gear;
                m_shiftTimer = float(sp.shiftDelayTicks) / 60.f;
            }
        }
        if (m_vlong < 1.0f)
            m_gear = 2;
    }

    // ---- engine
    const double ratioToRpm = std::fabs(sp.velocityToRpm[size_t(gi)]);
    const float rpmWheels = float(v * ratioToRpm);
    float rpm = std::max(float(sp.minRpm), rpmWheels);
    if (driveInput > 0.3f && rpmWheels < 0.7f * float(sp.redlineRpm))   // clutch slip while launching: the engine revs up towards the torque peak
        rpm = std::max(rpm, float(sp.minRpm) + (4400.f - float(sp.minRpm)) * clamp01(driveInput));
    m_rpm += (std::min(rpm, float(sp.redlineRpm) * 1.02f) - m_rpm) * std::min(1.f, 18.f * dt);
    const double ratio = std::fabs(sp.gearRatio[size_t(gi)]) * sp.finalGear;
    const double eff = std::min(1.0, sp.gearEfficiency.size() > size_t(gi) && sp.gearEfficiency[size_t(gi)] > 0 ? sp.gearEfficiency[size_t(gi)] : 1.0);
    const double rRear = sp.rearWheelRadius();
    float torque = float(sp.torqueAt(m_rpm)) * driveInput;
    if (m_rpm >= float(sp.redlineRpm) * 1.0f)
        torque = 0.f;                       // rev limiter
    if (m_shiftTimer > 0.f)
        torque = 0.f;                       // no drive while shifting
    float fDrive = float(torque * ratio * eff / rRear) * (m_reverse ? -1.f : 1.f);
    const float sgn = m_vlong >= 0.f ? 1.f : -1.f;
    if (driveInput < 0.05f)
        fDrive -= sgn * smoothstep01(std::fabs(m_vlong) / 1.5f) * float(sp.gasOffFactor * 0.5 * sp.torqueAt(m_rpm) * ratio / rRear);   // engine braking (fades out at standstill: no jitter around zero)

    // ---- tire loads (static + longitudinal weight transfer) and the friction coefficient
    const float h = 0.5f;
    const float fzF = std::max(0.2f * mass * kGravity, mass * (kGravity * b / L - m_ax * h / L));
    const float fzR = std::max(0.2f * mass * kGravity, mass * (kGravity * a / L + m_ax * h / L));
    const float mu = float(0.35 * sp.lateralGripMultiplier);   // 3.3 -> 1.16
    const float muF = mu, muR = mu * 1.06f * (1.f - 0.65f * in.handbrake);

    // ---- longitudinal forces: rear wheel drive (front drive ratio shares), brakes with ABS, handbrake on the rear axle
    float fxR = fDrive * float(1.0 - sp.frontDriveRatio);
    float fxF = fDrive * float(sp.frontDriveRatio);
    const float limitR = muR * fzR, limitF = muF * fzF;
    const float demandR = fxR;
    if (std::fabs(fxR) > limitR) fxR = std::copysign(limitR, fxR);
    if (std::fabs(fxF) > limitF) fxF = std::copysign(limitF, fxF);
    float brakeTotal = brakeInput * float(sp.brakeDecel) * mass;
    float brakeF = brakeTotal * float(sp.brakeBiasFront), brakeR = brakeTotal * (1.f - float(sp.brakeBiasFront));
    brakeR += in.handbrake * 0.55f * mass * kGravity;
    const float slideFactor = sp.abs ? 0.97f : 0.8f;
    brakeF = std::min(brakeF, slideFactor * limitF);
    brakeR = std::min(brakeR, slideFactor * muR * fzR * (in.handbrake > 0.1f ? 1.2f : 1.f));
    float bsgn = std::fabs(m_vlong) > 0.15f ? sgn : 0.f;
    fxF -= bsgn * brakeF;
    fxR -= bsgn * brakeR;
    if (std::fabs(m_vlong) <= 0.15f && (brakeInput > 0.05f || in.handbrake > 0.1f) && std::fabs(fDrive) < 0.15f * mass)
        m_vlong *= std::max(0.f, 1.f - 12.f * dt);   // hold the car at a standstill

    // ---- lateral forces from the slip angles (tanh saturation inside the friction circle), faded out at standstill
    const float vSafe = std::copysign(std::max(std::fabs(m_vlong), 1.0f), m_vlong >= 0.f ? 1.f : -1.f);
    const float alphaF = std::atan((m_vlat + a * m_yawRate) / vSafe) - m_steerAngle;
    const float alphaR = std::atan((m_vlat - b * m_yawRate) / vSafe);
    const float cosD = std::cos(m_steerAngle), sinD = std::sin(m_steerAngle);
    const float vTotal = std::sqrt(m_vlong * m_vlong + m_vlat * m_vlat);   // fade out the tire forces by the TOTAL speed: a car sliding sideways still has friction
    const float fade = smoothstep01(vTotal / 3.0f);
    const float cmaxF = std::sqrt(std::max(0.05f * limitF * limitF, limitF * limitF - fxF * fxF));
    const float cmaxR = std::sqrt(std::max(0.05f * (muR * fzR) * (muR * fzR), (muR * fzR) * (muR * fzR) - fxR * fxR));
    const float fyF = -cmaxF * std::tanh(9.0f * alphaF) * fade;
    const float fyR = -cmaxR * std::tanh(12.0f * alphaR) * fade;   // slightly stiffer at the rear: the car understeers before it spins

    // ---- resistance and slope
    const float drag = float(0.5 * 1.2 * m_cdA) * v * v + 0.015f * mass * kGravity;
    const glm::vec3 lf = left();
    const float slopeLong = -mass * kGravity * m_forward.y, slopeLat = -mass * kGravity * lf.y;

    const float fxBody = fxR + fxF * cosD - fyF * sinD - sgn * (v > 0.05f ? drag : 0.f) + slopeLong;
    const float fyBody = fyR + fyF * cosD + fxF * sinD + slopeLat;
    const float dVlong = fxBody / mass + m_vlat * m_yawRate;
    const float dVlat = fyBody / mass - m_vlong * m_yawRate;
    const float dYaw = (a * (fyF * cosD + fxF * sinD) - b * fyR) / float(m_iz) - 0.9f * m_yawRate * (1.f - fade * 0.7f) - 0.25f * m_yawRate * std::min(vTotal / 20.f, 1.5f);   // damping: the tire forces damp the yaw (extra for stability at speed)
    m_ax = (fxBody) / mass;
    m_ay = fyBody / mass;
    m_vlong += dVlong * dt;
    m_vlat += dVlat * dt;
    m_yawRate += dYaw * dt;
    // static friction: with no pedal pressed a (nearly) stopped car stays where it is, the small slope of the road must not make it creep
    if (vTotal < 0.7f && driveInput < 0.05f && in.steer * in.steer < 0.0001f + 1.f)
    {
        const float hold = std::max(0.f, 1.f - 14.f * dt);
        if (driveInput < 0.05f)
        {
            m_vlong *= hold;
            m_vlat *= hold;
            m_yawRate *= hold;
        }
    }
    if (!m_reverse && m_vlong < -0.5f && driveInput > 0.05f)
        m_vlong = std::max(m_vlong, -0.5f);
    // wheel speeds (display): the rear wheels spin up when the drive force exceeds the grip
    const float exceed = std::fabs(demandR) > limitR ? (std::fabs(demandR) - limitR) / std::max(limitR, 1.f) : 0.f;
    m_spinExtra += (std::min(exceed * 40.f, 60.f) - m_spinExtra) * std::min(1.f, 10.f * dt);
    m_omegaRear = float(m_vlong / rRear) + (m_reverse ? -1.f : 1.f) * m_spinExtra;
    m_omegaFront = float(m_vlong / sp.frontWheelRadius());

    // ---- move: heading turns by the yaw rate about the road normal, the position follows the velocity
    const float turn = m_yawRate * dt;
    const glm::vec3 oldLeft = left();
    m_forward = glm::normalize(m_forward * std::cos(turn) + oldLeft * std::sin(turn));
    m_pos += (m_forward * m_vlong + left() * m_vlat) * dt;
    alignToRoad(dt);
    collideWalls();
}

void Vehicle::alignToRoad(float dt)
{
    if (!m_road || m_road->empty())
        return;
    m_sample = m_road->query(m_pos, m_hint);
    m_hint = m_sample.index;
    glm::vec3 surfaceUp = m_sample.up;
    float surfaceY = m_sample.groundY;
    if (m_ground)
    {
        // the real surface under the four tire contact points: height, slope and roll of the terrain (hills beside the road are drivable)
        const glm::vec3 lf = left();
        const float a = float(m_a), b = float(m_b), hw = 0.85f;
        const glm::vec3 pts[4] = {m_pos + m_forward * a + lf * hw, m_pos + m_forward * a - lf * hw, m_pos - m_forward * b + lf * hw, m_pos - m_forward * b - lf * hw};   // FL FR RL RR
        glm::vec3 q[4];
        int hits = 0;
        float sum = 0;
        for (int i = 0; i < 4; ++i)
        {
            float y; glm::vec3 n;
            q[i] = pts[i];
            if (m_ground->query(pts[i].x, pts[i].z, m_pos.y, 0.9f, y, n)) { q[i].y = y; ++hits; sum += y; }
            else q[i].y = m_sample.groundY - (m_sample.up.x * (pts[i].x - m_sample.centre.x) + m_sample.up.z * (pts[i].z - m_sample.centre.z)) / std::max(0.2f, m_sample.up.y) + (m_sample.groundY - m_sample.centre.y) * 0.f;
        }
        if (hits >= 2)
        {
            surfaceY = (q[0].y + q[1].y + q[2].y + q[3].y) * 0.25f;
            glm::vec3 n = glm::cross(q[0] - q[3], q[1] - q[2]);   // the two diagonals
            if (glm::length(n) > 1e-4f)
            {
                n = glm::normalize(n);
                surfaceUp = n.y < 0.f ? -n : n;
            }
        }
    }
    m_pos.y = surfaceY;
    m_up = glm::normalize(glm::mix(m_up, surfaceUp, std::min(1.f, 12.f * dt)));
    m_forward = glm::normalize(m_forward - m_up * glm::dot(m_forward, m_up));
}

void Vehicle::collideWalls()
{
    if (!m_road || m_road->empty())
        return;
    const float margin = 1.1f;   // half the car width and a little more
    const float dl = m_sample.lateral - (m_sample.distLeft - margin);
    const float dr = -m_sample.lateral - (m_sample.distRight - margin);
    glm::vec3 n(0);
    float overshoot = 0;
    if (dl > 0.f) { n = -m_sample.left; overshoot = dl; }
    else if (dr > 0.f) { n = m_sample.left; overshoot = dr; }
    else
        return;
    m_pos += n * overshoot;
    glm::vec3 vel = velocity();
    const float vn = glm::dot(vel, n);
    if (vn < 0.f)
    {
        vel -= (1.f + 0.2f) * vn * n;      // bounce
        vel *= 0.93f;                       // the wall scrapes
        m_yawRate *= 0.6f;
    }
    m_vlong = glm::dot(vel, m_forward);
    m_vlat = glm::dot(vel, left());
}

std::string Vehicle::debug() const
{
    char b[400];
    std::snprintf(b, sizeof(b), "vlong %.2f vlat %.2f yaw %.2f rev %d gear %d shift %.2f drive %.2f ax %.2f ay %.2f fwd.y %.3f up.y %.3f steer %.3f pos %.1f %.1f %.1f", double(m_vlong), double(m_vlat), double(m_yawRate), int(m_reverse), m_gear,
                  double(m_shiftTimer), double(m_driveInput), double(m_ax), double(m_ay), double(m_forward.y), double(m_up.y), double(m_steerAngle), double(m_pos.x), double(m_pos.y), double(m_pos.z));
    return b;
}

std::vector<std::string> Vehicle::overlayLines(const VehicleInput& input) const
{
    std::vector<std::string> l;
    char b[200];
    auto add = [&](const char* fmt, auto... v) { std::snprintf(b, sizeof(b), fmt, v...); l.emplace_back(b); };
    const char* gearName[] = {"R", "N", "1", "2", "3", "4", "5", "6", "7", "8"};
    const int g = gear();
    add("model: bicycle v1 (placeholder, to be replaced by the ported original model)");
    add("speed %6.1f km/h  %6.2f m/s   vlong %+6.2f  vlat %+6.2f", double(speedKmh()), double(m_vlong), double(m_vlong), double(m_vlat));
    add("rpm %5.0f  gear %s  shift timer %.2f  drive %.2f", double(m_rpm), gearName[std::min(9, std::max(0, g + 1))], double(m_shiftTimer), double(m_driveInput));
    add("input thr %.2f brk %.2f steer %+.2f hbrk %.2f  steer angle %+5.1f deg", double(input.throttle), double(input.brake), double(input.steer), double(input.handbrake), double(m_steerAngle * 57.2958f));
    add("accel long %+5.2f g  lat %+5.2f g   yaw rate %+5.2f rad/s", double(m_axVis / 9.81f), double(m_ayVis / 9.81f), double(m_yawRate));
    add("wheels omega front %6.1f rear %6.1f rad/s  slip extra %.2f", double(m_omegaFront), double(m_omegaRear), double(m_spinExtra));
    const float pitch = std::asin(glm::clamp(m_forward.y, -1.f, 1.f)) * 57.2958f;
    const float roll = std::asin(glm::clamp(left().y, -1.f, 1.f)) * 57.2958f;
    add("pos %9.2f %7.2f %9.2f   heading %6.1f  pitch %+5.1f roll %+5.1f", double(m_pos.x), double(m_pos.y), double(m_pos.z), double(std::atan2(m_forward.x, m_forward.z) * 57.2958f), double(pitch), double(roll));
    add("road point %d  lateral %+6.2f m  walls L %.1f R %.1f  road height %.2f  ground %s", m_sample.index, double(m_sample.lateral), double(m_sample.distLeft), double(m_sample.distRight), double(m_sample.centre.y), m_ground ? "terrain" : "road plane");
    add("spec: mass %.0f kg  wheelbase %.2f m  top speed %.1f m/s  redline %.0f rpm  gears %d", m_spec.mass, m_spec.wheelBase, m_spec.maxSpeed, m_spec.redlineRpm, m_spec.gearCount);
    return l;
}

glm::mat4 Vehicle::matrix() const
{
    // body pitch and roll: the nose lifts when accelerating, the body leans to the outside of a turn
    glm::vec3 up = glm::normalize(m_up - m_forward * (m_axVis * 0.0045f) - left() * (m_ayVis * 0.0035f));
    glm::vec3 f = glm::normalize(m_forward - up * glm::dot(m_forward, up));
    glm::vec3 l = glm::normalize(glm::cross(up, f));
    const glm::vec3 origin = m_pos + m_up * 0.65f;
    return glm::mat4(glm::vec4(l, 0.f), glm::vec4(up, 0.f), glm::vec4(f, 0.f), glm::vec4(origin, 1.f));
}

} // namespace lib4speed
