#include "x87.h"
#include "body_stability.h"

#include <cmath>
#include <cstring>

namespace lib4speed::physics {

namespace {
inline int32_t bits(float v) { int32_t i; std::memcpy(&i, &v, 4); return i; }
inline float absf(float v) { return std::fabs(v); }
constexpr double kTwoPi = 6.283184714;

// the yaw rate is limited relative to the speed: a ratio below 0.98 of |vz| / limit
void dampYaw(BodyStability& b, bool lowSpeedExtra)
{
    float limit = mulK(absf(b.yawRate), kTwoPi);
    limit = float(double(limit) * double(b.yawFactor));
    limit = float(double(limit) * 0.5);
    if (absf(b.vz) < limit && absf(b.vx) < limit)
    {
        float r = absf(b.vz / limit);
        r = 0.980000019f <= r ? 0.980000019f : r;
        b.yawRate = b.yawRate * r;
    }
    else if (bits(absf(b.slipRatio)) < bits(0.2f))
        b.yawRate = b.yawRate * (lowSpeedExtra ? 0.899999976f : 0.949999988f);
    else
        b.yawRate = b.yawRate * (lowSpeedExtra ? 0.949999988f : 0.990000010f);
}
} // namespace

void stabilizeBody(BodyStability& b)
{
    // both pedals pressed while standing and the wheel turned: stop the spinning
    if (bits(b.throttle01) >= bits(0.5f) && bits(b.brake01) >= bits(0.75f) && std::abs(b.steer) > 0x40 && bits(absf(b.vz)) <= bits(5.0f))
        b.yawRate = 0.f;
    else if (std::abs(b.steer) < 4 && b.gear == 0)
        b.yawRate = b.yawRate * 0.949999988f;
    if (absf(b.vx) < absf(b.vz))
    {
        // mostly driving forward
        float limit = mulK(absf(b.yawRate), kTwoPi);
        limit = float(double(limit) * double(b.yawFactor));
        limit = float(double(limit) * 0.5);
        if (absf(b.vz) < limit && absf(b.vx) < limit)
        {
            float r = absf(b.vz / limit);
            r = 0.980000019f <= r ? 0.980000019f : r;
            b.yawRate = b.yawRate * r;
        }
        else if (bits(absf(b.slipRatio)) < bits(0.2f))
            b.yawRate = b.yawRate * 0.949999988f;
        else
            b.yawRate = b.yawRate * 0.990000010f;
    }
    else if (absf(b.vx) > absf(b.vz))
    {
        // sliding sideways: only when the local velocity is small
        float sq = b.vx * b.vx;
        sq = sq + b.vy * b.vy;
        sq = sq + b.vz * b.vz;
        if (double(float(std::sqrt(double(sq)))) < 2.0)
        {
            dampYaw(b, true);
            const float scale = bits(absf(b.vz)) < bits(5.0f) ? 0.699999988f : 0.800000012f;
            for (float& c : b.worldVelocity)
                c = c * scale;
        }
    }
}

} // namespace lib4speed::physics
