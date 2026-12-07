#include "ground_contact.h"
#include "x87.h"
#include <algorithm>
#include <cstdint>

#include <cmath>

namespace lib4speed::physics {

namespace {
float dot3(const float* a, const float* b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
}

float boxGap(const GroundPlane& plane, const float pos[3], const float axes[9], const float half[3], bool frozen)
{   // sub_4a0440: the projections of the three half sizes on the normal, each stored in single precision
    if (frozen) return 100.f;
    float v[3];
    for (int i = 0; i < 3; ++i) v[i] = dotX(plane.normal, axes + 3 * i) * half[i];
    const float d[3] = {pos[0] - plane.point[0], pos[1] - plane.point[1], pos[2] - plane.point[2]};
    return dotX(plane.normal, d) - ((std::fabs(v[1]) + std::fabs(v[0])) + std::fabs(v[2]));
}

float planeHeight(const GroundPlane& plane, const float pos[3])
{
    const float d[3] = {pos[0] - plane.point[0], pos[1] - plane.point[1], pos[2] - plane.point[2]};
    const float s = dot3(plane.normal, d);
    return pos[1] - s * plane.normal[1];
}

void polygonBasis(const float up[3], const float forward[3], float out[9])
{
    const auto fx = [](float v) { return int64_t(std::lround(v * 65536.f)); };
    const auto mul = [](int64_t a, int64_t b) { return (a * b + 0x8000) >> 16; };
    const int64_t ux = fx(up[0]), uy = fx(up[1]), uz = fx(up[2]), fxx = fx(forward[0]), fy = fx(forward[1]), fz = fx(forward[2]);
    const int64_t r[3] = {mul(uy, fz) - mul(uz, fy), mul(uz, fxx) - mul(ux, fz), mul(ux, fy) - mul(uy, fxx)};
    for (int i = 0; i < 3; ++i) { out[i] = float(r[i]) * (1.f / 65536.f); out[3 + i] = up[i]; out[6 + i] = forward[i]; }
}

namespace {

void toQuaternion(const float m[9], float q[4])
{
    const float trace = m[0] + m[4] + m[8];
    if (trace > 0.f)
    {
        const float s = std::sqrt(1.f + trace), k = 0.5f / s;
        q[3] = 0.5f * s;
        q[0] = (m[5] - m[7]) * k; q[1] = (m[6] - m[2]) * k; q[2] = (m[1] - m[3]) * k;
        return;
    }
    int i = 0;
    if (m[4] > m[0]) i = 1;
    if (m[8] > m[4 * i]) i = 2;
    const int j = (i + 1) % 3, l = (j + 1) % 3;
    float s = std::sqrt(m[4 * i] - (m[4 * j] + m[4 * l]) + 1.f);
    q[i] = 0.5f * s;
    if (s != 0.f) s = 0.5f / s;
    q[3] = (m[3 * j + l] - m[3 * l + j]) * s;
    q[j] = (m[3 * i + j] + m[3 * j + i]) * s;
    q[l] = (m[3 * i + l] + m[3 * l + i]) * s;
}

} // namespace

void mixBasis(const float a[9], const float b[9], float t, float out[9])
{   // sub_4b7680: both to quaternions (sub_4b73c0), spherical interpolation (sub_4b71e0), back (sub_4b7590); the arithmetic in single precision as in the original
    float p[4], q[4], r[4];
    toQuaternion(a, p);
    toQuaternion(b, q);
    float d = ((p[1] * q[1] + p[0] * q[0]) + p[2] * q[2]) + p[3] * q[3];
    if (d < 0.f) { d = -d; for (float& v : q) v = -v; }
    float wa = 1.f - t, wb = t;
    if (double(1.f - d) > 0.0001)
    {   // acos(d) the way the original's library does it: pi/2 - atan2(d, sqrt(1 - d^2)); sine and arc tangent carry full precision into the next operation
        const float root = std::sqrt(1.f - d * d);
        const float angle = float(1.5707963267948966 - std::atan2(double(d), double(root)));
        const float k = float(1.0 / std::sin(double(angle)));
        const float ua = float(double(1.f - t) * angle), ub = float(double(angle) * t);
        wa = float(std::sin(double(ua)) * k);
        wb = float(std::sin(double(ub)) * k);
    }
    for (int i = 0; i < 4; ++i) r[i] = p[i] * wa + q[i] * wb;   // close bases are blended without normalising
    const float x = r[0], y = r[1], z = r[2], w = r[3], x2 = 2.f * x, y2 = 2.f * y, z2 = 2.f * z;
    out[0] = 1.f - y * y2 - z * z2; out[1] = x * y2 + w * z2;       out[2] = x * z2 - w * y2;
    out[3] = x * y2 - w * z2;       out[4] = 1.f - x * x2 - z * z2; out[5] = y * z2 + w * x2;
    out[6] = x * z2 + w * y2;       out[7] = y * z2 - w * x2;       out[8] = 1.f - x * x2 - y * y2;
}

} // namespace lib4speed::physics
