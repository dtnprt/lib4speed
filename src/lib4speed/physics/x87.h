/* lib4speed physics: the original's floating point behaviour. The game sets the x87 to single precision (control word 0x7f, like the 3dfx drivers): every add, sub,
 * mul, div and sqrt rounds to a float; only sin / cos and double constants carry more bits into one operation. So plain float arithmetic in the original's order of
 * operations reproduces it bit for bit (compile without fp contraction). The reference for the parity tests is therefore the game built with WITH_PEDANTIC_FPU. */
#pragma once
#include <cmath>
#include <cstdint>
#include <cstring>
namespace lib4speed::physics {
/* The square root of the fixed point normalisation, a straight line per power of two: for a 16.16 value s in [2^b, 2^(b+1)) the length is
 * (s * slope[b] >> 16) + offset[b]. The slope is the chord of 256 sqrt(s) over the interval, rounded; the offset sits a little above the chord,
 * at kSqrtOffset * 256 sqrt(2^b) (this factor reproduces the original's rounding in every interval). */
constexpr double kSqrtOffset = 0.5940864314;
struct FixedSqrtLines
{
    uint32_t slope[33], offset[33];
    FixedSqrtLines()
    {
        for (int b = 0; b < 33; ++b)
        {
            const double root = std::sqrt(std::ldexp(1.0, b)) * 256.0;   // 256 sqrt(2^b): the 16.16 square root at the start of the interval
            slope[b] = uint32_t(std::lround((std::sqrt(2.0) - 1.0) * root / std::ldexp(1.0, b) * 65536.0));
            offset[b] = uint32_t(std::lround(root * kSqrtOffset));
        }
    }
};
/* normalises a 16.16 fixed point vector in place, the length from the line approximation above */
inline void normaliseFixed(int32_t v[3])
{
    static const FixedSqrtLines lines;
    int32_t x = v[0], y = v[1], z = v[2];
    auto big = [](int32_t a) { return (a > 0 ? a : -a) > 0x1000000; };
    while (big(x) || big(y) || big(z)) { x >>= 1; y >>= 1; z >>= 1; }
    auto sq = [](int32_t a) { return uint32_t((int64_t(a) * a + 0x8000) >> 16); };
    while ((sq(x) >> 2) + (sq(y) >> 2) + (sq(z) >> 2) > 0x40000000u) { x >>= 1; y >>= 1; z >>= 1; }
    const uint32_t sum = sq(x) + sq(y) + sq(z);
    if (sum == 0) return;
    const int bit = 31 - __builtin_clz(sum);
    const int32_t len = int32_t(uint32_t((uint64_t(sum) * lines.slope[bit]) >> 16) + lines.offset[bit]);
    if (len == 0) return;
    v[0] = int32_t((int64_t(x) * 65536) / len); v[1] = int32_t((int64_t(y) * 65536) / len); v[2] = int32_t((int64_t(z) * 65536) / len);
}
inline float dotX(const float* a, const float* b) { return (a[0] * b[0] + a[1] * b[1]) + a[2] * b[2]; }
/* fmul qword [constant] with the FPU in single precision: the exact product is rounded to a float ONCE. float(double product) rounds twice and goes the other way when the
 * product lies a hair beside the middle between two floats, so the double is first rounded to odd (the fma gives the exact error). */
inline float mulK(float a, double k)
{
    double p = double(a) * k;
    const double e = std::fma(double(a), k, -p);
    if (e != 0.0)
    {
        uint64_t bits;
        std::memcpy(&bits, &p, sizeof(bits));
        if (!(bits & 1)) p = std::nextafter(p, e > 0.0 ? HUGE_VAL : -HUGE_VAL);
    }
    return float(p);
}
/* v * M for three consecutive rows of m (the order): out[j] = v0 m[j] + v1 m[3+j] + v2 m[6+j] */
inline void rowTimes(const float* v, const float* m, float* out)
{
    float r[3];
    for (int j = 0; j < 3; ++j) r[j] = (v[0] * m[j] + v[1] * m[3 + j]) + v[2] * m[6 + j];
    for (int j = 0; j < 3; ++j) out[j] = r[j];
}
inline void matMul(const float* a, const float* b, float* out)   // (out may be a or b)
{
    float t[9];
    for (int r = 0; r < 3; ++r) for (int c = 0; c < 3; ++c) t[3 * r + c] = (a[3 * r + 1] * b[3 + c] + a[3 * r] * b[c]) + a[3 * r + 2] * b[6 + c];
    for (int i = 0; i < 9; ++i) out[i] = t[i];
}
/* the coefficients of the series (1 + x)^(-1/2) = sum binom(-1/2, k) x^k: 1, -1/2, 3/8, -5/16 ... (all exact in a float) */
struct InvSqrtSeries
{
    float c[10];
    InvSqrtSeries()
    {
        double v = 1.0;
        for (int k = 0; k < 10; ++k) { c[k] = float(v); v *= -(2.0 * k + 1.0) / (2.0 * k + 2.0); }
    }
};
/* pulls a nearly orthonormal matrix back: M * (1 + A)^(-1/2) with A = M^T M - 1, the series up to A^9 */
inline void orthonormalise(float* m)
{
    static const InvSqrtSeries series;
    const float* coef = series.c;
    static const float one[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
    const float t[9] = {m[0], m[3], m[6], m[1], m[4], m[7], m[2], m[5], m[8]};
    float a[9], p[9], s[9];
    matMul(t, m, a);
    for (int i = 0; i < 9; ++i) { a[i] = a[i] - one[i]; p[i] = s[i] = one[i]; }
    for (int k = 1; k < 10; ++k)
    {
        matMul(p, a, p);
        for (int i = 0; i < 9; ++i) s[i] = s[i] + p[i] * coef[k];
    }
    matMul(m, s, m);
}
inline void crossX(const float* a, const float* b, float* out)
{
    const float r[3] = {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
    for (int i = 0; i < 3; ++i) out[i] = r[i];
}
inline void normaliseX(float* v)
{
    const float len = std::sqrt((v[1] * v[1] + v[0] * v[0]) + v[2] * v[2]);
    if (len == 0.f) return;
    const float k = 1.f / len;
    for (int i = 0; i < 3; ++i) v[i] = v[i] * k;
}
// the game's exp (fldl2e, fmulp, frndint, f2xm1, fld1, faddp, fscale) with the FPU in single precision: the product with log2(e) and the sum 1 + (2^f - 1) are rounded to single
inline float expGame(double x)
{
    const float t = float(x * 1.4426950408889634074);
    const float n = std::nearbyint(t);
    const float r = float(1.0 + std::expm1(double(t - n) * 0.69314718055994530942));
    return std::ldexp(r, int(n));
}

}
