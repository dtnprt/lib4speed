#include "dashboard.h"

#include <Shared/FSH/FshArchive.h>

#include <algorithm>
#include <cmath>

namespace lib4speed {

namespace {
// geometry in the 640x480 picture of the original (measured on its screenshot and the dial scales of dash.qfs)
const float kTachHub[2] = {243.5f, 363.5f}, kSpeedHub[2] = {294.0f, 363.5f};
const float kNeedleLen = 28.f, kNeedleTail = 4.f, kNeedleWidth = 1.8f;
const float kTachZeroDeg = 234.f, kTachDegPerK = 24.f;           // 0 rpm at about 8 o'clock, clockwise from up; 7000 rpm = 402 deg
const float kSpeedZeroDeg = 256.5f, kSpeedDegPerMph = 1.54f;     // the dial counts mph, 0 .. 150
const float kWheelCentre[2] = {270.f, 431.f};                    // steering wheel sprite centre on the dash picture
const float kWheelLockDeg = 90.f;                                // wheel turn at full lock (not measured)
}

bool Dashboard::load(Backend& backend, const std::string& path)
{
    LibOpenNFS::Shared::FshArchive a;
    if (!a.Load(path) || a.TextureCount() < 2)
        return false;
    const auto dash = a.GetTexture(size_t(0)).ToRGBA();
    const auto wheel = a.GetTexture(size_t(1)).ToRGBA();
    m_dash = backend.uploadSprite(a.GetTexture(size_t(0)).Width(), a.GetTexture(size_t(0)).Height(), dash.data());
    m_wheelW = a.GetTexture(size_t(1)).Width(); m_wheelH = a.GetTexture(size_t(1)).Height();
    m_wheel = backend.uploadSprite(m_wheelW, m_wheelH, wheel.data());
    return m_dash != 0 && m_wheel != 0;
}

std::vector<Sprite> Dashboard::build(int width, int height, float rpm, float speedKmh, float steer) const
{
    std::vector<Sprite> out;
    if (!m_dash) return out;
    const float k = float(height) / 480.f, x0 = (float(width) - 640.f * k) * 0.5f;
    const auto sx = [&](float x) { return x0 + x * k; };
    const auto sy = [&](float y) { return y * k; };
    // widescreen: the picture's outermost columns are stretched to the window edges (the original shows plain bars)
    if (x0 > 0.5f)
    {
        Sprite l; l.tex = m_dash; l.x = 0; l.y = 0; l.w = x0 + 1.f; l.h = 480.f * k; l.u0 = 0.f; l.u1 = 1.f / 640.f; out.push_back(l);
        Sprite r = l; r.x = x0 + 640.f * k - 1.f; r.w = x0 + 1.f; r.u0 = 639.f / 640.f; r.u1 = 1.f; out.push_back(r);
    }
    Sprite d; d.tex = m_dash; d.x = x0; d.y = 0; d.w = 640.f * k; d.h = 480.f * k; out.push_back(d);
    const auto needle = [&](const float hub[2], float deg)
    {
        Sprite n; n.tex = 0;
        n.w = (kNeedleLen + kNeedleTail) * k; n.h = kNeedleWidth * k;
        n.x = sx(hub[0]) - kNeedleTail * k; n.y = sy(hub[1]) - n.h * 0.5f;      // pointing right (3 o'clock) before the turn
        n.pivotX = kNeedleTail / (kNeedleLen + kNeedleTail); n.pivotY = 0.5f;
        n.angleDeg = deg - 90.f;                                                 // dial angles count clockwise from 12 o'clock
        n.rgba[0] = 1.f; n.rgba[1] = 0.45f; n.rgba[2] = 0.1f; n.rgba[3] = 1.f;
        out.push_back(n);
    };
    needle(kTachHub, kTachZeroDeg + kTachDegPerK * std::min(rpm, 7500.f) / 1000.f);
    needle(kSpeedHub, kSpeedZeroDeg + kSpeedDegPerMph * std::min(speedKmh / 1.609344f, 160.f));
    Sprite w; w.tex = m_wheel; w.w = float(m_wheelW) * k; w.h = float(m_wheelH) * k;
    w.x = sx(kWheelCentre[0]) - w.w * 0.5f; w.y = sy(kWheelCentre[1]) - w.h * 0.5f;
    w.angleDeg = -steer * kWheelLockDeg;   // steer > 0 = left = counter clockwise
    out.push_back(w);
    return out;
}

} // namespace lib4speed
