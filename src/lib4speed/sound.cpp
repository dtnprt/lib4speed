#include "sound.h"

#include <SDL3/SDL.h>

#include <algorithm>
#include <cmath>
#include <vector>

namespace lib4speed {

namespace {
constexpr int kRate = 44100;
}

bool SoundEngine::init()
{
    if (!SDL_InitSubSystem(SDL_INIT_AUDIO))
        return false;
    SDL_AudioSpec spec;
    SDL_zero(spec);
    spec.format = SDL_AUDIO_F32;
    spec.channels = 1;
    spec.freq = kRate;
    m_stream = SDL_OpenAudioDeviceStream(SDL_AUDIO_DEVICE_DEFAULT_PLAYBACK, &spec, &SoundEngine::callback, this);
    if (!m_stream)
    {
        SDL_Log("sound: no audio device (%s)", SDL_GetError());
        return false;
    }
    SDL_ResumeAudioStreamDevice(m_stream);
    return true;
}

void SoundEngine::shutdown()
{
    if (m_stream) { SDL_DestroyAudioStream(m_stream); m_stream = nullptr; }
}

void SoundEngine::set(const SoundParams& p)
{
    m_rpm = p.rpm; m_redline = std::max(1000.f, p.redline); m_throttle = p.throttle; m_speed = p.speed; m_slide = p.tyreSlide;
    m_master = p.master; m_cyl = p.cylinders; m_air = p.airborne;
    if (p.impact > 0.f) m_impactPending = std::max(m_impactPending.load(), p.impact);
}

void SoundEngine::callback(void* user, SDL_AudioStream* stream, int additional, int)
{
    SoundEngine* self = static_cast<SoundEngine*>(user);
    int frames = additional / int(sizeof(float));
    std::vector<float> buf(size_t(std::max(0, std::min(frames, 8192))));
    while (frames > 0)
    {
        const int n = std::min<int>(frames, int(buf.size()));
        self->render(buf.data(), n);
        SDL_PutAudioStreamData(stream, buf.data(), n * int(sizeof(float)));
        frames -= n;
    }
}

void SoundEngine::render(float* out, int frames)
{
    const double rpmTarget = m_rpm.load(), thrTarget = m_throttle.load(), slideTarget = m_slide.load(), speedTarget = std::fabs(m_speed.load());
    const float master = m_muted ? 0.f : m_master.load();
    const int cyl = std::max(2, m_cyl.load());
    const float redline = m_redline.load();
    const bool air = m_air.load();
    float impact = m_impactPending.exchange(0.f);
    if (impact > 0.f) { m_impactEnv = std::min(1.f, 0.25f + impact / 20.f); m_impactPhase = 0.f; }
    for (int i = 0; i < frames; ++i)
    {
        // smooth the controls (the block rate is much lower than the sample rate)
        m_rpmSmooth += (rpmTarget - m_rpmSmooth) * 0.0006;
        m_thr += (thrTarget - m_thr) * 0.0008;
        m_slideSmooth += (slideTarget - m_slideSmooth) * 0.0015;
        m_speedSmooth += (speedTarget - m_speedSmooth) * 0.0005;
        // engine: additive harmonics of the firing frequency (cylinders/2 pulses per revolution) with a spectral tilt that opens up with load and rpm,
        // a sub-harmonic (half firing order) for the burble and a little slow random jitter so it does not sound like a test tone
        const double f = std::max(10.0, m_rpmSmooth / 60.0 * cyl * 0.5);
        m_phase += f / kRate;
        if (m_phase >= 1.0) m_phase -= 1.0;
        const float rpmN = std::min(1.2f, float(m_rpmSmooth) / redline);
        const float thr = float(m_thr);
        const float brightness = 0.35f + 1.1f * thr + 0.8f * rpmN;            // harmonics decay as k^-brightness-ish
        float eng = 0.f;
        const float limit = 0.45f * kRate / float(f);                         // keep harmonics below ~0.45 Nyquist
        for (int k = 1; k <= 14; ++k)
        {
            if (float(k) > limit) break;
            const float amp = std::pow(float(k), -1.6f + 0.9f * brightness) * (k & 1 ? 1.f : 0.8f);
            eng += amp * std::sin(6.2831853f * float(std::fmod(m_phase * k, 1.0)) + 0.7f * float(k));
        }
        m_burble += (noise() - m_burble) * 0.0008f;
        eng += 0.9f * std::sin(3.14159265f * float(m_phase) * 2.f * 0.5f + 6.2831853f * m_burble) * (0.4f + 0.6f * thr);   // half order
        m_lp1 += 0.12f * (eng - m_lp1);                                          // take the edge off
        eng = m_lp1 * (0.10f + 0.12f * thr) * (0.6f + 0.6f * rpmN);
        // wind / road noise with speed
        m_noiseLp += 0.02f * (noise() - m_noiseLp);
        m_lp2 += 0.01f * (m_noiseLp - m_lp2);
        const float windGain = std::min(1.f, float(m_speedSmooth) / 80.f);
        float wind = m_lp2 * 2.5f * windGain * windGain * (air ? 0.5f : 1.f);
        // tyre squeal: a wobbling tone around 1.1-1.9 kHz mixed with noise
        float squeal = 0.f;
        if (m_slideSmooth > 0.01)
        {
            const float fs = 1100.f + 600.f * std::min(1.f, float(m_speedSmooth) / 40.f);
            m_squealPhase += fs / kRate + 0.003f * noise();
            if (m_squealPhase >= 1.f) m_squealPhase -= 1.f;
            squeal = float(m_slideSmooth) * (0.05f * std::sin(6.2831853f * m_squealPhase) + 0.03f * noise());
        }
        // wall impact: decaying low thump plus a noise burst
        float hit = 0.f;
        if (m_impactEnv > 0.001f)
        {
            m_impactPhase += 90.f / kRate;
            hit = m_impactEnv * (0.7f * std::sin(6.2831853f * m_impactPhase) + 0.5f * noise());
            m_impactEnv *= 0.99955f;
        }
        float s = (eng + wind + squeal + hit) * master;
        out[i] = std::max(-1.f, std::min(1.f, s));
    }
}

} // namespace lib4speed
