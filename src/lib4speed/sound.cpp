#include "sound.h"

#include <fstream>
#include "physics/original_data.h"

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
    spec.channels = 2;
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

bool SoundEngine::loadCar(const std::string& carDir)
{
    auto bank = std::make_shared<SoundBank>();
    if (!bank->load(readFromViv(carDir + "/car.viv", "car.bnk")) || bank->sounds.size() < 2 || bank->sounds[0].zones.empty() || bank->sounds[1].zones.empty())
    {
        SDL_Log("sound: no engine samples in %s/car.viv, synthesised engine", carDir.c_str());
        return false;
    }
    {   // the general sound effects (slot 2 of the original: gamedata/audio/sfx/gen.bnk): tyres, ...
        auto sfx = std::make_shared<SoundBank>();
        std::ifstream f(carDir + "/../../audio/sfx/gen.bnk", std::ios::binary);
        const std::vector<uint8_t> bytes((std::istreambuf_iterator<char>(f)), {});
        if (sfx->load(bytes) && sfx->sounds.size() > 47) { if (m_stream) SDL_LockAudioStream(m_stream); m_sfx = sfx; if (m_stream) SDL_UnlockAudioStream(m_stream); }
        else SDL_Log("sound: no gamedata/audio/sfx/gen.bnk next to %s, synthesised tyres", carDir.c_str());
    }
    std::vector<Voice> voices;
    for (int layer = 0; layer < 2; ++layer)   // = sample 0 (on the throttle), = sample 1 (off)
        for (const SoundZone& z : bank->sounds[size_t(layer)].zones) voices.push_back({&z, 0.0, layer});
    if (m_stream) SDL_LockAudioStream(m_stream);
    m_bank = bank;
    m_voices = std::move(voices);
    if (m_stream) SDL_UnlockAudioStream(m_stream);
    return true;
}

bool SoundEngine::loadSiren(const std::string& bankPath)
{
    std::ifstream f(bankPath, std::ios::binary);
    const std::vector<uint8_t> bytes((std::istreambuf_iterator<char>(f)), {});
    auto bank = std::make_shared<SoundBank>();
    if (!bank->load(bytes) || bank->sounds.size() < 2 || bank->sounds[0].zones.empty() || bank->sounds[1].zones.empty())
    {
        SDL_Log("sound: no siren samples in %s", bankPath.c_str());
        return false;
    }
    if (m_stream) SDL_LockAudioStream(m_stream);
    m_siren = bank;
    if (m_stream) SDL_UnlockAudioStream(m_stream);
    return true;
}

void SoundEngine::set(const SoundParams& p, float dt)
{
    m_rpm = p.rpm; m_redline = std::max(1000.f, p.redline); m_throttle = p.throttle; m_speed = p.speed; m_slide = p.tyreSlide;
    m_master = p.master; m_cyl = p.cylinders; m_air = p.airborne;
    if (p.impact > 0.f) m_impactPending = std::max(m_impactPending.load(), p.impact);
    // the engine voice, at the game's tick rate
    m_tickClock += std::min(dt, 0.25f);
    while (m_tickClock >= 1.f / 64.f)
    {
        m_tickClock -= 1.f / 64.f;
        int range = int(p.redline) + 2000;   // car+0x528 -> +0x1c4 (redline) + 2000
        if (p.airTicks > 5) range -= 500;    // in the air the pitch climbs higher
        const int param = int(std::max(0.f, p.rpm)) * 127 / std::max(1, range);
        const int bend = std::min(std::max(param, 0), 100);   // x the Doppler factor (1 for the own car), 0..100
        const int pedal = p.pedal >= 0 ? std::min(p.pedal, 255) : int(std::lrint(std::min(std::max(p.throttle, 0.f), 1.f) * 255.f));
        // up by half the difference, down by an eighth
        if (pedal >= m_smoothPedal) m_smoothPedal += (pedal - m_smoothPedal) / 2;
        else m_smoothPedal += (pedal - m_smoothPedal) / 8;
        const int t = std::min(m_smoothPedal, 255) >> 1;
        const uint8_t* fade = physics::originalData().engineFade;
        const int v = std::min(std::max((bend + 0x28) * 127 >> 7, 0), 127);   // louder with the rpm (x the distance attenuation: 127 for the own car)
        const int on = fade[t] * v >> 7, off = fade[128 - t] * v >> 7;
        constexpr int engineVolume = 127, near = 0x41 + 0x32;   // the engine volume slider, the own car's distance term
        m_bend = bend;
        m_volOn = engineVolume * near * on >> 14;
        m_volOff = engineVolume * near * off >> 14;
        // the tyres: for the own car (distance term 127), sample by surface (kind 6)
        constexpr int sfxVolume = 95;   // the effects slider
        for (int a = 0; a < 2; ++a)
        {
            if (p.tyreSound[a] == 0) { m_tyreStarted[a] = -1; m_tyreSample[a] = -1; continue; }   // the voice stops
            int sample = 0x2c;
            switch (p.tyreSound[a]) { case 1: sample = 0x2a; break; case 2: sample = 0x2f; break; case 3: sample = 0x2d; break; case 4: sample = 0x2e; break;
                                      case 7: sample = 0x29; break; case 14: sample = 0x2b; break; default: break; }
            const int fixed = int(std::lrint(double(std::min(std::max(p.tyreStrength[a], 0.f), 10.f)) * 65536.0));
            if (fixed <= 0) { m_tyreStarted[a] = -1; m_tyreSample[a] = -1; continue; }
            const int v = std::min(int(int64_t(fixed) * 127 / 0xa0000), 127);
            int bend = v, vol = 127 * v / 127;
            if (sample == 0x2e) bend = std::min(bend, 64);
            if (sample == 0x2c) bend = std::max(bend - 60, 0);
            if (m_tyreStarted[a] != sample)
            {   // a new sample starts silent at the middle pitch, the next tick sets both
                m_tyreStarted[a] = sample;
                m_tyreBend[a] = 64; m_tyreVol[a] = 0; m_tyreSample[a] = sample;
                continue;
            }
            m_tyreBend[a] = bend;
            m_tyreVol[a] = vol * sfxVolume * 63 >> 14;   // channels 8..11: SNDvol(x * * 63 >> 14)
        }
        // the siren (->): audible within 75 m, the volume falls with the squared distance
        if (!m_siren || p.sirenDist2 < 0.f)
        {   // the voice stops
            m_sirenPhase = -1; m_sirenSample = -1;
        }
        else
        {
            const int vol = std::max(0, int((5625.f - std::min(p.sirenDist2, 5625.f)) * 127.f / 5625.f));
            auto rnd = [this](int n) { m_sirenRng = m_sirenRng * 1103515245u + 12345u; return int((m_sirenRng >> 16) % uint32_t(n)); };
            if (m_sirenPhase < 0) { m_sirenPhase = 0; m_sirenCount = 0; m_sirenUntil = 240 + rnd(120); }   // starts with the wail
            else if (++m_sirenCount == m_sirenUntil)
            {
                m_sirenPhase ^= 1; m_sirenCount = 0;
                m_sirenUntil = m_sirenPhase == 0 ? 240 + rnd(120) : 120 + rnd(60);
            }
            m_sirenSample = m_sirenPhase;
            m_sirenVol = vol * sfxVolume * 63 >> 14;
            m_sirenBend = std::min(std::max(p.sirenBend, 0), 127);
            m_sirenPan = std::min(std::max(p.sirenPan, -1.f), 1.f);
        }
    }
}

void SoundEngine::renderToFile(std::FILE* f, float dt)
{
    m_dumpClock += double(dt) * kRate;
    const int n = int(m_dumpClock);
    m_dumpClock -= n;
    if (n <= 0) return;
    std::vector<float> buf(2 * size_t(n));
    render(buf.data(), n);
    std::fwrite(buf.data(), sizeof(float), buf.size(), f);
}

void SoundEngine::callback(void* user, SDL_AudioStream* stream, int additional, int)
{
    SoundEngine* self = static_cast<SoundEngine*>(user);
    int frames = additional / int(2 * sizeof(float));
    std::vector<float> buf(2 * size_t(std::max(0, std::min(frames, 8192))));
    while (frames > 0)
    {
        const int n = std::min<int>(frames, int(buf.size() / 2));
        self->render(buf.data(), n);
        SDL_PutAudioStreamData(stream, buf.data(), n * int(2 * sizeof(float)));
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
        if (!m_voices.empty()) eng = 0.f;
        if (m_sfx) squeal = 0.f;
        float s = (eng + wind + squeal + hit) * master;
        out[2 * i] = s;
        out[2 * i + 1] = s;
    }
    if (!m_voices.empty())
    {   // the sampled engine: each zone resampled by 2^(cents / 1200), looped between its loop points
        const int bend = m_bend.load();
        const float vols[2] = {float(m_volOn.load()) / 127.f, float(m_volOff.load()) / 127.f};
        for (Voice& vc : m_voices)
        {
            const SoundZone& z = *vc.zone;
            const int cents = z.baseCents + (bend - 64) * z.bendRangeCents / 64;
            const double step = std::exp2(double(cents) / 1200.0) * double(z.rate) / double(kRate);
            const float gain = vols[vc.layer] * float(z.volume) / 127.f * master * 0.5f;
            const int frames0 = int(z.pcm.size()) / z.channels;
            const int loopEnd = z.loopEnd >= 0 ? std::min(z.loopEnd, frames0 - 1) : frames0 - 1;
            for (int i = 0; i < frames; ++i)
            {
                if (vc.pos > double(loopEnd))
                {
                    if (z.loopStart < 0) break;
                    vc.pos -= double(loopEnd + 1 - z.loopStart);
                }
                const int k = int(vc.pos);
                const float f = float(vc.pos - k);
                const int k1 = k + 1 > loopEnd ? (z.loopStart >= 0 ? z.loopStart : k) : k + 1;
                for (int c = 0; c < 2; ++c)
                {
                    const int ch = z.channels == 2 ? c : 0;
                    const float a = z.pcm[size_t(k * z.channels + ch)], b2 = z.pcm[size_t(k1 * z.channels + ch)];
                    out[2 * i + c] += (a + (b2 - a) * f) * (1.f / 32768.f) * gain;
                }
                vc.pos += step;
            }
        }
    }
    if (m_sfx)
        for (int a = 0; a < 2; ++a)
        {   // the tyre voices: one zone of a gen.bnk sound, pitch bent like the engine, looped
            TyreVoice& tv = m_tyreVoice[a];
            const int sample = m_tyreSample[a].load();
            if (sample != tv.sample) { tv.sample = sample; tv.pos = 0.0; }
            if (sample < 0 || size_t(sample) >= m_sfx->sounds.size() || m_sfx->sounds[size_t(sample)].zones.empty()) continue;
            const SoundZone& z = m_sfx->sounds[size_t(sample)].zones[0];
            const int cents = z.baseCents + (m_tyreBend[a].load() - 64) * z.bendRangeCents / 64;
            const double step = std::exp2(double(cents) / 1200.0) * double(z.rate) / double(kRate);
            const float gain = float(m_tyreVol[a].load()) / 127.f * float(z.volume) / 127.f * master * 0.5f;
            const int frames0 = int(z.pcm.size()) / z.channels;
            const int loopEnd = z.loopEnd >= 0 ? std::min(z.loopEnd, frames0 - 1) : frames0 - 1;
            for (int i = 0; i < frames; ++i)
            {
                if (tv.pos > double(loopEnd))
                {
                    if (z.loopStart < 0) break;
                    tv.pos -= double(loopEnd + 1 - z.loopStart);
                }
                const int k = int(tv.pos);
                const float f = float(tv.pos - k);
                const int k1 = k + 1 > loopEnd ? (z.loopStart >= 0 ? z.loopStart : k) : k + 1;
                for (int c = 0; c < 2; ++c)
                {
                    const int ch = z.channels == 2 ? c : 0;
                    const float x0 = z.pcm[size_t(k * z.channels + ch)], x1 = z.pcm[size_t(k1 * z.channels + ch)];
                    out[2 * i + c] += (x0 + (x1 - x0) * f) * (1.f / 32768.f) * gain;
                }
                tv.pos += step;
            }
        }
    if (m_siren)
    {   // the siren voice: sample 0 or 1 of the siren bank, looped, panned
        TyreVoice& sv = m_sirenVoice;
        const int sample = m_sirenSample.load();
        if (sample != sv.sample) { sv.sample = sample; sv.pos = 0.0; }
        if (sample >= 0 && size_t(sample) < m_siren->sounds.size() && !m_siren->sounds[size_t(sample)].zones.empty())
        {
            const SoundZone& z = m_siren->sounds[size_t(sample)].zones[0];
            const int cents = z.baseCents + (m_sirenBend.load() - 64) * z.bendRangeCents / 64;
            const double step = std::exp2(double(cents) / 1200.0) * double(z.rate) / double(kRate);
            const float gain = float(m_sirenVol.load()) / 127.f * float(z.volume) / 127.f * master * 0.5f;
            const float pan = m_sirenPan.load();
            const float side[2] = {std::sqrt(0.5f * (1.f - pan)), std::sqrt(0.5f * (1.f + pan))};
            const int frames0 = int(z.pcm.size()) / z.channels;
            const int loopEnd = z.loopEnd >= 0 ? std::min(z.loopEnd, frames0 - 1) : frames0 - 1;
            for (int i = 0; i < frames; ++i)
            {
                if (sv.pos > double(loopEnd))
                {
                    if (z.loopStart < 0) break;
                    sv.pos -= double(loopEnd + 1 - z.loopStart);
                }
                const int k = int(sv.pos);
                const float f = float(sv.pos - k);
                const int k1 = k + 1 > loopEnd ? (z.loopStart >= 0 ? z.loopStart : k) : k + 1;
                const float x0 = z.pcm[size_t(k * z.channels)], x1 = z.pcm[size_t(k1 * z.channels)];
                const float x = (x0 + (x1 - x0) * f) * (1.f / 32768.f) * gain;
                out[2 * i] += x * side[0] * 1.41421356f;
                out[2 * i + 1] += x * side[1] * 1.41421356f;
                sv.pos += step;
            }
        }
    }
    for (int i = 0; i < 2 * frames; ++i) out[i] = std::max(-1.f, std::min(1.f, out[i]));
}

} // namespace lib4speed
