#include "sound.h"

#include <cstring>
#include <filesystem>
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

bool SoundEngine::loadNfs4Car(const std::string& carDir)
{
    const std::string viv = carDir + "/CAR.VIV";
    auto bank = std::make_shared<SoundBank>();
    std::vector<uint8_t> tables[2] = {readFromViv(viv, "careng.ctb"), readFromViv(viv, "careng.ltb")};   // table 0 = ctb, 1 = ltb
    if (!bank->load(readFromViv(viv, "careng.bnk"))) return false;
    for (std::vector<uint8_t>& t : tables)
    {   // "CRDl" version 2: 8 sample ids at 0x20, 8 offsets (each from its own place) of the volume curves at 0x128 and of the
        // bend curves at 0x148, 512 bytes each
        if (t.size() < 0x168 || std::memcmp(t.data(), "CRDl", 4) != 0 || t[4] != 2) return false;
        for (int i = 0; i < 16; ++i)
        {
            const size_t at = 0x128 + 4 * size_t(i);
            uint32_t rel; std::memcpy(&rel, &t[at], 4);
            if (int8_t(t[0x20 + size_t(i & 7)]) >= 0 && at + size_t(rel) + 512 > t.size()) return false;
        }
    }
    // the fade curve is in nfs4.exe (the game folder above DATA/CARS/<NAME>); without it an equal-power fade
    uint8_t gain[128];
    for (int i = 0; i < 128; ++i) gain[i] = uint8_t(std::lrint(127.0 * std::sin(1.5707963267948966 * i / 127.0)));
    {
        std::error_code ec;
        const std::filesystem::path game = std::filesystem::canonical(std::filesystem::path(carDir), ec).parent_path().parent_path().parent_path();
        std::vector<uint8_t> exe;
        for (const auto& e : std::filesystem::directory_iterator(game, ec))
        {
            std::string n = e.path().filename().string();
            for (char& c : n) c = char(std::tolower(static_cast<unsigned char>(c)));
            if (n != "nfs4.exe") continue;
            std::ifstream f(e.path(), std::ios::binary);
            exe.assign(std::istreambuf_iterator<char>(f), {});
        }
        bool found = false;
        if (exe.size() > 0x400 && exe[0] == 'M' && exe[1] == 'Z')
        {
            auto u32 = [&exe](size_t o) { uint32_t v = 0; if (o + 4 <= exe.size()) std::memcpy(&v, &exe[o], 4); return v; };
            auto u16 = [&exe](size_t o) { uint16_t v = 0; if (o + 2 <= exe.size()) std::memcpy(&v, &exe[o], 2); return v; };
            const size_t pe = u32(0x3c);
            const uint32_t base = u32(pe + 52), want = 0x5aed80;
            size_t sec = pe + 24 + u16(pe + 20);
            for (int i = 0; i < u16(pe + 6); ++i, sec += 40)
            {
                const uint32_t va = base + u32(sec + 12), rawSize = u32(sec + 16), raw = u32(sec + 20);
                if (want < va || want + 128 > va + rawSize || size_t(raw) + (want - va) + 128 > exe.size()) continue;
                const uint8_t* g = &exe[size_t(raw) + (want - va)];
                if (g[0] == 0 && g[127] == 127 && g[64] > 64) { std::memcpy(gain, g, 128); found = true; }
            }
        }
        if (!found) SDL_Log("sound: nfs4.exe not found or not recognised in %s, plain fade curve", game.string().c_str());
    }
    if (m_stream) SDL_LockAudioStream(m_stream);
    m_n4Bank = bank;
    m_n4Table[0] = std::move(tables[0]); m_n4Table[1] = std::move(tables[1]);
    std::memcpy(m_n4Gain, gain, 128);
    for (int j = 0; j < 16; ++j) { m_n4On[j] = false; m_n4Vol[j] = 0; m_n4Run[j] = 0; m_n4Sample[j] = int8_t(m_n4Table[j >> 3][0x20 + size_t(j & 7)]); }
    m_voices.clear(); m_bank.reset();
    if (m_stream) SDL_UnlockAudioStream(m_stream);
    return true;
}

/* one tick of the NFS4 engine: the caller's part of (rpm index, levels), the setter and the mixer .
   bend: the rpm * 127 / (redline + 2000) of the caller, 0..100; throttle: the smoothed pedal, 0..127 */
void SoundEngine::tickNfs4(const SoundParams& p, int bend, int throttle)
{
    const int dist = p.interior ? 0 : int(std::max(0.f, p.listenerDist));
    const int dist2 = dist * dist;                       // squared
    constexpr int range = 0x15f9;                        // 75 m squared
    const int near = dist2 < range ? (range - dist2) * 127 / range : 0;
    const int loud = 127 * std::min(std::max((bend + 0x28) * near / 128, 0), 127) >> 7;
    const int level = std::min(std::max(p.carLevel, 0), 127);
    int extra = 0;                                        // closer than 7 m the engine gains up to half its level, inside all of the rest
    if (p.interior) extra = 127 - level;
    else if (dist2 > 0 && dist2 <= 0x31) extra = (level >> 1) * (0x31 - dist2) / 0x31;
    if (extra + level > 127) extra = 127 - level;
    constexpr int engineVolume = 127;                    // the engine volume of the options
    const int master = (level + extra) * engineVolume * loud >> 14;
    // the rpm index: k * (rpm - idle / 2) * 512 / (150 * redline), k = 115
    const int rpm = int(p.rpm), idle = int(p.idleRpm), redline = std::max(1, int(p.redline));
    const int index = std::min(std::max(115 * ((rpm - (idle >> 1)) << 9) / ((redline + (redline >> 1)) * 100), 0), 0x1ff);
    int t = std::min(throttle + (throttle >> 5), 127);
    if (t < 4) t = 0;
    // which side of the car is heard: 30 inside; outside 44 beside the car, more behind it (mono samples: the exhaust), less in
    // front (stereo samples)
    int side = 0x1e;
    if (!p.interior && dist2 != 0)
    {
        const int along = int(p.listenerBehind * float(dist) * 65536.f) / std::max(1, dist);   // / the distance
        side = std::min(std::max((along >> (along < 0 ? 11 : 10)) + 0x2c, 0), 127);
    }
    for (int j = 0; j < 16; ++j)
    {
        const std::vector<uint8_t>& tb = m_n4Table[j >> 3];
        const int i = j & 7, id = int8_t(tb[0x20 + size_t(i)]);
        if (id < 0) continue;
        uint32_t volAt, bendAt;
        std::memcpy(&volAt, &tb[0x128 + 4 * size_t(i)], 4); std::memcpy(&bendAt, &tb[0x148 + 4 * size_t(i)], 4);
        const int curve = int8_t(tb[0x128 + 4 * size_t(i) + volAt + size_t(index)]);
        const int pitch = tb[0x148 + 4 * size_t(i) + bendAt + size_t(index)];
        int v = curve * master >> 7;
        v = m_n4Gain[j >= 8 ? t : 127 - t] * v >> 7;
        if (v == 0)
        {   // the voice stops
            if (m_n4On[j]) { m_n4On[j] = false; m_n4Run[j] = 0; }
            continue;
        }
        if (p.interior) v = v * 5 >> 2;
        v = std::min(v, 127);
        v = m_n4Gain[id >= 0x40 ? (127 - side) >> 1 : side] * v >> 7;
        m_n4Bend[j] = pitch;
        if (!m_n4On[j])
        {   // starts silent, the next ticks bring it up
            m_n4On[j] = true; m_n4Vol[j] = 0; m_n4Out[j] = 0;
            if (++m_n4RunCounter <= 0) m_n4RunCounter = 1;
            m_n4Run[j] = m_n4RunCounter;
            continue;
        }
        if (m_n4Vol[j] > v) m_n4Vol[j] = std::max(m_n4Vol[j] - 2, v);
        else if (m_n4Vol[j] < v) m_n4Vol[j] = std::min(m_n4Vol[j] + 2, v);
        m_n4Out[j] = m_n4Vol[j];
    }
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
        if (m_n4Bank) tickNfs4(p, bend, t);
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
        if (!m_voices.empty() || m_n4Bank) eng = 0.f;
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
    if (m_n4Bank)
        for (int j = 0; j < 16; ++j)
        {   // the NFS4 engine slots: a sample of careng.bnk each, looped, stereo samples as they are
            Nfs4Voice& nv = m_n4Voice[j];
            const int run = m_n4Run[j].load(), sample = m_n4Sample[j].load();
            if (run != nv.run) { nv.run = run; nv.pos = 0.0; }
            if (run == 0 || sample < 0 || size_t(sample) >= m_n4Bank->sounds.size() || m_n4Bank->sounds[size_t(sample)].zones.empty()) continue;
            const SoundZone& z = m_n4Bank->sounds[size_t(sample)].zones[0];
            const int cents = z.baseCents + (m_n4Bend[j].load() - 64) * z.bendRangeCents / 64;
            const double step = std::exp2(double(cents) / 1200.0) * double(z.rate) / double(kRate);
            const float gain = float(m_n4Out[j].load()) / 127.f * float(z.volume) / 127.f * master * 0.5f;
            const int frames0 = int(z.pcm.size()) / z.channels;
            const int loopEnd = z.loopEnd >= 0 ? std::min(z.loopEnd, frames0 - 1) : frames0 - 1;
            for (int i = 0; i < frames; ++i)
            {
                if (nv.pos > double(loopEnd))
                {
                    if (z.loopStart < 0) break;
                    nv.pos -= double(loopEnd + 1 - z.loopStart);
                }
                const int k = int(nv.pos);
                const float f = float(nv.pos - k);
                const int k1 = k + 1 > loopEnd ? (z.loopStart >= 0 ? z.loopStart : k) : k + 1;
                for (int c = 0; c < 2; ++c)
                {
                    const int ch = z.channels == 2 ? c : 0;
                    const float x0 = z.pcm[size_t(k * z.channels + ch)], x1 = z.pcm[size_t(k1 * z.channels + ch)];
                    out[2 * i + c] += (x0 + (x1 - x0) * f) * (1.f / 32768.f) * gain;
                }
                nv.pos += step;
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
