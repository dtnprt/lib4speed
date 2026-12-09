/* lib4speed: sound. The engine plays the car's own samples from the game data (car.bnk in car.viv) like the original (two layers, on and off the throttle, pitch bent by the rpm, cross faded by the smoothed throttle). Tyres, wind and
   impacts are still a procedural stand-in until their banks are done. */
#pragma once
#include "sound_bank.h"

#include <atomic>
#include <cstdio>
#include <cstdint>
#include <memory>
#include <string>

struct SDL_AudioStream;

namespace lib4speed {

struct SoundParams {
    float rpm = 900.f, redline = 6000.f;
    float throttle = 0.f;       // 0..1 (load)
    float speed = 0.f;          // m/s
    float tyreSlide = 0.f;      // 0..1 squeal strength (the stand-in without gen.bnk)
    int tyreSound[2] = {0, 0};          // per axle (front, rear): the surface's tyre sound (car+0x990, 0 = none), from Nfs3Vehicle::tyreSound
    float tyreStrength[2] = {0.f, 0.f}; // 0..10
    float impact = 0.f;         // m/s of a new wall hit (one-shot)
    bool airborne = false;
    int airTicks = 0;           // car+0x164: ticks in the air (the engine's pitch range widens after 5)
    int pedal = -1;             // car+0x508: the smoothed throttle byte 0..255 (-1: from throttle)
    int cylinders = 8;
    float master = 0.6f;
    /* NFS4 police siren: the squared distance in metres of the police car that sounds it (< 0: off), its side
       (-1 left .. 1 right) and the pitch bend 0..127 (64: none; the original's Doppler term is not ported) */
    float sirenDist2 = -1.f;
    float sirenPan = 0.f;
    int sirenBend = 64;
};

class SoundEngine {
public:
    bool init();
    void shutdown();
    void set(const SoundParams& p, float dt = 1.f / 60.f);   // call every frame
    /* the engine samples of a car folder (gamedata/carmodel/<name>): false = no bank, the synthesiser plays */
    bool loadCar(const std::string& carDir);
    /* NFS4: the siren bank (DATA/AUDIO/SFX/SIREN.BNK; samples 0 wail and 1 yelp) */
    bool loadSiren(const std::string& bankPath);
    void setMuted(bool m) { m_muted = m; }
    bool muted() const { return m_muted; }
    bool active() const { return m_stream != nullptr; }
    static void callback(void* user, SDL_AudioStream* stream, int additional, int total);
    /* without a device: renders dt seconds of the mix (44.1 kHz stereo float) into a file, for checks */
    void renderToFile(std::FILE* f, float dt);

private:
    void render(float* out, int frames);
    SDL_AudioStream* m_stream = nullptr;
    std::atomic<bool> m_muted{false};
    // parameters (written by the main thread, read by the audio thread; plain floats are fine for a smooth synth)
    std::atomic<float> m_rpm{900.f}, m_throttle{0.f}, m_speed{0.f}, m_slide{0.f}, m_master{0.6f}, m_redline{6000.f};
    std::atomic<float> m_impactPending{0.f};
    std::atomic<int> m_cyl{8};
    std::atomic<bool> m_air{false};
    // the sampled engine : written at 64 Hz by set, read by the audio thread
    std::shared_ptr<SoundBank> m_bank;
    std::atomic<int> m_bend{64}, m_volOn{0}, m_volOff{0};
    int m_smoothPedal = 0;      // ]
    float m_tickClock = 0.f;
    double m_dumpClock = 0.0;
    struct Voice { const SoundZone* zone = nullptr; double pos = 0.0; int layer = 0; };
    std::vector<Voice> m_voices;
    // the tyres (channels 8 and 10): a sample of gen.bnk per axle, pitch bend and volume per tick
    std::shared_ptr<SoundBank> m_sfx;
    std::atomic<int> m_tyreSample[2] = {-1, -1}, m_tyreBend[2] = {64, 64}, m_tyreVol[2] = {0, 0};
    int m_tyreStarted[2] = {-1, -1};   // main thread: the sample of the channel (])
    struct TyreVoice { int sample = -1; double pos = 0.0; };
    TyreVoice m_tyreVoice[2];
    // the siren : wail (sample 0) for 240..359 ticks, yelp (sample 1) for 120..179, alternating while it sounds
    std::shared_ptr<SoundBank> m_siren;
    std::atomic<int> m_sirenSample{-1}, m_sirenVol{0}, m_sirenBend{64};
    std::atomic<float> m_sirenPan{0.f};
    int m_sirenCount = 0, m_sirenUntil = 0, m_sirenPhase = -1;   // main thread
    uint32_t m_sirenRng = 0x5eed;
    TyreVoice m_sirenVoice;
    // synth state
    double m_phase = 0.0, m_rpmSmooth = 900.0, m_thr = 0.0, m_slideSmooth = 0.0, m_speedSmooth = 0.0;
    float m_burble = 0.f, m_lp1 = 0.f, m_lp2 = 0.f, m_noiseLp = 0.f, m_squealPhase = 0.f, m_impactEnv = 0.f, m_impactPhase = 0.f;
    uint32_t m_rng = 12345u;
    float noise() { m_rng = m_rng * 1664525u + 1013904223u; return float(int32_t(m_rng)) * (1.f / 2147483648.f); }
};

} // namespace lib4speed
