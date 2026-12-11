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
       (-1 left .. 1 right) and the pitch bend 0..127 (64: none; the Doppler term) */
    float sirenDist2 = -1.f;
    float sirenPan = 0.f;
    int sirenBend = 64;
    /* NFS4 engine tables: the idle rpm (perf+0x174), an in-car view (1 or 2), the listener's distance in
       metres and where it is (the cosine to the car's rear: 1 straight behind, -1 in front), the car's own level (table, 70
       for most cars) */
    float idleRpm = 900.f;
    bool interior = false;
    float listenerDist = 0.f;
    float listenerBehind = 0.f;
    /* NFS4: the other cars' engines: per car the squared distance in metres to the listener (the player's car),
       its side (-1 left .. 1 right), the Doppler factor of (16.16: 220 / (220 + receding speed)), rpm, redline (perf+0x178),
       speed in m/s, the bank of loadOpponentBank (-1: none), whether it is a police car (car+0x1f8 bit 0x10) and its horn sounds
       (car+0x456) */
    struct OtherCar { int id = -1, bank = -1; float dist2 = 0.f, pan = 0.f; int doppler = 65536; float rpm = 0.f, redline = 6000.f, speed = 0.f; bool police = false, horn = false; };
    static constexpr int kOtherCars = 16;
    OtherCar others[kOtherCars];
    int otherCount = 0;
    int startIn = 0;            // ticks until the green light (> 0: the countdown, the opponents rev on the grid)
    float carSpeed = 0.f;       // NFS4: the own car's speed in m/s (car+0x43c) for the wind voice
    float engineDamage = 0.f;   // NFS4: car+0x57c, 0..1 (above 0.5 the engine stutters and backfires); 0 with the damage option off
    bool horn = false;          // NFS4: the driver's horn (car+0x456 of the own car)
    bool covered = false;       // NFS4: a covered road under the car (polygon flag 0x20 or the slice side kind 2), the wind + 30
    bool flatRolling = false;   // NFS4: a flat tyre on the ground, upright, above 5 m/s (the second bump 0x1d)
    bool puncture = false;      // NFS4: the own car's tyres were just punctured (sound kind 6 id 0x16: sample 0x12)
    int rimScrape = 0;          // NFS4: ticks a flat tyre's rim scraped (kind 5 id 0x14, strength 0)
    uint32_t impactKind = 0;    // NFS4: the original's hit type of `impact` (0x3xxxx road | kind, 0x4xxxx vroad wall | side kind, 0x5xxxx car, 0x6xxxx object)
    int slice = -1;             // NFS4: the own car's slice (car+0xf8) on the virtual road (bridge rumble)
    int track = -1;             // NFS4: the game's track number (3 Park, 6 Snowy: bridge rumble; 0x12 Empire: no bumps)
    int roadKind = 1;           // NFS4: car+0x1d8, the road kind under the car (wind, bumps, impact ids)
    int weatherSet = 0;         // NFS4: car+0xe0, 0 dry, 1 / 2 the wet surface records (0 in tunnels)
};

class SoundEngine {
public:
    bool init();
    void shutdown();
    void set(const SoundParams& p, float dt = 1.f / 60.f);   // call every frame
    /* the engine samples of a car folder (gamedata/carmodel/<name>): false = no bank, the synthesiser plays */
    bool loadCar(const std::string& carDir);
    /* NFS4: the engine of a car folder (DATA/CARS/<NAME>/CAR.VIV: careng.bnk with the tables careng.ctb, off the throttle, and
       careng.ltb, on it); false = not there */
    bool loadNfs4Car(const std::string& carDir);
    /* NFS4: ocareng.bnk of a car folder (CAR.VIV), the sound of that car as an opponent; the index for SoundParams::OtherCar::bank,
       without one GENOCAR.BNK (-1 if that is missing too). A folder is loaded once. */
    int loadOpponentBank(const std::string& carDir);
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
    // the sampled engine: written at 64 Hz by set, read by the audio thread
    std::shared_ptr<SoundBank> m_bank;
    std::atomic<int> m_bend{64}, m_volOn{0}, m_volOff{0};
    int m_smoothPedal = 0;      // ]
    float m_tickClock = 0.f;
    double m_dumpClock = 0.0;
    struct Voice { const SoundZone* zone = nullptr; double pos = 0.0; int layer = 0; };
    std::vector<Voice> m_voices;
    // the NFS4 engine (mixer): 16 slots, 0..7 of careng.ctb and 8..15 of careng.ltb, each a sample with a volume and a
    // pitch bend curve over the rpm index 0..511
    std::shared_ptr<SoundBank> m_n4Bank;
    std::vector<uint8_t> m_n4Table[2];
    uint8_t m_n4Gain[128] = {};          // the volume curve of the fades
    int m_n4Vol[16] = {};                // main thread: the slot's volume now (steps of 2 per tick)
    bool m_n4On[16] = {};
    std::atomic<int> m_n4Run[16] = {}, m_n4Out[16] = {}, m_n4Bend[16] = {};   // run: 0 = silent, a new number = starts again
    std::atomic<int> m_n4Sample[16] = {};
    struct Nfs4Voice { int run = 0; double pos = 0.0; };
    Nfs4Voice m_n4Voice[16];
    int m_n4RunCounter = 0;
    void tickNfs4(const SoundParams& p, int bend, int throttle);
    // the tyres (channels 8 and 10): a sample of gen.bnk per axle, pitch bend and volume per tick
    std::shared_ptr<SoundBank> m_sfx;
    std::atomic<int> m_tyreSample[2] = {-1, -1}, m_tyreBend[2] = {64, 64}, m_tyreVol[2] = {0, 0};
    int m_tyreStarted[2] = {-1, -1};   // main thread: the sample of the channel (])
    struct TyreVoice { int sample = -1; double pos = 0.0; };
    TyreVoice m_tyreVoice[2];
    // the other cars' engines (picks the 4 nearest within 75 m; per slot): the bank (ocareng.bnk) and sample, pitch
    // bend, volume and side per slot; on the grid the first three slots rev by themselves (record + slot * 28)
    std::vector<std::shared_ptr<SoundBank>> m_oppBanks;
    std::vector<std::string> m_oppBankDirs;
    struct OppSlot { int car = -1; int rpm = 0, delta = 0, low = 0, high = 0, wait = 0, count = 0, revUntil = 0; };
    static constexpr int kOppSlots = 4;
    OppSlot m_oppSlot[kOppSlots];
    int m_oppClock = 0, m_oppStartAt = -1;
    uint32_t m_oppRng = 0x1234567u;
    static constexpr int kOppVoices = 2 * kOppSlots;   // per slot the engine (channel slot + 4) and the horn (channel slot + 0x1b)
    std::atomic<int> m_oppBank[kOppVoices] = {-1, -1, -1, -1, -1, -1, -1, -1}, m_oppSample[kOppVoices] = {-1, -1, -1, -1, -1, -1, -1, -1},
                     m_oppBend[kOppVoices] = {64, 64, 64, 64, 64, 64, 64, 64}, m_oppVol[kOppVoices] = {};
    std::atomic<float> m_oppPan[kOppVoices] = {};
    struct OppVoice { int bank = -1, sample = -1; double pos = 0.0; };
    OppVoice m_oppVoice[kOppVoices];
    int m_levels[2][50] = {};   // NFS4: of nfs4.exe, the engine levels of a car (own / as an opponent) by serial
    int m_carLevel = 70;        // the own car's level
    std::vector<int> m_oppLevel;   // per m_oppBanks entry: its car's opponent level (70 for GEN.BNK / GENOCAR.BNK)
    int oppLevel(int bank) const { return bank >= 0 && size_t(bank) < m_oppLevel.size() ? m_oppLevel[size_t(bank)] : 70; }
    int nfs4Level(const std::string& carDir, bool opponent) const;
    int m_genocarBank = -1;   // NFS4: DATA/AUDIO/SFX/GENOCAR.BNK in m_oppBanks, the bank of cars without ocareng.bnk (traffic)
    int m_genBank = -1;   // NFS4: DATA/AUDIO/SFX/GEN.BNK in m_oppBanks (bank slot 2 of the original: wind, police, horns 0xa / 0xb)
    bool m_nfs4 = false;  // NFS4 levels for the tyre channels
    std::atomic<int> m_windVol{0};   // NFS4: the wind (GEN.BNK sample 0, -> voice)
    TyreVoice m_windVoice;
    void tickOpponents(const SoundParams& p);
    /* one-shot voices: a GEN.BNK sample played once: pitch bend (64 = its own), level 0..127, side -1..1. The main thread
       fills m_shotQueue under the stream lock, the mixer takes it over into m_shots */
    struct Shot { int sample = -1, bend = 64, vol = 0; float pan = 0.f; double pos = 0.0; int channel = -1; };
    static constexpr int kShots = 8;
    Shot m_shots[kShots], m_shotQueue[kShots];
    int m_shotQueued = 0;
    void playShot(int sample, int bend, int vol, float pan, int channel = -1);   // channel >= 0: replaces the shot on that channel
    std::atomic<int> m_windBend{64};   // NFS4: the wind's pitch (0x40, 0x18 on the rough road kinds)
    int m_bumpCounter = 0;             // ticks between the road bumps
    std::atomic<int> m_hornVol{0};   // NFS4: the own horn: careng.bnk sample 3 on channel 0x10, looped while held
    TyreVoice m_hornVoice;
    int m_rumble = 0, m_rumbleSlice = -1;   // NFS4 bridge rumble and the slice it last saw
    int m_lastImpactSample = 0x63;   // (starts at 0x63): the impact sample of the last hit (avoids repeating it)
    int impactSample(int strength, int id);   // for kind 5
    int oppRand() { m_oppRng = m_oppRng * 1103515245u + 12345u; return int((m_oppRng >> 16) & 0x7fff); }
    // the siren: wail (sample 0) for 240..359 ticks, yelp (sample 1) for 120..179, alternating while it sounds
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
