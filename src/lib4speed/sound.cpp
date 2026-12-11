#include "sound.h"

#include <cstring>
#include <filesystem>
#include <fstream>
#include "physics/original_data.h"
#include "nfs4_exe.h"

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

/* NFS4: the serial number of a car (carp.txt in CAR.VIV, the value of "Serial Number(0)"); -1 without one */
static int nfs4CarSerial(const std::string& carDir)
{
    const std::vector<uint8_t> carp = readFromViv(carDir + "/CAR.VIV", "carp.txt");
    const std::string text(carp.begin(), carp.end());
    const size_t key = text.find("(0)");
    if (key == std::string::npos) return -1;
    const size_t line = text.find('\n', key);
    if (line == std::string::npos) return -1;
    const int v = std::atoi(text.c_str() + line + 1);
    return v >= 0 && v < 50 ? v : -1;
}

/* the per car engine levels of nfs4.exe by serial number (index = car info +0x31c, taken to be the serial):
    the own car, a car as an opponent (ocareng.bnk); 70 for most, e.g. 100 for the F50 */
int SoundEngine::nfs4Level(const std::string& carDir, bool opponent) const
{
    const int serial = nfs4CarSerial(carDir);
    return serial >= 0 && m_levels[opponent][serial] > 0 ? m_levels[opponent][serial] : 70;
}

bool SoundEngine::loadNfs4Car(const std::string& carDir)
{
    const std::string viv = carDir + "/CAR.VIV";
    {
        Nfs4Exe exe;
        if (exe.load(carDir))
            for (int t = 0; t < 2; ++t)
                if (const uint8_t* lv = exe.at(t ? 0x5aea8c : 0x5ae9c4, 50 * 4))
                    for (int i = 0; i < 50; ++i) { int32_t v; std::memcpy(&v, lv + 4 * i, 4); m_levels[t][i] = v > 0 && v <= 127 ? v : 70; }
    }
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
        // the general effects, bank slot 2 of the original ("Gen"): DATA/AUDIO/SFX/GEN.BNK, names in any case. Sample 0 the
        // wind, 1 the police cars' rolling noise, 0xa / 0xb police horns, 0x12 the rev limiter, 0x29..0x2f the tyres as in NFS3
        auto sfxFile = [&](const char* name)
        {
            std::filesystem::path at = game;
            for (const char* part : {"data", "audio", "sfx", name})
            {
                std::filesystem::path next;
                for (const auto& e : std::filesystem::directory_iterator(at, ec))
                {
                    std::string n = e.path().filename().string();
                    for (char& c : n) c = char(std::tolower(static_cast<unsigned char>(c)));
                    if (n == part) { next = e.path(); break; }
                }
                at = next;
                if (at.empty()) break;
            }
            return at;
        };
        const std::filesystem::path at = sfxFile("gen.bnk");
        auto gen = std::make_shared<SoundBank>();
        std::ifstream gf(at, std::ios::binary);
        const std::vector<uint8_t> bytes((std::istreambuf_iterator<char>(gf)), {});
        if (!at.empty() && gen->load(bytes) && gen->sounds.size() > 0x4a)
        {
            if (m_stream) SDL_LockAudioStream(m_stream);
            m_sfx = gen;
            m_oppBankDirs.push_back(at.string());
            m_oppBanks.push_back(gen);
            m_genBank = int(m_oppBanks.size()) - 1;
            if (m_stream) SDL_UnlockAudioStream(m_stream);
        }
        else SDL_Log("sound: no DATA/AUDIO/SFX/GEN.BNK in %s: no wind, synthesised tyres", game.string().c_str());
        /* a car whose CAR.VIV has no ocareng.bnk (the traffic) gets DATA/AUDIO/SFX/GENOCAR.BNK as its bank: sample 0 the
           engine, 3 the horn */
        const std::filesystem::path oat = sfxFile("genocar.bnk");
        auto genocar = std::make_shared<SoundBank>();
        std::ifstream of(oat, std::ios::binary);
        const std::vector<uint8_t> obytes((std::istreambuf_iterator<char>(of)), {});
        if (!oat.empty() && genocar->load(obytes) && genocar->sounds.size() > 3 && !genocar->sounds[0].zones.empty())
        {
            if (m_stream) SDL_LockAudioStream(m_stream);
            m_oppBankDirs.push_back(oat.string());
            m_oppBanks.push_back(genocar);
            m_genocarBank = int(m_oppBanks.size()) - 1;
            if (m_stream) SDL_UnlockAudioStream(m_stream);
        }
        else SDL_Log("sound: no DATA/AUDIO/SFX/GENOCAR.BNK in %s: traffic is silent", game.string().c_str());
    }
    if (m_stream) SDL_LockAudioStream(m_stream);
    m_n4Bank = bank;
    m_carLevel = nfs4Level(carDir, false);
    SDL_Log("sound: engine level %d (serial %d)", m_carLevel, nfs4CarSerial(carDir));
    m_n4Table[0] = std::move(tables[0]); m_n4Table[1] = std::move(tables[1]);
    std::memcpy(m_n4Gain, gain, 128);
    for (int j = 0; j < 16; ++j) { m_n4On[j] = false; m_n4Vol[j] = 0; m_n4Run[j] = 0; m_n4Sample[j] = int8_t(m_n4Table[j >> 3][0x20 + size_t(j & 7)]); }
    m_voices.clear(); m_bank.reset();
    m_nfs4 = true;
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
    const int level = std::min(std::max(m_carLevel, 0), 127);
    int extra = 0;                                        // closer than 7 m the engine gains up to half its level, inside all of the rest
    if (p.interior) extra = 127 - level;
    else if (dist2 > 0 && dist2 <= 0x31) extra = (level >> 1) * (0x31 - dist2) / 0x31;
    if (extra + level > 127) extra = 127 - level;
    constexpr int engineVolume = 127;                    // the engine volume of the options
    const int master = (level + extra) * engineVolume * loud >> 14;
    {   /* the wind (-> voice, GEN.BNK sample 0, pitch 64): twice the speed, + a quarter on the road kinds 2, 10..13
           (car+0x1d8) after + 30 on a covered road, 0..127; outside the car * 6 / 10; times the engine's loudness
           term (bend + 40) * near >> 7; level (car level + 25) * engine volume * w >> 14 */
        const int w0 = 2 * std::abs(int(std::lrint(p.carSpeed)));
        int w = w0;
        if (p.covered) w += 30;   // (the pitch 0x5e stored with it is overwritten at)
        const int kind = p.roadKind;
        if (kind == 2 || (kind >= 10 && kind <= 13)) w += w / 4;   // the rough road kinds (the 0x18 / 0x5e stored with it are overwritten at)
        if (kind == 7 || kind == 12)
        {   /* road bumps, GEN.BNK 0x1c every max(8 - 2|v| / 16, 3) ticks while on the ground (car+0xdc < 0.2; not on track
               0x12), pitch 0x28, centred, level 50 * effects volume * min(2|v|, 127) >> 14 */
            const int period = std::max(8 - w0 / 16, 3);
            m_bumpCounter = (m_bumpCounter + 1) % period;
            if (m_bumpCounter == 0 && !p.airborne && p.track != 0x12)
            {
                if (std::getenv("L4S_SOUND_TRACE")) std::printf("BUMP road kind %d period %d vol %d\n", kind, period, 50 * 127 * std::min(w0, 127) >> 14);
                playShot(0x1c, 0x28, 50 * 127 * std::min(w0, 127) >> 14, 0.f);
            }
        }
        if (p.flatRolling)
        {   /* the second bump while a tyre is flat (car+0xa0c, on the ground, car+0x80 > 0.9, car+0x19c > 5): the same
               counter steps again (twice a tick on the bumpy kinds), GEN.BNK 0x1d at pitch 0x40, the same level; also on Empire */
            const int period = std::max(8 - w0 / 16, 3);
            m_bumpCounter = (m_bumpCounter + 1) % period;
            if (m_bumpCounter == 0 && !p.airborne)
            {
                if (std::getenv("L4S_SOUND_TRACE")) std::printf("BUMP2 period %d vol %d\n", period, 50 * 127 * std::min(w0, 127) >> 14);
                playShot(0x1d, 0x40, 50 * 127 * std::min(w0, 127) >> 14, 0.f);
            }
        }
        {   /* the bridge rumble: on Park (3) slices 0x241..0x250 and Snowy (6) 0x24b..0x259 it toggles 0 / 30
               whenever the car's cursor enters a new slice (car+0x140 set by the polygon query), kept otherwise; 0 elsewhere */
            const bool bridge = (p.track == 3 && p.slice >= 0x241 && p.slice <= 0x250) || (p.track == 6 && p.slice >= 0x24b && p.slice <= 0x259);
            if (!bridge) m_rumble = 0;
            else if (p.slice != m_rumbleSlice)
            {
                m_rumble = m_rumble == 0 ? 30 : 0;
                if (std::getenv("L4S_SOUND_TRACE")) std::printf("RUMBLE track %d slice %d rumble %d\n", p.track, p.slice, m_rumble);
            }
            m_rumbleSlice = p.slice;
            w += m_rumble;
        }
        w = std::min(w, 127);   // after the road kind and the bridge rumble
        if (!p.interior) w = w * 6 / 10;
        const int term = std::min(std::max((bend + 0x28) * near >> 7, 0), 127);
        w = w * term >> 7;
        m_windVol = (level + 25) * engineVolume * w >> 14;
        m_windBend = 0x40 + m_rumble;
    }
    /* the own horn (while car+0x456 is set): careng.bnk sample 3 (0x7f of GEN.BNK with the flags 0xc0,
       not ported) on channel 0x10 (0x11 for the second player), volume the distance term, pitch 64 * Doppler (64 for the own
       car), level 80 * engine volume * v >> 14; stops it on release */
    m_hornVol = p.horn ? 80 * engineVolume * near >> 14 : 0;
    // the rpm index: k * (rpm - idle / 2) * 512 / (150 * redline), k = 115
    const int rpm = int(p.rpm), idle = int(p.idleRpm), redline = std::max(1, int(p.redline));
    int index = std::min(std::max(115 * ((rpm - (idle >> 1)) << 9) / ((redline + (redline >> 1)) * 100), 0), 0x1ff);
    if (p.engineDamage > 0.5f && oppRand() % 100 > 90)
    {   /* a damaged engine (car+0x57c > 0.5, damage option 0 or 2) stutters: on 9 % of the ticks the rpm index drops by 40; on
           4 % of those it backfires: GEN.BNK sample 0x12 at a random pitch 0..127, centred, at the engine's level */
        index = std::max(index - 40, 0);
        if (oppRand() % 100 > 95) playShot(0x12, oppRand() & 0x7f, master, 0.f);
    }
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

void SoundEngine::playShot(int sample, int bend, int vol, float pan, int channel)
{
    if (!m_sfx || vol <= 0) return;
    if (m_stream) SDL_LockAudioStream(m_stream);
    if (m_shotQueued < kShots) m_shotQueue[m_shotQueued++] = Shot{sample, bend, std::min(vol, 127), pan, 0.0, channel};
    if (m_stream) SDL_UnlockAudioStream(m_stream);
}

/* for kind 5 (impacts): the event id comes from the hit (walls: dword 7 of the road kind's surface record, 1 for plain
   road; cars: 5 / 0xa / 9 by the other car's class), the strength is 0..127. Ids 1 and 7 pick by strength: > 80 0x21, > 22 0x22,
   > 16 0x20, else 0x1d; the same sample as last time (other than 0x21) is swapped at random (odd / even: 0x22 -> 0x1d / 0x20, 0x20 -> 0x1d / 0x22,
   0x1d -> 0x22 / 0x20). Other ids: 0xc 0x31..0x33, 0xd 0x30, 0x12 0x1e, 0x13 / 0xa 0x1d, 8 > 85 0x21 else 0x1e / 0x20, 0x14 one
   0x24 0x22 0x20 0x25, 0x15 one of 0x36 0x1d 0x36 0x1e, 9 0x18 / 0x19. */
int SoundEngine::impactSample(int strength, int id)
{
    int s = 0x1d;
    switch (id)
    {
    case 0xc: s = 0x31 + oppRand() % 3; break;
    case 0xd: s = 0x30; break;
    case 0xb: s = 0x63; break;   // the weather bank's sample 1
    case 0x12: s = 0x1e; break;
    case 0x13: case 0xa: s = 0x1d; break;
    case 8: s = strength > 0x55 ? 0x21 : (oppRand() & 1 ? 0x1e : 0x20); break;
    case 0x14: { static const int t[4] = {0x24, 0x22, 0x20, 0x25}; s = t[oppRand() & 3]; break; }
    case 0x15: { static const int t[4] = {0x36, 0x1d, 0x36, 0x1e}; s = t[oppRand() & 3]; break; }
    case 9: s = 0x18 + (oppRand() & 1); break;
    case 1: case 7:
        s = strength > 0x50 ? 0x21 : strength > 0x16 ? 0x22 : strength > 0x10 ? 0x20 : 0x1d;
        if (s == m_lastImpactSample && s != 0x21)
        {
            const bool odd = oppRand() & 1;
            if (s == 0x22) s = odd ? 0x1d : 0x20;
            else if (s == 0x20) s = odd ? 0x1d : 0x22;
            else s = odd ? 0x22 : 0x20;
        }
        break;
    default:   // the other ids (wet road 3, 0x10, 0x11, ...): > 65 0x21, > 45 0x20, > 30 0x25, > 15 0x22, else 0x1e; repeats swap
        s = strength > 0x41 ? 0x21 : strength > 0x2d ? 0x20 : strength > 0x1e ? 0x25 : strength > 0xf ? 0x22 : 0x1e;
        if (s == m_lastImpactSample && s != 0x21)
        {
            const bool odd = oppRand() & 1;
            if (s == 0x1e) s = 0x22;
            else if (s == 0x20) s = odd ? 0x25 : 0x22;
            else if (s == 0x22) s = odd ? 0x1e : 0x25;
            else if (s == 0x25) s = odd ? 0x1e : 0x22;
        }
        break;
    }
    m_lastImpactSample = s;
    return s;
}

int SoundEngine::loadOpponentBank(const std::string& carDir)
{
    for (size_t i = 0; i < m_oppBankDirs.size(); ++i)
        if (m_oppBankDirs[i] == carDir) return m_oppBanks[i] ? int(i) : m_genocarBank;
    auto bank = std::make_shared<SoundBank>();
    // the opponents' bank is ocareng.bnk of the car folder (careng.bnk is the player's, scareng.bnk the split screen one)
    if (!bank->load(readFromViv(carDir + "/CAR.VIV", "ocareng.bnk")) || bank->sounds.empty() || bank->sounds[0].zones.empty()) bank.reset();
    if (m_stream) SDL_LockAudioStream(m_stream);
    m_oppBankDirs.push_back(carDir);
    m_oppBanks.push_back(bank);
    m_oppLevel.resize(m_oppBanks.size(), 70);
    m_oppLevel.back() = nfs4Level(carDir, true);
    SDL_Log("sound: opponent %s level %d (serial %d)%s", carDir.c_str(), m_oppLevel.back(), nfs4CarSerial(carDir), bank ? "" : ", GENOCAR.BNK");
    if (m_stream) SDL_UnlockAudioStream(m_stream);
    return bank ? int(m_oppBanks.size()) - 1 : m_genocarBank;   // without ocareng.bnk GENOCAR.BNK
}

/* one tick of the other cars' engines. The 4 nearest cars within 75 m get a slot (rec+0xc); per slot the pitch:
   - police (car+0x1f8 bit 0x10): a fixed 0x4a, sample 1 (the pursuit models 0x38..0x40 play 0x4a of the effects bank instead);
   - on the grid (start > now) the slots 0..2 rev by themselves;
   - else rpm * 127 / (redline + 2000) - 10, 0..127 (a flat 64 - 10 until 3 s before the start).
   The volume: sample 0 (ocareng.bnk) (bend + 40) * near >> 7 with near = (75^2 - d^2) * 127 / 75^2; sample 1 (police)
   only within 75 / 4 m, scaled by the speed (up to 40 m/s). The pitch is bend * the Doppler factor >> 16. The level
   (opponent level + 10) * the effects volume * v >> 14 for ocareng.bnk (the opponent level [car]: 70 for
   most cars), 95 * the effects volume * v >> 14 for the other banks. */
void SoundEngine::tickOpponents(const SoundParams& p)
{
    ++m_oppClock;
    if (p.startIn > 0 && m_oppStartAt <= m_oppClock)
    {   // a new start: the grid records begin again (rpm 0)
        m_oppStartAt = m_oppClock + p.startIn;
        for (OppSlot& sl : m_oppSlot) { sl.rpm = 0; sl.car = -1; }
    }
    constexpr int range = 0x15f9;   // 75 m squared (100 m squared when the flag is set)
    const int n = std::min(std::max(p.otherCount, 0), SoundParams::kOtherCars);
    int order[SoundParams::kOtherCars], cnt = 0;
    for (int i = 0; i < n; ++i)
        if (p.others[i].id >= 0 && p.others[i].dist2 < float(range)) order[cnt++] = i;
    for (int i = 1; i < cnt; ++i)   // nearest first (at most 16)
        for (int j = i; j > 0 && p.others[order[j]].dist2 < p.others[order[j - 1]].dist2; --j) std::swap(order[j], order[j - 1]);
    cnt = std::min(cnt, kOppSlots);
    // the slots keep their cars while they stay among the nearest; new ones take the free slots
    for (OppSlot& sl : m_oppSlot)
    {
        bool keep = false;
        for (int k = 0; k < cnt; ++k) keep |= p.others[order[k]].id == sl.car;
        if (!keep) sl.car = -1;
    }
    for (int k = 0; k < cnt; ++k)
    {
        const int id = p.others[order[k]].id;
        bool has = false;
        for (const OppSlot& sl : m_oppSlot) has |= sl.car == id;
        for (int s = 0; !has && s < kOppSlots; ++s)
            if (m_oppSlot[s].car < 0) { m_oppSlot[s].car = id; has = true; }
    }
    const bool grid = m_oppStartAt > m_oppClock;
    for (int s = 0; s < kOppSlots; ++s)
    {
        OppSlot& sl = m_oppSlot[s];
        const SoundParams::OtherCar* c = nullptr;
        for (int i = 0; i < n && sl.car >= 0; ++i) if (p.others[i].id == sl.car) c = &p.others[i];
        if (!c || (c->bank < 0 && !(c->police && m_genBank >= 0))) { m_oppSample[s] = -1; m_oppSample[s + kOppSlots] = -1; continue; }
        {   /* the horn (car+0x456) on channel slot + 0x1b: volume (75^2 - d^2) * 127 / 75^2; police GEN.BNK 0xa (0xb for the
               pursuit models 0x38..0x40) at the model's pitch [model], others ocareng.bnk sample 3 at 64; times the Doppler */
            const int h = s + kOppSlots;
            const int d2h = int(c->dist2);
            const int hv = c->horn && d2h < range ? (range - d2h) * 127 / range : 0;
            const int hbank = c->police ? m_genBank : c->bank;
            if (hv <= 0 || hbank < 0) m_oppSample[h] = -1;
            else
            {
                m_oppVol[h] = (c->police ? 95 : oppLevel(c->bank) + 10) * 127 * hv >> 14;
                m_oppBend[h] = std::min(std::max(int((int64_t(64) * c->doppler) >> 16), 0), 127);
                m_oppPan[h] = std::min(std::max(c->pan, -1.f), 1.f);
                m_oppBank[h] = hbank;
                m_oppSample[h] = c->police ? 0xa : 3;
            }
        }
        const int redline = std::max(1000, int(c->redline)), scale = redline + 2000;
        int bend;
        if (c->police) bend = 0x4a;
        else if (grid && s < 3)
        {   // blips between a low and a high rpm, a pause after one or two, all fall back to idle 1..3 s before the start
            if (sl.rpm == 0)
            {
                sl.rpm = 1000;
                sl.low = oppRand() % 2000 + 3000;
                sl.high = oppRand() % 3000 + redline - 2000;
                if (sl.low > sl.high) sl.low = sl.high - 1000;
                sl.delta = -100;
                sl.wait = ((oppRand() & 7) + 4) * s + 6;
                sl.count = 0;
                sl.revUntil = m_oppStartAt - 0xc0 + oppRand() % 0x7c;
                bend = (sl.rpm + sl.delta) * 127 / scale;
            }
            else
            {
                const int r = sl.rpm + sl.delta;
                if (sl.wait != 0)
                {
                    sl.delta = -100;
                    if (r < 1000) sl.delta = 0;
                    --sl.wait;
                }
                else if (sl.revUntil < m_oppClock)
                {   // settle at idle
                    if (r > sl.high && sl.delta > 0) sl.delta = -100;
                    if (r < 1000 && sl.delta <= 0) sl.delta = 0;
                }
                else if (r > sl.high && sl.delta > 0)
                {   // the top of a blip: down again, a new top, after one or two blips a pause of 24..43 ticks
                    sl.delta = -100;
                    ++sl.count;
                    sl.high = oppRand() % 3000 + redline - 2000;
                    if (sl.low > sl.high) sl.low = sl.high - 1000;
                    if ((oppRand() & 1) + 1 < sl.count) { sl.wait = oppRand() % 20 + 24; sl.count = 0; }
                }
                else if (r < sl.low && sl.delta <= 0) sl.delta = oppRand() % 300 + 200;
                bend = r * 127 / scale;
                sl.rpm = r;
            }
        }
        else
        {
            bend = m_oppStartAt - 0xc0 > m_oppClock ? 0x40 : int(std::max(0.f, c->rpm)) * 127 / scale;
            bend = std::min(std::max(bend - 10, 0), 127);
        }

        const int d2 = int(c->dist2);
        int v;
        if (c->police)
        {
            const int r16 = range >> 4;
            v = d2 < r16 ? (r16 - d2) * 127 / r16 : 0;
            v = v * std::min(int(std::fabs(c->speed)), 40) / 40;
        }
        else
        {
            const int nearV = d2 < range ? (range - d2) * 127 / range : 0;
            v = (bend + 0x28) * nearV >> 7;
        }
        v = std::min(std::max(v, 0), 127);
        if (v == 0 || (c->police && m_genBank < 0)) { m_oppSample[s] = -1; continue; }
        constexpr int fxVolume = 127;   // (the options)
        m_oppVol[s] = (c->police ? 95 : oppLevel(c->bank) + 10) * fxVolume * v >> 14;   // [serial]
        m_oppBend[s] = std::min(std::max(int((int64_t(bend) * c->doppler) >> 16), 0), 127);
        m_oppPan[s] = std::min(std::max(c->pan, -1.f), 1.f);
        m_oppBank[s] = c->police ? m_genBank : c->bank;   // police: bank slot 2 (GEN.BNK) by the channel table
        m_oppSample[s] = c->police ? 1 : 0;
    }
    static const bool trace = SDL_getenv("L4S_OPP_SOUND_TRACE") != nullptr;   // L4S_OPP_SOUND_TRACE=1: the other cars' engine slots per tick
    if (trace)
    {
        std::printf("OPPSND tick %d grid %d wind %d", m_oppClock, int(grid), m_windVol.load());
        for (int s = 0; s < kOppSlots; ++s)
            std::printf(" | s%d car %d smp %d bend %d vol %d pan %.2f rpm %d horn %d", s, m_oppSlot[s].car, m_oppSample[s].load(), m_oppBend[s].load(), m_oppVol[s].load(), double(m_oppPan[s].load()), m_oppSlot[s].rpm, m_oppSample[s + kOppSlots].load() >= 0 ? m_oppVol[s + kOppSlots].load() : 0);
        std::printf("\n");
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
    if (p.impact > 0.f && !(m_nfs4 && m_sfx)) m_impactPending = std::max(m_impactPending.load(), p.impact);   // the NFS3 synthesised knock
    if (m_nfs4 && m_sfx && p.impact > 5.f)
    {   /* NFS4 hit effects (car tick): an impulse above 5 adds a kind 5 sound event of strength impulse / 4 (16.16), id 1 (the
           plain road's wall; road kinds not ported); for the one-shot channel: strength * 127 / 0xa0000 (max 127) picks the
           sample, the volume is the distance term only, pitch 64, channel 0x1f (a new hit replaces the old one); level
           95 * effects volume * v >> 14 */
        const uint32_t hitType = p.impactKind >> 16;
        const int fixed = int(std::min(double(p.impact) * (hitType == 5 ? 0.5 : 0.25) * 65536.0, 2.0e9));   // cars twice as loud
        const int strength = std::min(int(int64_t(fixed) * 127 / 0xa0000), 127);
        const int dist = p.interior ? 0 : int(std::max(0.f, p.listenerDist));
        constexpr int range = 0x15f9;
        const int near = dist * dist < range ? (range - dist * dist) * 127 / range : 0;
        /* the wall's id: dword 7 of the surface record of the weather set and road kind (set * 864 + kind * 36) */
        static const uint8_t ids[3][24] = {{1, 1, 7, 17, 1, 7, 3, 1, 16, 16, 1, 1, 1, 7, 0, 16, 1, 1, 1, 1, 1, 1, 1, 1},
                                           {1, 3, 7, 7, 3, 7, 3, 3, 16, 16, 3, 3, 3, 7, 0, 16, 3, 3, 3, 3, 3, 3, 3, 3},
                                           {1, 3, 7, 7, 3, 7, 3, 3, 16, 16, 3, 3, 3, 7, 0, 16, 3, 3, 3, 3, 3, 3, 3, 3}};
        /* the id by the hit type: vroad walls [side kind] (8, 8, 8, 0x12, 8, 0x13, 0x12, 0x12), cars 5 (the other car's class 0;
           0xa / 0xa / 9 for the classes 1..3), road contacts and objects the road kind's surface record (objects: their own sub) */
        static const uint8_t wallIds[8] = {8, 8, 8, 0x12, 8, 0x13, 0x12, 0x12};
        int id = p.roadKind >= 0 && p.roadKind < 24 ? ids[std::min(std::max(p.weatherSet, 0), 2)][p.roadKind] : 1;
        if (hitType == 4) id = wallIds[p.impactKind & 7];
        else if (hitType == 5) id = 5;
        const int smp = impactSample(strength, id);
        if (std::getenv("L4S_SOUND_TRACE")) std::printf("IMPACT %.2f type 0x%x strength %d road kind %d id %d sample 0x%x vol %d\n", double(p.impact), p.impactKind, strength, p.roadKind, id, smp, 95 * 127 * near >> 14);
        playShot(smp, 64, 95 * 127 * near >> 14, 0.f, 0x1f);
    }
    if (m_nfs4 && m_sfx && (p.puncture || p.rimScrape > 0))
    {   /* the flat tyres (one-shots on channel 0x1f, volume the distance term: the own car's 127): the puncture kind 6
           id 0x16 -> 0x12; the rim, every tick above 10 m/s: kind 5 id 0x14 (random 0x24 / 0x22 / 0x20 / 0x25) */
        const int vol = 95 * 127 * 127 >> 14;
        if (p.puncture) playShot(0x12, 64, vol, 0.f, 0x1f);
        else playShot(impactSample(0, 0x14), 64, vol, 0.f, 0x1f);
        if (std::getenv("L4S_SOUND_TRACE")) std::printf("FLAT puncture %d scrape %d\n", int(p.puncture), p.rimScrape);
    }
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
        if (!m_oppBanks.empty()) tickOpponents(p);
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
                                      case 7: sample = 0x29; break; case 14: sample = 0x2b; break;
                                      case 16: sample = 0x2b; break;   // NFS4: id 0x10 (snow) 0x2b, 0x11 and the rest 0x2c
                                      default: break; }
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
            m_tyreVol[a] = m_nfs4 ? vol * 127 * 65 >> 14             // NFS4: channels 8..11 x the engine volume * 65 >> 14
                                  : vol * sfxVolume * 63 >> 14;  // channels 8..11: SNDvol(x * * 63 >> 14)
        }
        // the siren: audible within 75 m, the volume falls with the squared distance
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
    for (int s = 0; s < kOppVoices; ++s)
    {   // the other cars' engines and horns: a sample of their ocareng.bnk (or GEN.BNK) each, looped, panned
        OppVoice& ov = m_oppVoice[s];
        const int bank = m_oppBank[s].load(), sample = m_oppSample[s].load();
        if (bank != ov.bank || sample != ov.sample) { ov.bank = bank; ov.sample = sample; ov.pos = 0.0; }
        if (bank < 0 || size_t(bank) >= m_oppBanks.size() || !m_oppBanks[size_t(bank)] || sample < 0) continue;
        const SoundBank& b = *m_oppBanks[size_t(bank)];
        if (size_t(sample) >= b.sounds.size() || b.sounds[size_t(sample)].zones.empty()) continue;
        const SoundZone& z = b.sounds[size_t(sample)].zones[0];
        const int cents = z.baseCents + (m_oppBend[s].load() - 64) * z.bendRangeCents / 64;
        const double step = std::exp2(double(cents) / 1200.0) * double(z.rate) / double(kRate);
        const float gain = float(m_oppVol[s].load()) / 127.f * float(z.volume) / 127.f * master * 0.5f;
        const float pan = m_oppPan[s].load();
        const float side[2] = {std::sqrt(0.5f * (1.f - pan)), std::sqrt(0.5f * (1.f + pan))};
        const int frames0 = int(z.pcm.size()) / z.channels;
        const int loopEnd = z.loopEnd >= 0 ? std::min(z.loopEnd, frames0 - 1) : frames0 - 1;
        for (int i = 0; i < frames; ++i)
        {
            if (ov.pos > double(loopEnd))
            {
                if (z.loopStart < 0) break;
                ov.pos -= double(loopEnd + 1 - z.loopStart);
            }
            const int k = int(ov.pos);
            const float f = float(ov.pos - k);
            const int k1 = k + 1 > loopEnd ? (z.loopStart >= 0 ? z.loopStart : k) : k + 1;
            const float x0 = z.pcm[size_t(k * z.channels)], x1 = z.pcm[size_t(k1 * z.channels)];
            const float x = (x0 + (x1 - x0) * f) * (1.f / 32768.f) * gain;
            out[2 * i] += x * side[0] * 1.41421356f;
            out[2 * i + 1] += x * side[1] * 1.41421356f;
            ov.pos += step;
        }
    }
    for (int q = 0; q < m_shotQueued; ++q)
    {   // new one-shots take their channel's voice, a free one, else the oldest one
        int best = -1;
        for (int v = 0; v < kShots && best < 0; ++v)
            if (m_shotQueue[q].channel >= 0 && m_shots[v].sample >= 0 && m_shots[v].channel == m_shotQueue[q].channel) best = v;
        for (int v = 0; v < kShots && best < 0; ++v)
            if (m_shots[v].sample < 0) best = v;
        if (best < 0)
        {
            best = 0;
            for (int v = 1; v < kShots; ++v)
                if (m_shots[v].pos > m_shots[best].pos) best = v;
        }
        m_shots[best] = m_shotQueue[q];
    }
    m_shotQueued = 0;
    for (Shot& sh : m_shots)
    {   // the one-shot voices: a GEN.BNK sample once, pitch bent, panned
        if (sh.sample < 0) continue;
        if (!m_sfx || size_t(sh.sample) >= m_sfx->sounds.size() || m_sfx->sounds[size_t(sh.sample)].zones.empty()) { sh.sample = -1; continue; }
        const SoundZone& z = m_sfx->sounds[size_t(sh.sample)].zones[0];
        const int cents = z.baseCents + (sh.bend - 64) * z.bendRangeCents / 64;
        const double step = std::exp2(double(cents) / 1200.0) * double(z.rate) / double(kRate);
        const float gain = float(sh.vol) / 127.f * float(z.volume) / 127.f * master * 0.5f;
        const float side[2] = {std::sqrt(0.5f * (1.f - sh.pan)), std::sqrt(0.5f * (1.f + sh.pan))};
        const int frames0 = int(z.pcm.size()) / z.channels;
        for (int i = 0; i < frames; ++i)
        {
            const int k = int(sh.pos);
            if (k + 1 >= frames0) { sh.sample = -1; break; }
            const float f = float(sh.pos - k);
            for (int c = 0; c < 2; ++c)
            {
                const int ch = z.channels == 2 ? c : 0;
                const float x0 = z.pcm[size_t(k * z.channels + ch)], x1 = z.pcm[size_t((k + 1) * z.channels + ch)];
                out[2 * i + c] += (x0 + (x1 - x0) * f) * (1.f / 32768.f) * gain * side[c] * 1.41421356f;
            }
            sh.pos += step;
        }
    }
    if (m_n4Bank && m_n4Bank->sounds.size() > 3 && !m_n4Bank->sounds[3].zones.empty())
    {   // the own horn: careng.bnk sample 3, looped while held, from the start each time
        const SoundZone& z = m_n4Bank->sounds[3].zones[0];
        TyreVoice& hv = m_hornVoice;
        const int vol = m_hornVol.load();
        if (vol <= 0) hv.sample = -1;
        else
        {
            if (hv.sample != 3) { hv.sample = 3; hv.pos = 0.0; }
            const float gain = float(vol) / 127.f * float(z.volume) / 127.f * master * 0.5f;
            const double step = std::exp2(double(z.baseCents) / 1200.0) * double(z.rate) / double(kRate);
            const int frames0 = int(z.pcm.size()) / z.channels;
            const int loopEnd = z.loopEnd >= 0 ? std::min(z.loopEnd, frames0 - 1) : frames0 - 1;
            for (int i = 0; i < frames; ++i)
            {
                if (hv.pos > double(loopEnd))
                {
                    if (z.loopStart < 0) break;
                    hv.pos -= double(loopEnd + 1 - z.loopStart);
                }
                const int k = int(hv.pos);
                const float f = float(hv.pos - k);
                const int k1 = k + 1 > loopEnd ? (z.loopStart >= 0 ? z.loopStart : k) : k + 1;
                for (int c = 0; c < 2; ++c)
                {
                    const int ch = z.channels == 2 ? c : 0;
                    const float x0 = z.pcm[size_t(k * z.channels + ch)], x1 = z.pcm[size_t(k1 * z.channels + ch)];
                    out[2 * i + c] += (x0 + (x1 - x0) * f) * (1.f / 32768.f) * gain;
                }
                hv.pos += step;
            }
        }
    }
    if (m_nfs4 && m_sfx && !m_sfx->sounds.empty() && !m_sfx->sounds[0].zones.empty())
    {   // the NFS4 wind: GEN.BNK sample 0 (stereo), looped, at its own pitch
        const SoundZone& z = m_sfx->sounds[0].zones[0];
        TyreVoice& wv = m_windVoice;
        const float gain = float(m_windVol.load()) / 127.f * float(z.volume) / 127.f * master * 0.5f;
        const double step = std::exp2(double(z.baseCents + (m_windBend.load() - 64) * z.bendRangeCents / 64) / 1200.0) * double(z.rate) / double(kRate);
        const int frames0 = int(z.pcm.size()) / z.channels;
        const int loopEnd = z.loopEnd >= 0 ? std::min(z.loopEnd, frames0 - 1) : frames0 - 1;
        for (int i = 0; gain > 0.f && i < frames; ++i)
        {
            if (wv.pos > double(loopEnd))
            {
                if (z.loopStart < 0) break;
                wv.pos -= double(loopEnd + 1 - z.loopStart);
            }
            const int k = int(wv.pos);
            const float f = float(wv.pos - k);
            const int k1 = k + 1 > loopEnd ? (z.loopStart >= 0 ? z.loopStart : k) : k + 1;
            for (int c = 0; c < 2; ++c)
            {
                const int ch = z.channels == 2 ? c : 0;
                const float x0 = z.pcm[size_t(k * z.channels + ch)], x1 = z.pcm[size_t(k1 * z.channels + ch)];
                out[2 * i + c] += (x0 + (x1 - x0) * f) * (1.f / 32768.f) * gain;
            }
            wv.pos += step;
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
