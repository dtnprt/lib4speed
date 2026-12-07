/* lib4speed: EA sound banks (BNKl version 4 like NFS3's car.bnk, version 2 like the sfx banks). Each sound is a 'PT' patch: a list of
   tagged parameters and one or more zones, each with its own 16 bit PCM sample. The game's sound library (statically linked: SNDplay,
   SNDpitchbend, SNDvol) reads the tags below; the samples are loaded from the user's game data at run time. */
#pragma once
#include <cstdint>
#include <string>
#include <vector>

namespace lib4speed {

struct SoundZone
{
    std::vector<int16_t> pcm;   // interleaved
    int channels = 1;
    int rate = 22050;
    int loopStart = -1, loopEnd = -1;   // sample frames, both inclusive; -1: plays once
    /* the pitch in cents at bend 64 for the default key 60 of SNDplaysetdef: tag 0x10 (fine tune) - (tag 0x07 (root key) - 60) * 100 */
    int baseCents = 0;
    int bendRangeCents = 0;   // tag 0x0a semitones * 100: SNDpitchbend 0..127 moves the pitch by (bend - 64) * range / 64
    int volume = 127;         // tag 0x0e, scales the voice volume (x / 127)
};

struct BankSound
{
    std::vector<SoundZone> zones;   // all zones start together (no key or velocity ranges are used by the car banks)
};

struct SoundBank
{
    std::vector<BankSound> sounds;   // by index; empty = no sound in that slot
    bool load(const std::vector<uint8_t>& bytes);
};

/* the bytes of one file inside a BIGF archive (car.viv), empty if missing */
std::vector<uint8_t> readFromViv(const std::string& vivPath, const std::string& name);

} // namespace lib4speed
