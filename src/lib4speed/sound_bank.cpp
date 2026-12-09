#include "sound_bank.h"

#include <algorithm>
#include <cstring>
#include <fstream>
#include <iterator>
#include <map>

namespace lib4speed {

namespace {
uint32_t le32(const uint8_t* p) { return uint32_t(p[0]) | uint32_t(p[1]) << 8 | uint32_t(p[2]) << 16 | uint32_t(p[3]) << 24; }
uint32_t be32(const uint8_t* p) { return uint32_t(p[3]) | uint32_t(p[2]) << 8 | uint32_t(p[1]) << 16 | uint32_t(p[0]) << 24; }
}

bool SoundBank::load(const std::vector<uint8_t>& b)
{
    sounds.clear();
    if (b.size() < 0x14 || std::memcmp(b.data(), "BNKl", 4) != 0) return false;
    const int count = b[6] | b[7] << 8;
    const size_t table = b[4] == 2 ? 0x0c : 0x14;   // version 2 (the sfx banks) has a shorter header than version 4 (car.bnk)
    if (table + 4 * size_t(count) > b.size()) return false;
    sounds.resize(size_t(count));
    for (int i = 0; i < count; ++i)
    {
        const size_t at = table + 4 * size_t(i);
        const uint32_t rel = le32(&b[at]);
        if (rel == 0) continue;
        size_t o = at + rel;
        if (o + 4 > b.size() || std::memcmp(&b[o], "PT\0\0", 4) != 0) continue;
        o += 4;
        // the patch: tags of the sound, then per zone (0xfe starts one) its tags and its sample (0xfd); 0xff ends
        std::map<int, int64_t> patch, zone, sample;
        bool inZone = false;
        auto flush = [&] {
            if (!sample.count(0x85) || !sample.count(0x88)) return;
            const int codec = sample.count(0x83) ? int(sample[0x83]) : 0;
            if (codec != 0 && codec != 7) { sample.clear(); return; }
            std::map<int, int64_t> t = patch;
            for (auto& [k, v] : zone) t[k] = v;
            SoundZone z;
            z.channels = sample.count(0x82) ? int(sample[0x82]) : 1;
            z.rate = sample.count(0x84) ? int(sample[0x84]) : 22050;
            const size_t frames = size_t(sample[0x85]), data = size_t(sample[0x88]);
            if (z.channels < 1 || z.channels > 2) return;
            if (codec == 7)
            {   // EA XA ADPCM (iSNDconvertsample, mono / stereo): 28 samples per frame of 15 bytes (stereo: 30),
                // sample = (c_old * h2 + c_new * h1 + (nibble << (20 - shift))) >> 8, cut to 16 bits
                static const int coefOld[4] = {0, 0, -208, -220}, coefNew[4] = {0, 240, 460, 392};
                const size_t blocks = (frames + 27) / 28, frameBytes = z.channels == 2 ? 30 : 15;
                if (data + blocks * frameBytes > b.size()) return;
                z.pcm.assign(blocks * 28 * size_t(z.channels), 0);
                int h1[2] = {0, 0}, h2[2] = {0, 0};
                for (size_t k = 0; k < blocks; ++k)
                {
                    const uint8_t* f = &b[data + k * frameBytes];
                    int ci[2], sh[2];
                    const uint8_t* nib;
                    if (z.channels == 2) { ci[0] = f[0] >> 4; ci[1] = f[0] & 15; sh[0] = f[1] >> 4; sh[1] = f[1] & 15; nib = f + 2; }
                    else { ci[0] = ci[1] = f[0] >> 4; sh[0] = sh[1] = f[0] & 15; nib = f + 1; }
                    for (int n = 0; n < 28; ++n)
                        for (int c = 0; c < z.channels; ++c)
                        {
                            const int byte = z.channels == 2 ? nib[n] : nib[n >> 1];
                            const int v4 = z.channels == 2 ? (c == 0 ? byte >> 4 : byte & 15) : ((n & 1) ? byte & 15 : byte >> 4);
                            const int signedNib = v4 >= 8 ? v4 - 16 : v4;
                            const int idx = ci[c] & 3;
                            const int32_t acc = coefOld[idx] * h2[c] + coefNew[idx] * h1[c] + int32_t(uint32_t(signedNib) << (20 - std::min(sh[c], 20)));
                            const int16_t out = int16_t(uint16_t(uint32_t(acc >> 8)));
                            h2[c] = h1[c]; h1[c] = out;
                            z.pcm[(k * 28 + size_t(n)) * size_t(z.channels) + size_t(c)] = out;
                        }
                }
                z.pcm.resize(frames * size_t(z.channels));
            }
            else
            {
                const size_t bytes = frames * size_t(z.channels) * 2;
                if (data + bytes > b.size()) return;
                z.pcm.resize(frames * size_t(z.channels));
                std::memcpy(z.pcm.data(), &b[data], bytes);
            }
            if (sample.count(0x86) && sample.count(0x87)) { z.loopStart = int(sample[0x86]); z.loopEnd = int(sample[0x87]); }
            const int root = t.count(0x07) ? int(t[0x07]) : 60;
            z.baseCents = (t.count(0x10) ? int(t[0x10]) : 0) - (root - 60) * 100;
            z.bendRangeCents = (t.count(0x0a) ? int(t[0x0a]) : 0) * 100;
            z.volume = t.count(0x0e) ? int(t[0x0e]) : 127;
            sounds[size_t(i)].zones.push_back(std::move(z));
            sample.clear();
        };
        while (o < b.size())
        {
            const uint8_t tag = b[o++];
            if (tag == 0xff) break;
            if (tag == 0xfd) { flush(); continue; }   // the tags after it describe the sample
            if (tag == 0xfe) { flush(); zone.clear(); inZone = true; continue; }
            if (tag == 0xfc) continue;
            if (o >= b.size()) break;
            const int n = b[o++];
            int64_t v = 0;
            for (int k = 0; k < n && o < b.size(); ++k) v = v << 8 | b[o++];
            if (n > 0 && n < 8 && (v >> (8 * n - 1)) & 1) v -= int64_t(1) << (8 * n);   // signed: the fine tune (0x10) is negative in places
            if (tag >= 0x80) sample[tag] = v;
            else (inZone ? zone : patch)[tag] = v;
        }
        flush();
    }
    return true;
}

std::vector<uint8_t> readFromViv(const std::string& vivPath, const std::string& name)
{
    std::ifstream f(vivPath, std::ios::binary);
    if (!f) return {};
    const std::vector<uint8_t> b((std::istreambuf_iterator<char>(f)), {});
    if (b.size() < 16 || std::memcmp(b.data(), "BIGF", 4) != 0) return {};
    const uint32_t count = be32(&b[8]);
    size_t o = 16;
    for (uint32_t i = 0; i < count && o + 8 < b.size(); ++i)
    {
        const uint32_t off = be32(&b[o]), size = be32(&b[o + 4]);
        o += 8;
        const size_t end = std::find(b.begin() + long(o), b.end(), uint8_t(0)) - b.begin();
        const std::string entry(reinterpret_cast<const char*>(&b[o]), end - o);
        o = end + 1;
        if (entry == name && size_t(off) + size <= b.size()) return std::vector<uint8_t>(b.begin() + off, b.begin() + off + size);
    }
    return {};
}

} // namespace lib4speed
