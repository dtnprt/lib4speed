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
            if (sample.count(0x83) && sample[0x83] != 0) { sample.clear(); return; }   // compressed (codec 7, EA ADPCM): not read yet
            std::map<int, int64_t> t = patch;
            for (auto& [k, v] : zone) t[k] = v;
            SoundZone z;
            z.channels = sample.count(0x82) ? int(sample[0x82]) : 1;
            z.rate = sample.count(0x84) ? int(sample[0x84]) : 22050;
            const size_t frames = size_t(sample[0x85]), data = size_t(sample[0x88]);
            const size_t bytes = frames * size_t(z.channels) * 2;
            if (data + bytes > b.size() || z.channels < 1 || z.channels > 2) return;
            z.pcm.resize(frames * size_t(z.channels));
            std::memcpy(z.pcm.data(), &b[data], bytes);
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
