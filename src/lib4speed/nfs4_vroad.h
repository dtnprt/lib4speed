/* lib4speed: the virtual road of a NFS4 track (TR.FRD: the slice count at +0x20, then 0x54 byte slices, game coordinates) for
 * the parts outside the AI that need the car's slice: the covered road test of the wind .
 * Slice record: +0x00 centre, +0x18 forward, +0x24 right (across), bytes +0x50 / +0x51 the kind of the left / right side
 * (2 = a covered road: tunnels, the most common kinds 4 / 5 open road). */
#pragma once
#include <cctype>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>

namespace lib4speed {

class Nfs4Vroad {
public:
    bool load(const std::string& trackFolder)
    {
        m_data.clear();
        std::error_code ec;
        for (const auto& e : std::filesystem::directory_iterator(trackFolder, ec))
        {
            std::string name = e.path().filename().string();
            for (char& ch : name) ch = char(std::toupper(static_cast<unsigned char>(ch)));
            if (name != "TR.FRD") continue;
            std::ifstream f(e.path(), std::ios::binary);
            std::vector<uint8_t> frd((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
            if (frd.size() < 0x24) return false;
            int32_t count; std::memcpy(&count, frd.data() + 0x20, 4);
            if (count < 10 || 0x24 + size_t(count) * 0x54 > frd.size()) return false;
            m_data.assign(frd.begin() + 0x24, frd.begin() + 0x24 + std::ptrdiff_t(count) * 0x54);
            return true;
        }
        return false;
    }
    /* the game's track number: the index of the folder name in its table (Hills 0 .. Empire 18), -1 when unknown */
    static int trackNumber(const std::string& folder)
    {
        static const char* const kNames[] = {"HILLS", "GERMANY", "COASTAL", "PARK", "FRANCE", "UK", "SNOWY", "GT1", "GT2", "GT3",
            "HOMETOWN", "REDROCK", "ATLANTIC", "ROCKYPAS", "COUNTRY", "LOSTCANY", "AQUATICA", "SUMMIT", "EMPIRE"};
        std::string up = folder;
        for (char& ch : up) ch = char(std::toupper(static_cast<unsigned char>(ch)));
        for (int i = 0; i < int(sizeof kNames / sizeof kNames[0]); ++i) if (up == kNames[i]) return i;
        return -1;
    }
    bool empty() const { return m_data.empty(); }
    int count() const { return int(m_data.size() / 0x54); }
    /* the car's slice (car+0xf8) as the AI tracks it: the nearest centre the first time, then steps while the car is past the
       next slice's centre plane or before its own */
    void follow(int& slice, const float pos[3]) const
    {
        const int n = count();
        if (n == 0) { slice = -1; return; }
        if (slice < 0 || slice >= n)
        {
            float best = 1e30f;
            for (int s = 0; s < n; ++s)
            {
                const float* ce = f(s, 0);
                const float d[3] = {pos[0] - ce[0], pos[1] - ce[1], pos[2] - ce[2]};
                const float q = d[0] * d[0] + d[1] * d[1] + d[2] * d[2];
                if (q < best) { best = q; slice = s; }
            }
            if (along(slice, pos, 0x18) < 0.f) slice = (slice + n - 1) % n;
        }
        for (int k = 0; k < 64 && along((slice + 1) % n, pos, 0x18) >= 0.f; ++k) slice = (slice + 1) % n;
        for (int k = 0; k < 64 && along(slice, pos, 0x18) < 0.f; ++k) slice = (slice + n - 1) % n;
    }
    /* the side kind of the slice towards `dir` (across >= 0 the right byte +0x51, else +0x50); 0 without a slice */
    unsigned sideKind(int slice, const float dir[3]) const
    {
        if (slice < 0 || slice >= count()) return 0;
        const float* r = f(slice, 0x24);
        const float across = dir[0] * r[0] + dir[1] * r[1] + dir[2] * r[2];
        return m_data[size_t(slice) * 0x54 + (across >= 0.f ? 0x51 : 0x50)];
    }
    /* the side kind of the slice on the car's side (across > 0: byte +0x51, else +0x50) is 2 */
    bool coveredSide(int slice, const float pos[3]) const
    {
        if (slice < 0 || slice >= count()) return false;
        const uint8_t* r = m_data.data() + size_t(slice) * 0x54;
        return r[along(slice, pos, 0x24) > 0.f ? 0x51 : 0x50] == 2;
    }

private:
    const float* f(int s, uint32_t o) const { return reinterpret_cast<const float*>(m_data.data() + size_t(s) * 0x54 + o); }
    float along(int s, const float pos[3], uint32_t axis) const
    {
        const float* ce = f(s, 0); const float* a = f(s, axis);
        return (pos[0] - ce[0]) * a[0] + (pos[1] - ce[1]) * a[1] + (pos[2] - ce[2]) * a[2];
    }
    std::vector<uint8_t> m_data;
};

} // namespace lib4speed
