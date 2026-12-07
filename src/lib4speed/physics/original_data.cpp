#include "original_data.h"

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <cstring>
#include <fstream>
#include <iterator>
#include <vector>

namespace lib4speed::physics {

namespace {

OriginalData neutral()
{
    OriginalData d;
    for (float& g : d.surfaceGrip) g = 1.0f;
    for (int& r : d.clutchSlipRate) r = 50;
    for (auto& row : d.aiSurfaceGrip) for (float& g : row) g = 1.0f;
    for (int& st : d.driverStyle) st = 1;
    for (int& v : d.driverSteady) v = 1;
    for (int& v : d.driverPace) v = 2;
    for (int i = 0; i < 256; ++i) d.shuffle[i] = uint8_t(i);
    for (auto& row : d.tyreSound) for (auto& t : row) t = {0.f, 0.f, 0.f, 0, 1, 1, 0};
    std::memset(d.particleTypes, 0, sizeof(d.particleTypes));   // every surface squeals like tarmac
    for (int i = 0; i <= 128; ++i) d.engineFade[i] = uint8_t(std::lrint(127.0 * std::sin(1.5707963267948966 * i / 128.0)));   // an equal-power fade without the game
    return d;
}

OriginalData g_data = neutral();
bool g_tried = false;

// where the values sit in nfs3.exe (virtual addresses of the retail executable and its patches)
constexpr uint32_t kGripTable = 0x55ed30;
constexpr uint32_t kSlipTable = 0x4a78b6;
constexpr uint32_t kAiGripTable = 0x5523d8;
constexpr uint32_t kDriverTable = 0x552274;   // 24 byte records, the style is the first int
constexpr uint32_t kShuffleTable = 0x552938;  // 256 bytes, a permutation
constexpr uint32_t kEngineFade = 0x552a38;      // 129 bytes 0..127
constexpr uint32_t kTyreSound = 0x553080;       // 3 x 16 x 0x24 bytes
constexpr uint32_t kParticleTypes = 0x560b64;   // 14 x 0x80 bytes
constexpr uint32_t kTrafficSwitch = 0x473590;   // jump table of the traffic model choice, one case per track; each case reads its list's count byte

struct PeImage
{
    std::vector<uint8_t> bytes;
    uint32_t base = 0;
    struct Section { uint32_t va, size, raw, rawSize; };
    std::vector<Section> sections;

    bool open(const std::filesystem::path& p)
    {
        std::ifstream f(p, std::ios::binary);
        if (!f) return false;
        bytes.assign(std::istreambuf_iterator<char>(f), {});
        if (bytes.size() < 0x400 || bytes[0] != 'M' || bytes[1] != 'Z') return false;
        const uint32_t pe = u32(0x3c);
        if (pe + 0xf8 > bytes.size() || std::memcmp(&bytes[pe], "PE\0\0", 4) != 0) return false;
        const uint16_t count = uint16_t(bytes[pe + 6] | bytes[pe + 7] << 8);
        const uint16_t optSize = uint16_t(bytes[pe + 20] | bytes[pe + 21] << 8);
        base = u32(pe + 24 + 28);
        for (uint32_t i = 0, s = pe + 24 + optSize; i < count && s + 40 <= bytes.size(); ++i, s += 40)
            sections.push_back({u32(s + 12), u32(s + 8), u32(s + 20), u32(s + 16)});
        return true;
    }
    uint32_t u32(size_t at) const { uint32_t v; std::memcpy(&v, &bytes[at], 4); return v; }
    // file offset of a virtual address with n readable bytes, or 0
    size_t at(uint32_t va, size_t n) const
    {
        const uint32_t rva = va - base;
        for (const Section& s : sections)
            if (rva >= s.va && rva + n <= s.va + s.rawSize && s.raw + (rva - s.va) + n <= bytes.size()) return s.raw + (rva - s.va);
        return 0;
    }
};

std::filesystem::path findExe(const std::filesystem::path& folder)
{
    std::error_code ec;
    for (const auto& e : std::filesystem::directory_iterator(folder, ec))
    {
        std::string name = e.path().filename().string();
        for (char& c : name) c = char(std::tolower(static_cast<unsigned char>(c)));
        if (name == "nfs3.exe") return e.path();
    }
    return {};
}

} // namespace

bool loadOriginalData(const std::filesystem::path& gameFolder)
{
    g_tried = true;
    const std::filesystem::path exe = findExe(gameFolder);
    PeImage img;
    if (exe.empty() || !img.open(exe)) return false;
    const size_t grip = img.at(kGripTable, 16 * 4), slip = img.at(kSlipTable, 8 * 4);
    const size_t aiGrip = img.at(kAiGripTable, sizeof(OriginalData::aiSurfaceGrip)), drivers = img.at(kDriverTable, 14 * 24);
    const size_t shuffle = img.at(kShuffleTable, 256);
    if (!grip || !slip || !aiGrip || !drivers || !shuffle) return false;
    OriginalData d;
    std::memcpy(d.surfaceGrip, &img.bytes[grip], sizeof(d.surfaceGrip));
    std::memcpy(d.clutchSlipRate, &img.bytes[slip], sizeof(d.clutchSlipRate));
    std::memcpy(d.aiSurfaceGrip, &img.bytes[aiGrip], sizeof(d.aiSurfaceGrip));
    for (int i = 0; i < 14; ++i)
    {
        std::memcpy(&d.driverStyle[i], &img.bytes[drivers + 24 * size_t(i)], 4);
        std::memcpy(&d.driverSteady[i], &img.bytes[drivers + 24 * size_t(i) + 4], 4);
        std::memcpy(&d.driverPace[i], &img.bytes[drivers + 24 * size_t(i) + 8], 4);
    }
    std::memcpy(d.shuffle, &img.bytes[shuffle], 256);
    if (const size_t fade = img.at(kEngineFade, 129)) std::memcpy(d.engineFade, &img.bytes[fade], 129);
    if (const size_t pt = img.at(kParticleTypes, sizeof(d.particleTypes))) std::memcpy(d.particleTypes, &img.bytes[pt], sizeof(d.particleTypes));
    if (const size_t ts = img.at(kTyreSound, 3 * 16 * 0x24))
        for (int w = 0; w < 3; ++w)
            for (int t = 0; t < 16; ++t)
            {
                const uint8_t* e = &img.bytes[ts + size_t(w * 16 + t) * 0x24];
                OriginalData::TyreSound& o = d.tyreSound[w][t];
                std::memcpy(&o.slideMin, e, 4); std::memcpy(&o.speedMin, e + 4, 4); std::memcpy(&o.speedRange, e + 8, 4);
                std::memcpy(&o.rolling, e + 0xc, 4); std::memcpy(&o.marks, e + 0x10, 4);
                o.skidSound = e[0x1c]; o.rollSound = e[0x20];
            }
    if (const size_t sw = img.at(kTrafficSwitch, 11 * 4))
        for (int t = 0; t < 11; ++t)
        {   // the case code: xor ebx, ebx / xor eax, eax / mov bl, [list] -> count byte, then the models
            uint32_t target; std::memcpy(&target, &img.bytes[sw + 4 * size_t(t)], 4);
            const size_t code = img.at(target, 16);
            if (!code) continue;
            for (size_t k = 0; k + 6 <= 16; ++k)
                if (img.bytes[code + k] == 0x8a && img.bytes[code + k + 1] == 0x1d)
                {
                    uint32_t list; std::memcpy(&list, &img.bytes[code + k + 2], 4);
                    const size_t at = img.at(list, 1);
                    if (!at || img.bytes[at] > 32 || !img.at(list, 1 + size_t(img.bytes[at]))) break;
                    d.trafficModels[t].assign(&img.bytes[at + 1], &img.bytes[at + 1] + img.bytes[at]);
                    break;
                }
        }
    {
        bool seen[256] = {};
        for (uint8_t v : d.shuffle) { if (seen[v]) return false; seen[v] = true; }
    }
    for (const auto& row : d.aiSurfaceGrip) for (float g : row) if (!(g >= 0.1f && g <= 1.5f)) return false;
    for (int st : d.driverStyle) if (st < 0 || st > 3) return false;
    // plausibility: grip factors between 0.1 and 1.5, slip rates between 1 and 1000 (another executable would give nonsense here)
    for (float g : d.surfaceGrip) if (!(g >= 0.1f && g <= 1.5f)) return false;
    for (int r : d.clutchSlipRate) if (r < 1 || r > 1000) return false;
    d.fromGame = true;
    g_data = d;
    return true;
}

const OriginalData& originalData()
{
    if (!g_tried)
    {
        g_tried = true;
        bool ok = false;
        if (const char* dir = std::getenv("L4S_NFS3_DIR")) ok = loadOriginalData(dir);
        for (const char* dir : {".", "../nfs3/game", "../../nfs3/game"})
            if (!ok) ok = loadOriginalData(dir);
        if (!ok) std::fprintf(stderr, "lib4speed: nfs3.exe not found (set L4S_NFS3_DIR): neutral surface grip and clutch values\n");
    }
    return g_data;
}

} // namespace lib4speed::physics
