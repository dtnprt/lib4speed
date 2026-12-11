/* lib4speed: the tables that exist only in the player's nfs4.exe (the game folder above DATA/TRACKS/<name>), read by address.
 * Only the one release these addresses were taken from is accepted: its track names "Hills\0Germany" must sit. */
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

class Nfs4Exe {
public:
    /* trackFolder: DATA/TRACKS/<name> (links resolved); false without a recognised nfs4.exe */
    bool load(const std::string& trackFolder)
    {
        namespace fs = std::filesystem;
        m_img.clear();
        std::error_code ec;
        const fs::path game = fs::canonical(fs::path(trackFolder), ec).parent_path().parent_path().parent_path();
        fs::path exe;
        for (const auto& e : fs::directory_iterator(game, ec))
        {
            std::string n = e.path().filename().string();
            for (char& ch : n) ch = char(std::tolower(static_cast<unsigned char>(ch)));
            if (n == "nfs4.exe") exe = e.path();
        }
        if (exe.empty()) return false;
        std::ifstream f(exe, std::ios::binary);
        m_img.assign(std::istreambuf_iterator<char>(f), std::istreambuf_iterator<char>());
        if (m_img.size() < 0x400) { m_img.clear(); return false; }
        std::memcpy(&m_pe, m_img.data() + 0x3c, 4);
        if (size_t(m_pe) + 0x200 > m_img.size() || std::memcmp(m_img.data() + m_pe, "PE\0\0", 4) != 0) { m_img.clear(); return false; }
        const uint8_t* names = at(0x598e15, 14);
        if (!names || std::memcmp(names, "Hills\0Germany", 14) != 0) { m_img.clear(); return false; }
        return true;
    }
    bool loaded() const { return !m_img.empty(); }
    /* the initialised data of the image at `address`, nullptr outside it */
    const uint8_t* at(uint32_t address, size_t bytes) const
    {
        if (m_img.empty()) return nullptr;
        uint16_t sections, optSize; std::memcpy(&sections, m_img.data() + m_pe + 6, 2); std::memcpy(&optSize, m_img.data() + m_pe + 20, 2);
        uint32_t imageBase; std::memcpy(&imageBase, m_img.data() + m_pe + 24 + 28, 4);
        for (uint16_t s = 0; s < sections; ++s)
        {
            const uint8_t* h = m_img.data() + m_pe + 24 + optSize + 40 * s;
            uint32_t va, rawSize, raw; std::memcpy(&va, h + 12, 4); std::memcpy(&rawSize, h + 16, 4); std::memcpy(&raw, h + 20, 4);
            va += imageBase;
            if (raw != 0 && address >= va && address + bytes <= va + rawSize && raw + (address - va) + bytes <= m_img.size()) return m_img.data() + raw + (address - va);
        }
        return nullptr;
    }

private:
    std::vector<uint8_t> m_img;
    uint32_t m_pe = 0;
};

} // namespace lib4speed
