/* lib4speed parity: the state trace and input record format shared by the original game (src/nfs3hp/parity.cpp) and our own physics (viewer --replay).
 * One line per 32 Hz physics tick n (n = 0 is the first tick of the race, the tick counter 0x23c of the original), sampled BEFORE the tick runs, in GAME coordinates:
 *   S n tick px py pz vx vy vz m0..m8 (orientation rows right, up, forward) wx wy wz (angular velocity, turns/s) rpm gear air contact thr brk steer in_steer in_thr in_brk in_btn
 * floats are written with %.9g (round trip exact). Input file: "I n steer thr brk btn" (signed steer, 0..255 pedals), valid from tick n until the next line. */
#pragma once
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

namespace lib4speed {

struct ParityRecord {
    int n = 0, tick = 0;   // tick = the game's own counter 0x7d3684 (64 Hz count)
    float pos[3] = {}, vel[3] = {}, matrix[9] = {}, angVel[3] = {};
    int rpm = 0, gear = 0, air = 0;
    float contact = 0;
    int thr = 0, brk = 0, steer = 0;           // the values the car follows (car+0x508, 0x509, 0x51c)
    int inSteer = 0, inThr = 0, inBrk = 0, inBtn = 0;   // controller bytes of the tick
    float axes[9] = {};     // body axes car+0xc0 (NOT exactly orthonormal in the original: row lengths 0.9998..0.9999; sub_4a2260 shrinks the velocity by that); optional line "B n a0..a8" after the S line
    bool hasAxes = false;
    int rotCounter = 64;     // car+0x8c: calls left until sub_4a2e20 re-orthonormalises the axes (reload 64)
    float rotAccum = 0;      // car+0x94: accumulated rotation (turns)
};

struct ParityInput { int n, steer, thr, brk, btn; };

inline void writeParity(std::FILE* f, const ParityRecord& r)
{
    std::fprintf(f, "S %d %d", r.n, r.tick);
    for (float v : r.pos) std::fprintf(f, " %.9g", double(v));
    for (float v : r.vel) std::fprintf(f, " %.9g", double(v));
    for (float v : r.matrix) std::fprintf(f, " %.9g", double(v));
    for (float v : r.angVel) std::fprintf(f, " %.9g", double(v));
    std::fprintf(f, " %d %d %d %.9g %d %d %d %d %d %d %d\n", r.rpm, r.gear, r.air, double(r.contact), r.thr, r.brk, r.steer, r.inSteer, r.inThr, r.inBrk, r.inBtn);
}

inline void writeParityAxes(std::FILE* f, int n, const float* a, int rotCounter, float rotAccum)
{
    std::fprintf(f, "B %d", n);
    for (int i = 0; i < 9; ++i) std::fprintf(f, " %.9g", double(a[i]));
    std::fprintf(f, " %d %.9g\n", rotCounter, double(rotAccum));
}

inline bool parseParityAxes(const char* line, ParityRecord& r)
{
    int n; float a[9];
    int cnt = 64; float acc = 0;
    if (std::sscanf(line, "B %d %f %f %f %f %f %f %f %f %f %d %f", &n, a, a + 1, a + 2, a + 3, a + 4, a + 5, a + 6, a + 7, a + 8, &cnt, &acc) < 10) return false;
    r.rotCounter = cnt; r.rotAccum = acc;
    for (int i = 0; i < 9; ++i) r.axes[i] = a[i];
    r.hasAxes = true;
    return true;
}

inline bool parseParity(const char* line, ParityRecord& r)
{
    float f[18]; int tail[7]; float contact; int rpm, gear, air;
    int n, tick;
    if (std::sscanf(line, "S %d %d %f %f %f %f %f %f %f %f %f %f %f %f %f %f %f %f %f %f %d %d %d %f %d %d %d %d %d %d %d", &n, &tick, f, f + 1, f + 2, f + 3, f + 4, f + 5, f + 6, f + 7, f + 8, f + 9, f + 10, f + 11, f + 12, f + 13, f + 14, f + 15, f + 16, f + 17,
                    &rpm, &gear, &air, &contact, tail, tail + 1, tail + 2, tail + 3, tail + 4, tail + 5, tail + 6) != 31)
        return false;
    r.n = n; r.tick = tick;
    for (int i = 0; i < 3; ++i) { r.pos[i] = f[i]; r.vel[i] = f[3 + i]; r.angVel[i] = f[15 + i]; }
    for (int i = 0; i < 9; ++i) r.matrix[i] = f[6 + i];
    r.rpm = rpm; r.gear = gear; r.air = air; r.contact = contact;
    r.thr = tail[0]; r.brk = tail[1]; r.steer = tail[2]; r.inSteer = tail[3]; r.inThr = tail[4]; r.inBrk = tail[5]; r.inBtn = tail[6];
    return true;
}

inline std::vector<ParityInput> readParityInput(const char* path)
{
    std::vector<ParityInput> v;
    if (std::FILE* f = std::fopen(path, "r"))
    {
        char line[256];
        while (std::fgets(line, sizeof(line), f))
        {
            ParityInput i{};
            if (std::sscanf(line, "I %d %d %d %d %d", &i.n, &i.steer, &i.thr, &i.brk, &i.btn) >= 4) v.push_back(i);
        }
        std::fclose(f);
    }
    return v;
}

} // namespace lib4speed
