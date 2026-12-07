/* lib4speed physics: the few values of the original game that are not in its data files but in nfs3.exe itself (the grip of the road surfaces, the clutch
 * slip rates and two tables of the computer drivers). lib4speed ships none of them: they are read from the player's own nfs3.exe, like the tracks and cars from the game folder. Without the file the
 * engine runs with neutral values (all surfaces full grip, one slip rate) and says so. */
#pragma once
#include <filesystem>
#include <vector>

namespace lib4speed::physics {

struct OriginalData
{
    float surfaceGrip[16];    // grip factor per road surface type (FRD polygon flags & 0x3f, the low 16)
    int clutchSlipRate[8];    // rpm change per tick while the clutch slips, per gear
    float aiSurfaceGrip[16][3];   // grip the computer drivers see, per road surface type and weather (dry, wet, snow?)
    int driverStyle[14];      // behaviour class (0..2) of each computer driver
    int driverSteady[14];     // 0: the driver's pace varies over time
    int driverPace[14];       // 0..2 (and more): how close to the planned speed the driver goes
    uint8_t shuffle[256];     // a permutation of 0..255: the race setup's picks (drivers, cars) start at shuffle[(race seed + index) % 256]
    uint8_t engineFade[129];                   // the engine sound's cross fade by the smoothed throttle (0..127 rising, equal-power like)
    /* the tyre sounds per road condition (car+0x160: dry, wet, snow) and surface type */
    struct TyreSound
    {
        float slideMin;      // +0x00: a slide above this makes the surface's skid sound even where skidding leaves no marks
        float speedMin;      // +0x04: rolling noise (rear wheels) above this speed (car+0xb8)
        float speedRange;    // +0x08: ... reaching full strength (5) this much faster
        int rolling;         // +0x0c: the surface has its own sound
        int marks;           // +0x10: skidding leaves marks (and makes the skid sound)
        uint8_t skidSound;   // +0x1c: the sound of a skid (1 tarmac, 7 gravel, 3 wet, 15 ...)
        uint8_t rollSound;   // +0x20: the sound of rolling over it (4 gravel, 2 wet, 14 ...)
    };
    TyreSound tyreSound[3][16];
    /* the particle types (14 records of 0x80 bytes: count, life, rate, speeds, drift, gravity, spin, drag, size, growth, colour and its fade,
       blend flag, streak flag, draw distance); all zero without the game: no particles */
    uint8_t particleTypes[14][0x80];
    std::vector<uint8_t> trafficModels[11];   // per track: the traffic car models (50.. = carmodel/traffic/0000..)
    bool fromGame = false;    // false: neutral values, nfs3.exe was not found or not recognised
};

/* reads nfs3.exe from the game folder; returns false (and keeps the neutral values) when it is missing or not the expected file */
bool loadOriginalData(const std::filesystem::path& gameFolder);
/* the values in use; on first use without loadOriginalData it looks for nfs3.exe in $L4S_NFS3_DIR, the current folder and ../nfs3/game */
const OriginalData& originalData();

} // namespace lib4speed::physics
