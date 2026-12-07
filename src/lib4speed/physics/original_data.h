/* lib4speed physics: the few values of the original game that are not in its data files but in nfs3.exe itself (the grip of the road surfaces and the clutch
 * slip rates). lib4speed ships none of them: they are read from the player's own nfs3.exe, like the tracks and cars from the game folder. Without the file the
 * engine runs with neutral values (all surfaces full grip, one slip rate) and says so. */
#pragma once
#include <filesystem>

namespace lib4speed::physics {

struct OriginalData
{
    float surfaceGrip[16];    // grip factor per road surface type (FRD polygon flags & 0x3f, the low 16)
    int clutchSlipRate[8];    // rpm change per tick while the clutch slips, per gear
    bool fromGame = false;    // false: neutral values, nfs3.exe was not found or not recognised
};

/* reads nfs3.exe from the game folder; returns false (and keeps the neutral values) when it is missing or not the expected file */
bool loadOriginalData(const std::filesystem::path& gameFolder);
/* the values in use; on first use without loadOriginalData it looks for nfs3.exe in $L4S_NFS3_DIR, the current folder and ../nfs3/game */
const OriginalData& originalData();

} // namespace lib4speed::physics
