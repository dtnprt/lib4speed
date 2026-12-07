/* lib4speed physics: builds the physics parameters of a car from its carp.txt data (the same derivation the original's car setup sub_4a78b6/4a0d20 performs).
 * Data driven: nothing here is specific to one car. */
#pragma once
#include "car_tick.h"
#include "../carspec.h"

#include <string>

namespace lib4speed::physics {

struct CarDataOptions {
    bool automaticGearbox = true;     // the game uses the automatic tables (items 75..79) unless the manual gearbox is chosen
    double driverSkill = 1.0;         // driver+0x54
    double driverGrip = 1.0;          // driver+0x58
    int playerCount = 1;
    int gameMode = 0;
};

bool buildCarParams(const CarSpec& spec, const CarDataOptions& options, CarParams& out, std::string& error);

} // namespace lib4speed::physics
