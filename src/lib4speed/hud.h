/* lib4speed: the HUD. The game fills a HudData (no drawing logic in the game), a HudSkin turns it into something drawable; skins are selectable at run time (key J).
 * First skin: "data" (text panels with the numbers). Later skins: gauges, a cockpit with dashboard and steering wheel, ... the renderer only draws what a skin returns. */
#pragma once
#include "backend.h"

#include <memory>
#include <string>
#include <vector>

namespace lib4speed {

struct HudData {
    float speedKmh = 0;
    float rpm = 0, rpmRedline = 6000, rpmIdle = 900;
    int gear = 0;                  // -1 R, 0 N, 1..
    float throttle = 0, brake = 0; // 0..1 (what the car follows)
    float steer = 0;               // -1 (right) .. +1 (left)
    float steerAngleDeg = 0;       // the front wheels (cockpit steering wheel)
    int position = 1, racers = 1;  // race position
    int lap = 1, laps = 1;
    float raceTime = 0, lapTime = 0, bestLap = -1;
    std::string message;           // e.g. "Police in sight"
    std::string banner;            // a big message in the middle (countdown, BUSTED)
    int tickets = -1;              // NFS4 Hot Pursuit: the racer's tickets (-1: not shown)
    std::string carName;
};

class HudSkin {
public:
    virtual ~HudSkin() = default;
    virtual const char* name() const = 0;
    virtual std::vector<TextPanel> build(const HudData& data, int screenWidth, int screenHeight) const = 0;
};

std::vector<std::unique_ptr<HudSkin>> createHudSkins();   // all available skins, the first is the default

} // namespace lib4speed
