/* lib4speed: the cockpit of the "in car" view: the car's dash.qfs (640x480 dashboard picture with a transparent windscreen and the steering wheel sprite) drawn as sprites,
 * the rev counter and speedometer needles, the wheel turned with the steering. Layout of the original: the 4:3 picture fills the window height, centred. */
#pragma once
#include "backend.h"

#include <string>
#include <vector>

namespace lib4speed {

class Dashboard {
public:
    /* path of dash.qfs; false when it cannot be read */
    bool load(Backend& backend, const std::string& dashQfsPath);
    bool loaded() const { return m_dash != 0; }
    /* sprites for a window of this size; steer = -1 (right) .. +1 (left) */
    std::vector<Sprite> build(int width, int height, float rpm, float speedKmh, float steer) const;

private:
    uint32_t m_dash = 0, m_wheel = 0;
    int m_wheelW = 0, m_wheelH = 0;
};

} // namespace lib4speed
