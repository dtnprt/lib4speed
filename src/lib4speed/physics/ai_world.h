/* lib4speed: the computer drivers in a race. Keeps the original's car records (the layout the ported AI in ai_driver.h works on) for all cars,
 * fills them from the Nfs3Vehicles every tick, runs the track position, the brain (8 Hz per car) and the AI dynamics instead of the force step. */
#pragma once
#include "ai_driver.h"
#include "../carspec.h"

#include <cstdint>
#include <string>
#include <vector>

namespace lib4speed { class Nfs3Vehicle; }

namespace lib4speed::physics {

class AiWorld {
public:
    /* the track folder holds tr<nn>.col (the virtual road) and speedsf.bin / speedsr.bin (the planned speeds) */
    bool init(const std::string& trackFolder, int trackNumber, bool reverse, std::string& error);
    /* slot 0 is the human player; the others drive by the AI (driver: index into the game's 14 drivers) */
    void addCar(Nfs3Vehicle* vehicle, const CarSpec& spec, bool computer, int driver, bool traffic = false);
    void setRaceStarted(bool started);
    void setLaps(int laps) { m_road.race.laps = laps; }
    /* for the racers (in the order they were added, the humans first): the start grid, one car every
       third slice, the columns alternating */
    void placeOnGrid();
    int rank(size_t slot) { return slot < m_cars.size() ? car(slot).i(0x2bc) : 0; }   // 1 = leading; 0 = not ranked
    void tick();   // the global part of a game tick: run it once before the cars tick (it is the player's before-tick hook)
    AiCar car(size_t slot) { return AiCar{m_mem.data() + m_cars[slot].rec}; }
    size_t size() const { return m_cars.size(); }

private:
    struct Car { Nfs3Vehicle* vehicle; bool computer; uint32_t rec, perf, config, state; bool placed = false; };
    uint32_t alloc(uint32_t bytes);
    void forceStep(size_t slot);
    void hitReaction(size_t slot, int kind, float impulse, const Nfs3Vehicle* other, const float* normal);
    Car* byRecord(const uint8_t* rec);

    std::vector<uint8_t> m_mem;          // all records (references are offsets into it; 0 is no record)
    uint32_t m_used = 0x100;
    std::vector<uint8_t> m_slices;       // the virtual road, 36 bytes per slice as in the COL file
    std::vector<Car> m_cars;
    AiRoad m_road;
    uint32_t m_random = 0x1234, m_randomLast = 0;
    int32_t m_hidden = 0;                // cars hidden at the moment
    uint32_t m_crtSeed = 1;              // the C library's rand() state (srand default)
    int m_tick = 0x400;                  // the game's 64 Hz counter
};

} // namespace lib4speed::physics
