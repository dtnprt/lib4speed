/* lib4speed: NFS4's computer drivers in a lib4speed race. Keeps the original's records (car 0xad4 bytes, performance and driver
 * blocks, the brain's scratch, the step's globals) in a memory of its own, in the layout the ported AI (nfs4_ai.h) works on.
 * Every tick it writes the cars' state into the records, runs the track position (slice, lateral position, lane, headings,
 * speed along the road), the ranking and the racer brain; the AI cars' force step is the ported motion step .
 * The road is the virtual road of TR.FRD (0x54 byte slices), the racing line and planned speeds come from SPDFA.BIN / SPDRA.BIN.
 * The few tables of the original that are in nfs4.exe only (driver styles, catch up, surface factors) are read from the player's
 * own nfs4.exe (the game folder above DATA/TRACKS); without it the AI runs with neutral values.
 * Not as in the original: the slice comes from the car's position on the virtual road (the original follows the road polygons),
 * the road basis under the car is interpolated between the slices. */
#pragma once
#include "nfs4_ai.h"
#include "../carspec.h"

#include <cstdint>
#include <glm/glm.hpp>
#include <string>
#include <vector>

namespace lib4speed { class Nfs3Vehicle; }

namespace lib4speed::physics {

class Nfs4AiRace {
public:
    /* trackFolder: DATA/TRACKS/<name> of NFS4 (TR.FRD, SPDFA.BIN); skill 0..2 (the game's) */
    bool init(const std::string& trackFolder, bool reverse, int skill, std::string& error);
    /* slot 0 is the human player; driver: index into the game's driver table (style, pace) */
    /* trafficModel > 0: a traffic car of that model (50..64, driver record +0x14); it starts parked (car+0x5a8 bit 2) and the
       brain gate brings it onto the road near the racers */
    /* police: a police car (car flag 0x20, model: driver record +0x14); it starts parked like traffic, the dispatcher
       gives it a spawn point spread over the track, the police task brings it on the road and chases speeders */
    void addCar(Nfs3Vehicle* vehicle, const CarSpec& spec, bool computer, int driver, int trafficModel = 0, bool police = false);
    struct TrafficModel { int id; std::string folder; };   // the folder under DATA/CARS/TRAFFIC
    /* the original's pick: the track's list of nfs4.exe, the least used entries from the shuffle table at
       raceSeed + slot; empty when nfs4.exe is not found */
    static std::vector<TrafficModel> trafficModels(const std::string& trackFolder, int32_t raceSeed, int firstSlot, int count);
    void setConditions(bool night, bool weather);   // before addCar: the parked time of traffic grows
    void setTicketsToLose(int n) { m_w.ticketsToLose = n; }   // the game's (Hot Pursuit option)
    bool hornOn(size_t slot) const { return slot < m_cars.size() && const_cast<Nfs4AiRace*>(this)->rec(m_cars[slot].rec).b(0x456) != 0; }   // car+0x456: the horn sounds
    /* the human's horn (car+0x456, set from the input by): the car ahead may honk back and let the human pass */
    void setHorn(size_t slot, bool on) { if (slot < m_cars.size() && !m_cars[slot].computer) rec(m_cars[slot].rec).b(0x456) = on ? 1 : 0; }
    bool policeCar(size_t slot) const { return slot < m_cars.size() && m_cars[slot].police; }
    bool sirenOn(size_t slot) const { return slot < m_cars.size() && m_cars[slot].police && (const_cast<Nfs4AiRace*>(this)->rec(m_cars[slot].rec).b(0x6c4) & 0x10) != 0; }   // car+0x6c4 bit 4
    /* the police pull the car over (states 5 and 6): the application takes the controls away and brakes */
    /* the roadblock objects in viewer coordinates: flares and barriers (the pool of 6, Median or HayBale) */
    struct Prop { bool barrier = false; int index = 0; float pos[3] = {}, forward[3] = {0, 0, 1}, up[3] = {0, 1, 0}; };
    std::vector<Prop> props();
    /* the police spike strips (8 records of 0x50): laid by the police task, an upright quad 0.5 m
       high across the lane; armed from their start tick (before it they blink: 16 ticks shown, 16 hidden). Viewer coordinates */
    struct SpikeStrip { float corner[4][3] = {}; float repeat = 1.f; bool shown = true; int index = 0; };
    std::vector<SpikeStrip> spikeStrips();
    uint32_t flatTyres(size_t slot) const { return slot < m_cars.size() ? const_cast<Nfs4AiRace*>(this)->rec(m_cars[slot].rec).u(0xa0c) : 0u; }
    int tickets(size_t slot) const { return slot < m_cars.size() ? const_cast<Nfs4AiRace*>(this)->rec(m_cars[slot].rec).i(0x2b0) : 0; }   // racer+0x2b0
    bool arrested(size_t slot) const { return slot < m_cars.size() && const_cast<Nfs4AiRace*>(this)->rec(m_cars[slot].rec).i(0x2ac) == 4; }   // out of the race: the ticket limit
    bool policeInRace() const { for (const Car& c : m_cars) if (c.police) return true; return false; }
    uint32_t humanState(size_t slot) const { return slot < m_cars.size() ? const_cast<Nfs4AiRace*>(this)->rec(m_cars[slot].rec).u(0x688) : 0u; }
    bool heldByPolice(size_t slot) const { const uint32_t s = humanState(slot); return s == 5 || s == 6; }
    void placeOnGrid();            // the original's grid (measured): a car every 3 slices before the line, alternating sides, the player at the back
    void setRaceStarted(bool started);
    void setLaps(int laps) { m_laps = laps; }
    int rank(size_t slot) const;
    int lap(size_t slot) const { return slot < m_cars.size() ? m_cars[slot].lap : 0; }   // completed laps (-1 on the grid behind the line)   // 1 = leading; 0 = not ranked
    size_t size() const { return m_cars.size(); }
    void tick();                   // the global part of a game tick (the player's before-tick hook)
    bool tablesFromGame() const { return m_fromGame; }

private:
    struct Car { Nfs3Vehicle* vehicle; bool computer; uint32_t rec, perf, driver, wait; int slice = -1, lap = 0, grid = 0, finishedAt = 0; bool traffic = false, police = false, placed = false, aiDriven = false; };
    static void placeCallback(const Nfs4AiWorld& w, Nfs4Rec car, int slice, const float offset[3], int reversed);
    static uint32_t hostCallback(const Nfs4AiWorld& w, uint32_t address, uint32_t eax, uint32_t edx, uint32_t ebx, uint32_t ecx);
    Nfs4Rec spike(uint32_t i) { return Nfs4Rec{const_cast<uint8_t*>(m_w.wrecks) + 0x50 * size_t(i & 7)}; }
    float laneOffset(int slice, int lane) const;
    glm::vec3 spikeEnd(int slice, int lane, bool side) const;
    void placeSpikeStrip(uint32_t index, int slice, int lane, int tick);
    void spikeTick(Car& c);        // (the hit) and (no puncture flag: the tyres are whole)
    Car* carOf(Nfs4Rec r);
    uint32_t alloc(uint32_t bytes);
    Nfs4Rec rec(uint32_t a) { return Nfs4Rec{m_mem.data() + a}; }
    void writeRecord(Car& c);      // the vehicle's state -> the car record
    void trackPosition(Car& c);    // for one car
    void rankCars();
    void forceStep(size_t slot);
    void resetCar(Car& c, int ahead);   // car_user_reset: ahead slices on, on a free lane, standing
    bool loadExeTables(const std::string& exePath);
    void policeSetUp();            // the race set-up's police part: (car events),
    void initGlobals();            // tuning, lane widths, speed scale, side rule, max planned speed

    std::vector<uint8_t> m_mem;    // all records and globals (references are offsets into it; 0 is no record)
    uint32_t m_used = 0x100;
    std::vector<uint8_t> m_slices; // the virtual road: 0x54 bytes per slice, as in TR.FRD
    uint32_t m_propPool[6] = {};   // the barrier records
    std::vector<uint8_t> m_speedFile;   // planned speeds (byte per 2 slices), lanes (byte per slice), racing line (float per slice)
    std::vector<Car> m_cars;
    Nfs4AiWorld m_w;
    // the original's tables from nfs4.exe
    std::vector<int32_t> m_styles;      // 32 bytes per driver
    std::vector<float> m_catchUp;       // rows of 4 per difficulty
    std::vector<float> m_surfaceSpeed;  // [grip index][surface]
    std::vector<float> m_surfaceGrip;
    std::vector<uint8_t> m_sections;    // the track's section table
    std::vector<uint32_t> m_sliceInfo;  // per slice
    std::string m_hornPatterns[8];
    bool m_fromGame = false;
    uint32_t m_random = 0x1234, m_randomMul = 0x297d, m_randomLast = 0;
    std::vector<uint32_t> m_carList, m_humanList, m_racerList, m_aiList, m_trafficList, m_policeList;
    int32_t m_parked = 0;
    float m_laneJitter[4] = {-0.6f, -0.2f, 0.3f, 1.2f};
    float m_parkOffset[3] = {0.f, 100.f, 0.f};          // parked 100 m above slice 0
    float m_spawnOffset[3] = {0.f, 0.f, 0.f};           // (its third value: not known here)
    bool m_night = false, m_weather = false;
    int m_tick = 0x200;
    int m_laps = 2;
    int m_skill = 1;
    bool m_started = false;
};

} // namespace lib4speed::physics
