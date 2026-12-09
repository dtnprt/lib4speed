/* lib4speed physics: the motion step of NFS4's computer driven cars (opponents, traffic, police), ported from the original.
 * NFS4 sends a car with category bit 0x02 (car+0x1f8) to its own dynamics instead of the force step of a human car: it turns the
 * target the AI's brain picked (lateral offset, desired speed) into local accelerations, yaw and simulated engine rpm. The port
 * works on the original's records (car 0xad4 bytes, performance block, the virtual road of 0x54 byte slices), so it can be checked
 * against the original word by word (src/nfs4hp/ai_bridge.cpp, NFS4_AI=shadow). Addresses of the game's globals are not part of
 * the port: the caller fills Nfs4AiWorld.
 * Arithmetic follows the original's x87 code: intermediate values in double, rounded to float where the original stores them. */
#pragma once
#include <cstdint>
#include <cstring>

namespace lib4speed::physics {

/* a record seen through raw offsets */
struct Nfs4Rec
{
    uint8_t* r = nullptr;
    float& f(uint32_t o) const { return *reinterpret_cast<float*>(r + o); }
    int32_t& i(uint32_t o) const { return *reinterpret_cast<int32_t*>(r + o); }
    uint32_t& u(uint32_t o) const { return *reinterpret_cast<uint32_t*>(r + o); }
    uint16_t& w(uint32_t o) const { return *reinterpret_cast<uint16_t*>(r + o); }
    uint8_t& b(uint32_t o) const { return r[o]; }
    float* v(uint32_t o) const { return reinterpret_cast<float*>(r + o); }

    // car record fields of the AI (NFS3 offsets in brackets)
    int32_t& slice() const { return i(0xf8); }               // the road slice the car is on
    float* position() const { return v(0x8); }
    float* velocity() const { return v(0x14); }
    float* roadRight() const { return v(0xa4); }             // the across row of the road basis under the car (0x124)
    float* axes() const { return v(0x34); }                  // body axes, rows right, up, forward
    float* angularVelocity() const { return v(0x58); }
    float* localForce() const { return v(0x428); }           // local acceleration the AI asks for (0x4e0)
    float* localVelocity() const { return v(0x434); }        // (0x4f0)
    float* localAngular() const { return v(0x440); }
    int32_t& rpm() const { return i(0x4e0); }                // (0x590)
    float& desiredSpeed() const { return f(0x804); }         // (0x7b0)
    float& lateralTarget() const { return f(0x808); }        // where the lateral offset goes (0x7b4)
    float& lateralPosition() const { return f(0x818); }      // the car's offset from the road centre (0x7b8)
    float& trackSpeed() const { return f(0x824); }           // |speed along the road| (0x7c4)
    float& lateralOffset() const { return f(0x828); }        // offset of the target point from the road centre (0x7c8)
    int32_t& backingUntil() const { return i(0x830); }       // (0x7d0)
    int32_t& backing() const { return i(0x834); }            // 1: the car backs up (0x7d4)
    uint8_t& aiFlags() const { return b(0x5a8); }            // 0x04 no motion, 0x40 backing is timed, 0x80 special mode (0x620)
    uint32_t perfAddress() const { return u(0x474); }        // the performance block (0x528)
    uint32_t followed() const { return u(0x5b0); }           // the car this one follows (0x624)
    int32_t& lane() const { return i(0x5c4); }               // the lane the car keeps, 0..13 (0x638)
    float* target() const { return v(0x80c); }              // the steering target relative to the car
};

/* the AI step's shared values (globals of the original, one set for all cars) */
struct Nfs4AiStepGlobals
{
    float* dt = nullptr;              // time step of the integration
    int32_t* substeps = nullptr;      // how often the damping is applied
    float* headingError = nullptr;    // heading minus target direction (turns)
    float* damping = nullptr;         // velocity factor per substep (0: none)
    float* accel = nullptr;           // 3 floats: an extra acceleration in the frame at car+0xa4 (the modes' road frame)
    float* heading = nullptr;         // the car's heading (turns, 0..1)
    float* targetDirection = nullptr; // direction to the target (turns, 0..1)
};

/* what the motion step reads and writes outside the car record */
struct Nfs4AiWorld
{
    uint8_t* mem = nullptr;           // the game's address space: address a is mem + a (records reference each other by address)
    uint64_t memSize = 0x100000000ull;  // its size (the original reaches all of it with an index outside a table)
    int32_t tick = 0;                 // race tick (64 Hz)
    bool raceRunning = true;          // false during the count down: the cars stand
    const uint8_t* slices = nullptr;  // the virtual road, 0x54 bytes per slice
    int sliceCount = 0;
    int trackId = 0;                  // the track number (per track section speeds)
    const float* racingLine = nullptr;   // per slice: the lateral offset of the racing line; null: the centre (0)
    const uint8_t* racingLanes = nullptr; // per slice: the racing lane in the high nibble; null: lane 7 everywhere
    bool reverse = false;             // the race runs the track backwards
    int reverseRaw = 0;               // its raw value, xor'ed with flags by some functions
    const float* surfaceGrip = nullptr;  // [grip index car+0x1d8][surface car+0xe0], rows of 3
    Nfs4AiStepGlobals g;
    const float* tuning = nullptr;    // the AI dynamics tuning block (58 floats, set at start up; offsets Nfs4AiTune)
    int gameMode = 0;                 // 0 / 2: body damage slows the AI
    int skill = 0;                    // opponents: 0 slower (x0.9 acceleration late in the race), 1 (x0.95), 2 normal
    int raceOptionBoost = 0;          // a race option: 2 gives the AI x1.05 acceleration late in the race (meaning not known yet)
    uint32_t pursuitTarget = 0;       // the car the police chase (record address)
    uint32_t* randomState = nullptr;  // the game's small random generator: state (16 bit), multiplier, last product
    const uint32_t* randomMultiplier = nullptr;
    uint32_t* randomLast = nullptr;
    const int32_t* driverStyles = nullptr;   // per driver: style value, stride 8 ints
    int styleMin = 0, styleMax = 0;   // the style values are clamped to this range
    // the brain (the driver tasks that pick lane, target and speed)
    uint8_t* brain = nullptr;         // the brain's scratch (NFS4 : lane votes, neighbours; offsets as there)
    const uint32_t* humanCars = nullptr;   // the human players' car records
    int humanCount = 0;
    bool nearRangeA = false, nearRangeB = false;
    const float* laneInverse = nullptr;    // 4 / n for a side n quarter metres wide (entry 0 is 0)
    const uint32_t* cars = nullptr;        // all car records, count carCount
    int carCount = 0;
    int sideRule = 0;                      // keep right (1) / left (-1)
    bool sideRuleOff = false;
    int gameType = 0;                      // 3: pursuit
    int pursuitRole = 0;                   // 1 with gameType 3: special police events
    int32_t raceStartTick = 0;
    uint8_t* humanLists = nullptr;         // counts (u16 behind, ahead), human cars behind [8], ahead [8], nearest distance
    float trackSpeedScale = 1.0f;          // (0.88)
    const uint8_t* plannedSpeeds = nullptr;   // the racing line's speed (m/s) per two slices; used when racingLine is set
    uint32_t leader = 0;                   // the race leader's record
    bool ranking = false;
    int carsInRace = 0;
    const float* catchUp = nullptr;        // the catch up row of the difficulty : ahead factor, slices, behind ...
    int laps = 0;                          // above 1: the catch up factor is capped at 0.05
    int raceFlags = 0;                     // bit 0x10: no speed factors
    const float* surfaceSpeed = nullptr;   // [grip index][surface] speed factor
    bool noPassingStart = false;
    uint32_t startFollowTarget = 0;        // the car followed in the start phase
    int aiCount = 0;                       // the AI driven racers (list aiCars); the race opening scales with it
    int blockMode = 0;                     // who the AI blocks: 0 all when in the front half, 1 humans always, 2 humans only
    int racers = 0;
    const uint32_t* hazards = nullptr;     // records with +4 active, +8 position, +0xf8 slice
    int hazardCount = 0;
    const uint8_t* wrecks = nullptr;       // 8 records of 0x50: +0 active, +0x34 slice, +0x38 lane
    const uint8_t* props = nullptr;        // records of 0x224: +0x20 mass, +0xf8 slice, +0x1a0 lateral
    int propCount = 0;
    uint32_t* hornFree = nullptr;          // free list of horn events
    uint8_t* hornLists = nullptr;
    const char* hornPatterns[8] = {};      // the honk sequences (..): 4 at a car ahead, 4 at a human behind; letters - '@' = 5 tick steps
    // traffic
    bool night = false;                    // traffic without lights keeps 40 mph instead of 85
    int damageOption = 0;                  // 0 / 2: badly damaged traffic pulls over
    const uint32_t* trafficCars = nullptr; // the traffic cars' records, count trafficCount
    int trafficCount = 0;
    const char* trafficHonk = nullptr;     // the honk of traffic at an oncoming racer ("MBT")
    // traffic spawning (the brain gate's park / unpark)
    const uint32_t* watched = nullptr;     // the cars traffic spawns around (humans and racers with car flag 4), count watchedCount
    int watchedCount = 0;
    int humanSlots = 0;                    // the human players' second count
    const uint32_t* aiCars = nullptr;      // the AI driven racers, count aiCount
    int32_t* parkedCount = nullptr;        // traffic cars parked
    int maxActiveTraffic = 0;
    int parkTicksRange = 0;                // a parked car waits 1..this brain calls
    const float* laneJitter = nullptr;     // 4 lateral offsets for a spawned car
    const float* parkOffset = nullptr;     // where a parked car waits: slice 0 + this offset (3 floats)
    const float* spawnOffset = nullptr;    // the offset template of a spawned car (3 floats; [0], [1] replaced)
    /* placing a car on the road (the original's (car, slice, offset {lateral, height, ?}, reversed)): the host does it
       (nfs4hp: the original function; the viewer: its own placement), then the port sets the speed along car+0x4c.
       repairCar: the original's (damage cleared). */
    void (*placeCar)(const Nfs4AiWorld& w, Nfs4Rec car, int slice, const float offset[3], int reversed) = nullptr;
    void (*repairCar)(const Nfs4AiWorld& w, Nfs4Rec car) = nullptr;
    void* host = nullptr;                  // for the callbacks
    // the police (Hot Pursuit): spawn points at car+0x774 (n: slice << 16, byte +6 oncoming); the racers they chase
    const uint32_t* pursuedCars = nullptr; // count pursuedCount
    int pursuedCount = 0;
    int policeCount = 0;                   // the cars of the 0x20 list (humans and police)
    const uint32_t* racerCars = nullptr;   // the racers, count racers
    uint32_t* carEventFree = nullptr;      // free list of the car event nodes (32 x {kind, other, next})
    int32_t bustsToWin = 999;              // a police car's busts that end its race
    int32_t ticketsToLose = 0;             // the busts that end a racer's race
    int32_t bustViewMode = 0;              // 1: a bust sets bustView
    int32_t* bustView = nullptr;
    uint32_t heli = 0;                     // the helicopter object (order record at +0x298), heliCount
    int32_t heliCount = 0;
    const uint32_t* policeCars = nullptr;  // the police cars, count policeCount
    const uint32_t* helis = nullptr;       // the helicopter objects, count heliCount
    const uint32_t* humanSlotCars = nullptr;   // the list counted by humanSlots
    int32_t policeModel16 = -1;            // the model id of the game's car 0x16 ((0x16)): police of it get no car+0x6c5 bit 1
    uint32_t roadblocks = 0;               // 4 roadblock records of 0x210 : +0 state, +4 slice, +8 cars, +0xc car list, +0x200 objects
    /* the roadblock objects: flares in the slot (+0x2c + 0x9c * i: +4 end tick, +8 3x3 axes, +0x2c position) and barriers
       from this pool (Hot Pursuit: 6 records, +4 in use, +8 slice, +0xc offset across, +0x10 reversed). Without a pool: hostCall */
    const uint32_t* propPool = nullptr;
    int propPoolCount = 0;
    int32_t* policeScratch = nullptr;      // 5 dwords: target moving, target same way, slice distance, lane side, ahead xor way
    const uint32_t* radioEventBits = nullptr;   // per radio event the bit it keeps in a car's car+0x5ac
    const uint8_t* policeData = nullptr;   // spawn points 8 x 20 bytes, +0x140 per police a bit mask of the racers it radioed about
    const uint32_t* sliceInfo = nullptr;   // a dword per slice : +0 u16, +1 bit 2 no turning, +2 / +3 section bytes
    uint32_t viewCar = 0;                  // the car the sound follows
    /* a function of the original the host provides (eax, edx, ebx as its register arguments; guest addresses for records):
        police radio (car, event, other car), sound (id), clear police spot (index),
        car_user_reset (car, slices ahead). nfs4hp runs the original; the viewer maps what it has. nullptr: none */
    uint32_t (*hostCall)(const Nfs4AiWorld& w, uint32_t address, uint32_t eax, uint32_t edx, uint32_t ebx, uint32_t ecx) = nullptr;   // returns eax
    uint32_t addr(Nfs4Rec r) const { return uint32_t(r.r - mem); }
    mutable int resetAhead = 0;            // set when a port returns false because the original resets the car here: car_user_reset(car, resetAhead) // per car slot 24 bytes, the head of its horn event list first // race options that shrink the "human near" range (x0.9, x0.6)
    Nfs4Rec rec(uint32_t address) const { return Nfs4Rec{mem + address}; }
    int32_t& brainI(uint32_t off) const { return *reinterpret_cast<int32_t*>(brain + off); }
    float& brainF(uint32_t off) const { return *reinterpret_cast<float*>(brain + off); }
};

/* offsets into the tuning block (floats; the values the original sets at start up in brackets) */
namespace Nfs4AiTune {
enum : uint32_t {
    // the fast mode (on the racing line above 13.4 m/s)
    fastLatGain = 0x04, fastLatMax = 0x08, fastLatAccMax = 0x0c, fastLatAccGain = 0x10, fastYawGain = 0x14,   // 5, 32, 38, 4, 2.5
    fastYawMax = 0x18, fastYawAccMax = 0x1c, fastYawAccGain = 0x20, fastLowSpeed = 0x24,                       // 0.8, 0.8, 5, 22.35
    fastLatPerSpeed = 0x28, fastYawPerSpeed = 0x2c,                                                             // 0.129, 0.012
    // the slow mode (manoeuvring, backing up)
    slowLatMax = 0x60, slowLatAccMax = 0x64, slowLatAccGain = 0x68, slowYawGain = 0x6c, slowYawMax = 0x70,     // 16, 38, 3, 2.5, 1.6
    slowYawAccMax = 0x74, slowYawAccGain = 0x78, slowLatPerSpeed = 0x80, slowYawPerSpeed = 0x84,               // 0.8, 10, 0.01, 0.02
    // the slip mode
    slipLatMax = 0x8c, slipLatAccMax = 0x90, slipLatAccGain = 0x94, slipYawGain = 0x98, slipYawMax = 0x9c,     // 32, 40, 6, 3, 3
    slipYawAccMax = 0xa0, slipYawAccGain = 0xa4, slipLatPerSpeed = 0xac, slipYawPerSpeed = 0xb0,               // 1, 10, 0.2, 0.04
    // the normal mode
    normLatMax = 0xb8, normLatAccMax = 0xbc, normLatAccGain = 0xc0, normYawGain = 0xc4, normYawMax = 0xc8,     // 32, 10, 5, 3, 3
    normYawAccMax = 0xcc, normYawAccGain = 0xd0, normLatPerSpeed = 0xd8, normYawPerSpeed = 0xdc,               // 0.2, 1, 0.2, 0.04
};
}

/* the parts, named after what they do (the original's functions in brackets) */
float nfs4AiSectionSpeed(const Nfs4AiWorld& w, int slice);                      // speed the AI expects on this part of the track
float nfs4AiSurfaceGrip(const Nfs4AiWorld& w, Nfs4Rec car);                     // grip of the surface under the car
void nfs4AiEngineRpmAndGear(const Nfs4AiWorld& w, Nfs4Rec car);                 // simulated rpm and gear
void nfs4AiApproachLateralTarget(const Nfs4AiWorld& w, Nfs4Rec car, float rate);   // lateral offset towards its target
void nfs4AiSetBacking(const Nfs4AiWorld& w, Nfs4Rec car, int mode, int ticks);  // 0 start backing (for ticks), 1 stop, 2 toggle
void nfs4AiBackingTimeout(const Nfs4AiWorld& w, Nfs4Rec car);                   // stops backing up when its time is over
void nfs4AiIntegrate(const Nfs4AiWorld& w, Nfs4Rec car);                        // accelerations into velocities

int nfs4AiSliceDelta(const Nfs4AiWorld& w, int a, int b);                     // a - b wrapped to half the road
float nfs4AiSliceDirectionDot(const Nfs4AiWorld& w, int a, int b);            // forward x, z of two slices
int nfs4AiLookaheadSlice(const Nfs4AiWorld& w, Nfs4Rec car, float k, int lo, int hi);   // round(track speed * k / 6) slices ahead
int nfs4AiRacingLineSlice(const Nfs4AiWorld& w, Nfs4Rec car);                 // the slice the car aims at
bool nfs4AiLaneBlocked(const Nfs4AiWorld& w, Nfs4Rec car);                    // the lane and both neighbours are off the road
/* the target point relative to the car; false: the original resets the car here (not ported) */
bool nfs4AiSteeringTarget(const Nfs4AiWorld& w, Nfs4Rec car, float out[3]);
float nfs4AiBrakeDecel(const Nfs4AiWorld& w, Nfs4Rec car, float speedError);   // deceleration when too fast
float nfs4AiAccelFromTable(const Nfs4AiWorld& w, Nfs4Rec car);               // acceleration by track speed (perf table) and race state
int nfs4AiDriverStyle(const Nfs4AiWorld& w, Nfs4Rec car);                    // the driver's style value
void nfs4AiLowSpeedYawDamping(const Nfs4AiWorld& w, Nfs4Rec car);            // less yaw rate when slow and sliding
void nfs4AiSlowMotion(const Nfs4AiWorld& w, Nfs4Rec car);                    // the slow mode
float nfs4AiLateralSpeedAhead(const Nfs4AiWorld& w, Nfs4Rec car);           // velocity along the road's right vector 2 slices ahead
void nfs4AiFastMotion(const Nfs4AiWorld& w, Nfs4Rec car);                    // the fast mode: forces along the road
void nfs4AiNormalMotion(const Nfs4AiWorld& w, Nfs4Rec car);                  // the normal mode: local forces and yaw
void nfs4AiSlipMotion(const Nfs4AiWorld& w, Nfs4Rec car);                    // the normal mode with slip angle forces
void nfs4AiAirborneDamping(Nfs4Rec car);                                      // lateral speed and yaw damped in the road frame
void nfs4AiRollOut(const Nfs4AiWorld& w, Nfs4Rec car);                       // a wrecked car rolls to a stop
/* picks the motion mode and integrates */
bool nfs4AiDispatchMotionMode(const Nfs4AiWorld& w, Nfs4Rec car);
/* the brain */
int nfs4HeadingDifference(int a, int b);                                       // a - b in 1/1024 turns, wrapped
float nfs4Distance(const float* a, const float* b);                            // |a - b|
bool nfs4AiHumanNear(const Nfs4AiWorld& w, Nfs4Rec car, Nfs4Rec human);       // within 150 m (shrunk by race options)
void nfs4AiMarkHumanNear(const Nfs4AiWorld& w, Nfs4Rec car);                  // car+0x69c bit 0: a human is near
bool nfs4AiHumanTask(const Nfs4AiWorld& w, Nfs4Rec car);                       // the human car's task : states 1 racing, 5 pulled over, 6 stopped (bust); false = 2..4
void nfs4AiTurnedAround(Nfs4Rec car, bool reverse);                            // clears car+0x5a9 bit 0x10 once turned 70..105 degrees
void nfs4AiPullOverStop(Nfs4Rec car);                                          // pulling over: desired speed 0
void nfs4AiClearLaneVotes(const Nfs4AiWorld& w);
void nfs4AiDropBlockedLaneVotes(const Nfs4AiWorld& w);
int nfs4TrackLaneAt(const Nfs4AiWorld& w, int slice, float lateral);          // lane 0..13 (6 / 7 next to the centre)
void nfs4AiLaneSpan(const Nfs4AiWorld& w, Nfs4Rec car);                        // lanes of centre, left and right edge
void nfs4AiLaneSideScore(const Nfs4AiWorld& w, Nfs4Rec car);                   // votes for the side of the road to keep
void nfs4AiScanCarsAround(const Nfs4AiWorld& w, Nfs4Rec car);                  // nearest car ahead / behind in the 3 lanes
void nfs4AiPrepareBrainScratch(const Nfs4AiWorld& w, Nfs4Rec car);
bool nfs4AiSlowAfterHit(const Nfs4AiWorld& w, Nfs4Rec car);                    // damaged: 10 % slower, true: the brain stops here
int nfs4AiPursuitEvent(const Nfs4AiWorld& w);                                  // pursuit only: random 0..3
bool nfs4AiStuckWatchdog(const Nfs4AiWorld& w, Nfs4Rec car);                   // false: car_user_reset would run (not ported)
void nfs4AiHumansAround(const Nfs4AiWorld& w, Nfs4Rec car);                   // humans near ahead / behind, passing level car+0x698
float nfs4AiPlannedSpeed(const Nfs4AiWorld& w, int slice);
float nfs4AiStyleSpeedFactor(const Nfs4AiWorld& w, Nfs4Rec car);
float nfs4AiCatchUpFactor(const Nfs4AiWorld& w, Nfs4Rec car);                  // rubber band against the leader
float nfs4AiTrackFactor(const Nfs4AiWorld& w);
float nfs4AiSurfaceSpeedFactor(const Nfs4AiWorld& w, Nfs4Rec car);
void nfs4AiDesiredSpeed(const Nfs4AiWorld& w, Nfs4Rec car);                    // car+0x804 and the speed factor car+0x81c
bool nfs4AiRaceOpening(const Nfs4AiWorld& w, Nfs4Rec car, int margin);         // still in the opening: 18 x place from the back + progress <= 65 / 260 / 520 slices (by laps) + margin
void nfs4AiStartPass(Nfs4Rec car, int tick);
void nfs4AiPassTimer(Nfs4Rec car, int tick);
bool nfs4AiPassing(const Nfs4AiWorld& w, Nfs4Rec car);                         // pass the car ahead, honk at humans (always true)
void nfs4AiFollowAhead(const Nfs4AiWorld& w, Nfs4Rec car);                    // slow down behind the car ahead
void nfs4AiNeighbourLaneVotes(const Nfs4AiWorld& w, Nfs4Rec car);              // lane votes against cars ahead / behind
void nfs4AiStartFollowCheck(const Nfs4AiWorld& w, Nfs4Rec car);                // car+0x5a9 bit 0x40
bool nfs4AiLanesHaveGap(const Nfs4AiWorld& w, int slice);                     // the slice's lane mask has a hole
bool nfs4AiTightSpotAhead(const Nfs4AiWorld& w, Nfs4Rec car);                  // fixed track sections
bool nfs4AiHardRoadAhead(const Nfs4AiWorld& w, Nfs4Rec car);                   // curve, narrowing or lane gap ahead
void nfs4AiSpeedLaneVotes(const Nfs4AiWorld& w, Nfs4Rec car);                  // lane votes by the speed of the cars ahead
void nfs4AiRacingLaneVotes(const Nfs4AiWorld& w, Nfs4Rec car);                 // vote for the racing lane 4 slices ahead
void nfs4AiBlockVotes(const Nfs4AiWorld& w, Nfs4Rec car);                      // block cars closing in from behind
void nfs4AiOffLineSlowdown(const Nfs4AiWorld& w, Nfs4Rec car);                 // slower when far off the racing line
void nfs4AiSlowCarAhead(const Nfs4AiWorld& w, Nfs4Rec car);                    // car+0x5ec: slice of a slow car just ahead
void nfs4AiRacingLineFree(const Nfs4AiWorld& w, Nfs4Rec car);                  // car+0x5a9 bit 0x80
int nfs4AiLaneOfPoint(const Nfs4AiWorld& w, const float* pos, int slice);
void nfs4AiHazardVotes(const Nfs4AiWorld& w, Nfs4Rec car);
void nfs4AiWreckVotes(const Nfs4AiWorld& w, Nfs4Rec car);
void nfs4AiPropVotes(const Nfs4AiWorld& w, Nfs4Rec car);
void nfs4AiCloseAheadVotes(const Nfs4AiWorld& w);
void nfs4AiBackOntoRoadVotes(const Nfs4AiWorld& w, Nfs4Rec car, int ahead);
void nfs4AiPickLane(const Nfs4AiWorld& w, Nfs4Rec car);                        // brain+0x68 from the summed votes
void nfs4AiLaneTarget(const Nfs4AiWorld& w, Nfs4Rec car);                      // lateral target car+0x808
void nfs4AiRoadEdgeVotes(const Nfs4AiWorld& w, Nfs4Rec car);
void nfs4AiClosingSpeedVotes(const Nfs4AiWorld& w, Nfs4Rec car);
void nfs4AiLaneContinuityVotes(const Nfs4AiWorld& w, Nfs4Rec car, int ahead);  // lanes that end before the lookahead slice
void nfs4AiCollectLaneVotes(const Nfs4AiWorld& w, Nfs4Rec car);                // all lane votes of a tick
bool nfs4AiBrainRate(const Nfs4AiWorld& w, Nfs4Rec car);                       // thinks every 4th tick unless car+0x5a8 bit 1
void nfs4AiHornQueue(const Nfs4AiWorld& w, Nfs4Rec car);                       // plays the due horn event: car+0x456
int nfs4AiBrainGate(const Nfs4AiWorld& w, Nfs4Rec car);                        // 1: think, 0: not, -1: traffic spawning (not ported)
bool nfs4AiCarWithin700(const Nfs4AiWorld& w, const float* position, uint32_t other);   // other within 700 m in x/z
uint32_t nfs4AiRacerWithin700(const Nfs4AiWorld& w, Nfs4Rec car);              // the first racer or human within 700 m, or 0
bool nfs4AiShouldPark(const Nfs4AiWorld& w, Nfs4Rec car);                      // traffic: no racer within 700 m any more
// traffic (the driver task and its parts)
uint32_t nfs4AiRandomScaled(const Nfs4AiWorld& w, uint32_t n);               // the game's generator: (middle 16 bits x n) >> 16
uint32_t nfs4AiRacerNearSlice(const Nfs4AiWorld& w, int slice);                // a racer or human within 48 slices, or 0
bool nfs4AiLaneGapNear(const Nfs4AiWorld& w, int slice);                       // a lane gap within 2 slices
uint32_t nfs4AiLeastWatched(const Nfs4AiWorld& w);                             // the watched car with the fewest traffic cars
void nfs4AiTrafficSpawnSlice(const Nfs4AiWorld& w, Nfs4Rec car);               // 151 (+20 per try) slices from the watched car
void nfs4AiTrafficSetUp(const Nfs4AiWorld& w, Nfs4Rec car);                    // repair, lane, speed, place
void nfs4AiPlaceMoving(const Nfs4AiWorld& w, Nfs4Rec car);                     // place on car+0xf8 at car+0x808, speed along the road
void nfs4AiTrafficSpawn(const Nfs4AiWorld& w, Nfs4Rec car);                    // direction, watched car, slice, set up
bool nfs4AiTrafficMayReturn(const Nfs4AiWorld& w, Nfs4Rec car);                // parked time over and room for one more
void nfs4AiPark(const Nfs4AiWorld& w, Nfs4Rec car);
void nfs4AiPoliceCruiseSpeed(const Nfs4AiWorld& w, Nfs4Rec car, float factor, float add);   // section speed x factor + add, capped
void nfs4AiPoliceSpawn(const Nfs4AiWorld& w, Nfs4Rec car);                     // at its spawn point
void nfs4AiUnpark(const Nfs4AiWorld& w, Nfs4Rec car);
// the police task (state car+0x6bc, previous car+0x6c0; spot index car+0x6c8 into the police spots)
bool nfs4AiPoliceFirstCall(const Nfs4AiWorld& w, Nfs4Rec car);                 // its spawn point's byte +1 set once
void nfs4AiPoliceRacerNear(const Nfs4AiWorld& w, Nfs4Rec car);                 // car+0x6c5 bit 2: a racer within 65 slices
void nfs4AiPoliceSpotClear(const Nfs4AiWorld& w, Nfs4Rec car);
void nfs4AiPoliceStandDown(const Nfs4AiWorld& w, Nfs4Rec car);                 // flags, siren off, spot cleared
void nfs4AiPoliceSpotCheck(const Nfs4AiWorld& w, Nfs4Rec car);                 // spot too far: clear; racers just past it: radio 0x11
void nfs4AiPoliceTurn(Nfs4Rec car);                                             // direction flipped, car+0x5a9 bit 0x10
void nfs4AiPoliceEnterTurn(Nfs4Rec car);                                        // state 3, the current one remembered
bool nfs4AiPoliceHeadsAway(const Nfs4AiWorld& w, Nfs4Rec car, int slice);       // slice behind in its direction
void nfs4AiPoliceTurnHome(const Nfs4AiWorld& w, Nfs4Rec car, bool now);        // toward its spawn point if it can turn here
void nfs4AiPoliceCentreVotes(const Nfs4AiWorld& w, Nfs4Rec car);               // +100 to the side votes of its lane
bool nfs4AiSliceBetween(const Nfs4AiWorld& w, int slice, int from, int count);
bool nfs4AiPoliceInZone(const Nfs4AiWorld& w, Nfs4Rec car);                     // within its spawn point's range
void nfs4AiPoliceMarkZone(const Nfs4AiWorld& w, Nfs4Rec car);                   // car+0x5a9 bit 8 in its zone
bool nfs4AiPoliceHomeReached(const Nfs4AiWorld& w, Nfs4Rec car);               // spawn point kind 0 and in its zone
bool nfs4AiSliceCanTurn(const Nfs4AiWorld& w, int slice);                      // no lane gap near and no flag
// the pursuit: car+0x5b0 the chased racer, car+0x5b4 its pursuit record (+0x18 best, +0x24, +0x28, +0x2c top excess speed,
// +0x30, +0x38 tick, +0x3c chasers, +0x40 their list of 8); the police's car+0x6d0 its temper 0..8
bool nfs4AiPursuable(const Nfs4AiWorld& w, Nfs4Rec racer);                     // racing, record, past its tick, and wanted
void nfs4AiPoliceCalmer(Nfs4Rec car);                                           // car+0x6d0 - 1 down to 0
void nfs4AiPoliceAngrier(Nfs4Rec car);                                          // car+0x6d0 + 1 up to 8
void nfs4AiNoteExcessSpeed(const Nfs4AiWorld& w, Nfs4Rec racer);               // record +0x2c: the highest speed over the section's
void nfs4AiPoliceLeaveChase(const Nfs4AiWorld& w, Nfs4Rec car);                // off the chasers' list
void nfs4AiPoliceRelease(const Nfs4AiWorld& w, Nfs4Rec car);                   // the last chaser closes the record; stand down
void nfs4AiPoliceGiveUp(const Nfs4AiWorld& w, Nfs4Rec car);                    // radio 7, release, temper + 1
void nfs4AiClearContact(Nfs4Rec car);                                           // car+0x930 / 0x934
int nfs4AiPoliceTargetScore(const Nfs4AiWorld& w, Nfs4Rec police, Nfs4Rec racer);   // police may be the null record
void nfs4AiPoliceStartChase(const Nfs4AiWorld& w, int kind, Nfs4Rec police, Nfs4Rec racer, float speed);
bool nfs4AiPoliceFindTarget(const Nfs4AiWorld& w, Nfs4Rec police);           // the best seen racer in range: chase it
bool nfs4AiPoliceAheadOfTarget(const Nfs4AiWorld& w, Nfs4Rec police);        // 1..103 slices past the target's 10-unit look-ahead point
bool nfs4AiPoliceNarrowAhead(const Nfs4AiWorld& w, Nfs4Rec police);          // the same at 30 units, on a road of at most 3 lanes
bool nfs4AiPoliceLaneOffRoad(const Nfs4AiWorld& w, Nfs4Rec police);          // lane car+0x5c4 (spawn kind 5: also 0x5c8/0x5cc) off or on the road edge
void nfs4AiPoliceRadioStatus(const Nfs4AiWorld& w, Nfs4Rec police);         // radio 0x0e/0x0f about the target, 0 about itself, else clear the bits
void nfs4AiPoliceLongChaseRadio(const Nfs4AiWorld& w, Nfs4Rec police);       // radio 0x18 when the chase runs long
void nfs4AiPoliceTargetGeometry(const Nfs4AiWorld& w, Nfs4Rec police);       // the target's side, direction, distance, lane into ..
void nfs4AiPoliceChaseLaneVotes(const Nfs4AiWorld& w, Nfs4Rec police);      // lane votes from the target geometry
void nfs4AiPursuitCaughtUp(const Nfs4AiWorld& w, Nfs4Rec racer);             // a chaser within 13 slices: pursuit record state 2
uint32_t nfs4AiSliceLaneFlag(const Nfs4AiWorld& w, int slice, int lane);      // the slice's lane mask (+0x4c) bit of a lane
void nfs4AiPoliceTakeSpot(const Nfs4AiWorld& w, Nfs4Rec police);           // a free spot: set it up here, siren sound, radio 0x10; car+0x6c5 bit 8
void nfs4AiPoliceTurnToTarget(const Nfs4AiWorld& w, Nfs4Rec police);         // turn when the target drives the other way and has passed
bool nfs4AiCarEventPop(const Nfs4AiWorld& w, Nfs4Rec car, uint32_t& kind, uint32_t& other);   // first node of car+0x680 to the free list
void nfs4AiPoliceBackupUpdate(const Nfs4AiWorld& w, Nfs4Rec police, int keepOwn);   // a police car following another one
bool nfs4AiPoliceDropChase(const Nfs4AiWorld& w, Nfs4Rec police);           // too far behind, or the rearmost of many chasers with another target near
void nfs4AiPoliceChaseSpeed(const Nfs4AiWorld& w, Nfs4Rec police, int close);   // desired speed car+0x804 behind / beside the target
void nfs4AiPoliceChaseSpeedHard(const Nfs4AiWorld& w, Nfs4Rec police);     // within 13 slices (or caught) close, else flat out
void nfs4AiPoliceChaseSpeedCalm(const Nfs4AiWorld& w, Nfs4Rec police);     // within 13 slices, else flat out
bool nfs4AiPoliceBustCheck(const Nfs4AiWorld& w, Nfs4Rec police);            // the target is busted (stopped, car+0x688 == 6)
bool nfs4AiPoliceRoadblockInPlace(const Nfs4AiWorld& w, Nfs4Rec police);   // its roadblock slice into the spawn point; in the zone and across the road
void nfs4AiPoliceBusted(const Nfs4AiWorld& w, Nfs4Rec police);             // the bust is done: counts, ticket radio, the pursuit ends
void nfs4AiPoliceContact(const Nfs4AiWorld& w, Nfs4Rec police, Nfs4Rec racer);   // speech, then pair them by car+0xa14
void nfs4AiPoliceStartBust(const Nfs4AiWorld& w, Nfs4Rec police);          // the nearest chaser becomes the officer rec+0x64, radio 9 / 0xa, contact
void nfs4AiPoliceReset(const Nfs4AiWorld& w, Nfs4Rec police);              // first call after a (re)spawn: the state for its spawn kind
bool nfs4AiPoliceTask(const Nfs4AiWorld& w, Nfs4Rec police);               // the police brain, states car+0x6bc 0..11; false: not ported
// the police dispatcher (the radio 's orders)
void nfs4AiHeliOrder(const Nfs4AiWorld& w, int heli, int kind, uint32_t target, int slice, int range, int oncoming);
void nfs4AiPoliceOrder(const Nfs4AiWorld& w, Nfs4Rec police, int kind, uint32_t a8, uint32_t ac, uint32_t a10, int slice, int range, int oncoming);   // spawn point
void nfs4AiPoliceOrderRestart(Nfs4Rec police, const Nfs4AiWorld& w);         // spawn point +1 = 0
void nfs4AiPursuitStartFirst(const Nfs4AiWorld& w);                          // the first racer's pursuit, heli on it
void nfs4AiPoliceOrderHome(const Nfs4AiWorld& w, Nfs4Rec police);           // its home point n as the order
void nfs4AiRoadblockTimers(const Nfs4AiWorld& w, Nfs4Rec block);          // 3 x (+0x30 = tick + 0x140 + 64 * random 30), state 2
void nfs4AiHeliRetarget(const Nfs4AiWorld& w, Nfs4Rec heli);               // the best pursuit for the heli
void nfs4AiHeliKeepOn(const Nfs4AiWorld& w, Nfs4Rec racer);                 // helis waiting (heli+0x288 3) on its pursuit: kind 5 again
void nfs4AiHeliChase(const Nfs4AiWorld& w, Nfs4Rec pursuit);               // the heli onto this pursuit unless it chases one
void nfs4AiPursuitEnded(const Nfs4AiWorld& w, Nfs4Rec racer);               // its police home, escorts restart, roadblocks reset, helis retarget
void nfs4AiPoliceHomeIfKind3(const Nfs4AiWorld& w, Nfs4Rec police);
/* the race start of the police (the game's race set-up calls them in this order): clears the police data (scratch 0x14,
   spawn points, home points, radioed bits, pursuits; layout from policeData: +0 points, +0xa0 homes, +0x140 radioed, +0x160 16
   pursuits of 0x68, +0x7e0 the 25 mph speed), gives every racer its pursuit and every police car its point; links the
   32 car event nodes into the free list; the radio event bits, clears the roadblocks, places the police (home)
   and sends the helis to slice 50 */
/* the per slice dword (sliceInfo): +0 u16 a section value (the table's +4/+6, +8/+a or +c/+e for odd / even slices
   by the slice's class), +1 bit 2 a turning place (slice byte +0x50 or +0x51 == 2, runs of 20 slices or more), +2 class (0 in a
   section, else by the gap's length: 1..5, or 1 / 6..9 when wideClasses), +3 the section (1 based). sections: the track's table
   of 16 byte entries (s16 start, s16 end, 6 u16 values) from nfs4.exe; wideClasses: (0 for track ids 10..12, 14..16, 18) */
void nfs4AiBuildSliceInfo(const uint8_t* sections, int sectionCount, bool wideClasses, const uint8_t* slices, int sliceCount, uint32_t* info);
void nfs4AiPoliceSetUp(const Nfs4AiWorld& w);
void nfs4AiCarEventInit(const Nfs4AiWorld& w);                               // the car event nodes (second half)
void nfs4AiDispatchInit(const Nfs4AiWorld& w);
void nfs4AiPolicePlace(const Nfs4AiWorld& w, Nfs4Rec police);              // the start order spread over the track, kept as home point
uint32_t nfs4AiRoadblockSlot(const Nfs4AiWorld& w);                        // a free roadblock record of 4 (0x210 each), else a finished one
uint32_t nfs4AiDispatchPickPolice(const Nfs4AiWorld& w, Nfs4Rec pursuit, uint32_t place);   // the best free police car for a job
void nfs4AiDispatchIntercept(const Nfs4AiWorld& w, Nfs4Rec police, Nfs4Rec pursuit);       // kind 3 halfway to the target
bool nfs4AiDispatchRoadblockHere(const Nfs4AiWorld& w, Nfs4Rec police);   // a roadblock at its slice (kind 4, range 9), else home
bool nfs4AiDispatchRoadblockAhead(const Nfs4AiWorld& w, Nfs4Rec police);  // by chance a roadblock 3 slices ahead with a second car
// the radio / dispatcher: event (0..0x1d) from car to "about"; 0 when already reported (bit in about+0x5ac), else 1.
// Speech (414xxx / 415xxx) goes through hostCall.
uint32_t nfs4AiPoliceRadio(const Nfs4AiWorld& w, Nfs4Rec car, int event, Nfs4Rec about);
int nfs4AiSpawnReady(const Nfs4AiWorld& w, Nfs4Rec car);                       // 1 / 0
float nfs4AiTrafficSpeed(const Nfs4AiWorld& w, Nfs4Rec car);                   // 40 mph at night without lights, else 85 mph
void nfs4AiTrafficCruiseSpeed(const Nfs4AiWorld& w, Nfs4Rec car);              // desired speed: section speed + 1, capped by kind and traffic speed
void nfs4AiTrafficFollow(const Nfs4AiWorld& w, Nfs4Rec car);                   // keep behind the car ahead in the lane
void nfs4AiTrafficYieldToHumans(const Nfs4AiWorld& w, Nfs4Rec car);            // slow for a human close ahead
void nfs4AiTrafficPass(const Nfs4AiWorld& w, Nfs4Rec car);                   // oncoming traffic: passing mode and honk at a racer closing fast
void nfs4AiTrafficPassStart(const Nfs4AiWorld& w, Nfs4Rec car);              // pass flag 8, timer car+0x5d0 = tick + 64, pass state car+0x5f4 0 -> 1 -> 2 -> 0
void nfs4AiTrafficPassTimer(const Nfs4AiWorld& w, Nfs4Rec car);              // when the timer ran out: flag 8 off, pass state back one step
void nfs4AiTrafficScaleVotes(const Nfs4AiWorld& w);                            // brain+0x74 x 10
void nfs4AiTrafficSpeedVotes(const Nfs4AiWorld& w, Nfs4Rec car);
void nfs4AiTrafficGapVotes(const Nfs4AiWorld& w, Nfs4Rec car);
void nfs4AiTrafficPullOverSpeed(const Nfs4AiWorld& w, Nfs4Rec car);            // 30 mph
void nfs4AiTrafficPullOverVotes(const Nfs4AiWorld& w, Nfs4Rec car);            // votes for the outer lanes
int nfs4AiTrafficStoppedCount(const Nfs4AiWorld& w);                           // traffic standing at the edge
bool nfs4AiSirenNear(const Nfs4AiWorld& w, Nfs4Rec car, int extra);            // a human with siren within 22 + extra + 2 x stopped slices
bool nfs4AiTrafficWrecked(const Nfs4AiWorld& w, Nfs4Rec car);                  // damage above 0.4 / 0.5
bool nfs4AiAtRoadEdge(const Nfs4AiWorld& w, Nfs4Rec car);                      // within 2 m of the road's edge
void nfs4AiResetDrivetrain(Nfs4Rec car);
void nfs4AiRestartStopped(const Nfs4AiWorld& w, Nfs4Rec car);
bool nfs4AiTrafficTask(const Nfs4AiWorld& w, Nfs4Rec car);                     // false: a part that is not ported
void nfs4AiFinishedSpeed(const Nfs4AiWorld& w, Nfs4Rec car);                   // a finished car: 11 m/s to 20 slices past the line, then 0
void nfs4AiHornInitSlot(const Nfs4AiWorld& w, Nfs4Rec car);                    // the car's horn record: empty list, let-pass limit / timer by aggression
void nfs4AiHonk(const Nfs4AiWorld& w, Nfs4Rec car, const char* pattern);        // queue a honk sequence unless one is pending
void nfs4AiLetHumanPass(const Nfs4AiWorld& w, Nfs4Rec car, Nfs4Rec human);     // after enough honks by the human behind: no passing for a while
bool nfs4AiRacerTask(const Nfs4AiWorld& w, Nfs4Rec car);                       // the racer's brain, states 0, 1, 4; false: not ported
bool nfs4AiHeadingError(const Nfs4AiWorld& w, Nfs4Rec car);                   // heading, target direction, their difference

/* one motion step of a computer driven car; false: a part not ported yet would run (the caller lets the original run) */
bool nfs4AiStep(const Nfs4AiWorld& w, Nfs4Rec car);

}
