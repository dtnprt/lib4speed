/* lib4speed physics: the computer driver of the racing opponents, ported from the original.
 * The opponents do not run the player's force step: their category bit 0x02 sends the physics dispatcher to an AI dynamics step that
 * follows a target point on the virtual road with a desired speed. Position, ground contact, walls and car against car stay the shared
 * car tasks (Nfs3Vehicle). The port works on the original's car record layout (AiCar), so it is checked against the original byte for byte
 * (orig/compare_ai.cpp); the names of the fields say what they mean. */
#pragma once
#include <cstdint>
#include <cstring>
#include <array>
#include <functional>
#include <vector>

namespace lib4speed::physics {

/* the race settings and shared state the AI reads */
struct AiRace
{
    int tick = 0;                 // the game's tick counter (64 Hz)
    bool started = true;          // false during the count down: the cars stand
    int gameMode = 0;
    int skill = 0;                // opponents: 0 Normal, 1 Aggressive
    bool catchUp = false;         // opponents catch up when far from the player
    bool reducedLowSpeedAccel = false;   // a race option: less acceleration below 45 m/s
    bool network = false;
    bool demo = false;            // the E3 demo build
    int localPlayer = 0;          // slot of the local player car
    int humanCount = 1;
    std::function<uint8_t*(int)> carBySlot;   // the car record of a slot
    uint32_t* randomState = nullptr;      // the game's small random generator: state, last product, multiplier
    uint32_t* randomLast = nullptr;
    uint32_t randomMultiplier = 1233;
    int playerCount = 1;          // human players at this computer (split screen)
    int mode470 = 0;              // a race setting of the game modes 1 and 2 (makes the opponents faster)
    uint8_t raceOptionFlags = 0;  // bit 0x20: the opponents drive the planned speed exactly
    std::vector<uint8_t*> humans, opponents;   // the race's human and computer racers
    std::vector<uint8_t*> chasers;             // cars that chase another (their car+0x624); empty in a plain race
    std::vector<uint8_t*> police;              // the police cars (entries may be null)
    bool raceOptionB = false;     // a race option: opponents a little slower, police reach halved (meaning not known yet)
    int32_t* restartCounts = nullptr;          // per slot, stride 5: [0] how often the brain restarted the car (at most 5), [1] hits before
                                               // revenge, [2] its length (ticks), [3] a style value; [-1] a factor 0.94 (written only); may be null
    std::vector<uint8_t*> cars;   // all cars in the order of the original's car list (the player first)
    uint8_t* scratch = nullptr;   // the brain's work area of one car's tick (the original's globals, 0xf0 bytes)
    uint8_t* hazards = nullptr;   // 8 road hazards of 0x50 bytes (+0 active, +0x34 slice, +0x38 lane); may be null
    uint8_t* hornTable = nullptr; // 4 sound slots of 0x38 bytes (car, ..., horn requests at +0x20..+0x2c); may be null
    uint8_t* leader = nullptr;    // the human racer furthest ahead (set by updateLeader)
    int leaderPhase = 0;          // 0 no opponent ahead of him, 1 some, 2 all
    std::vector<uint8_t*> racers; // the cars that are ranked (racers, no traffic)
    std::vector<uint8_t*> bySlice, byProgress;   // all cars, kept sorted from tick to tick (sortCars); filled in car order at the start
    int laps = 0;                 // laps of the race
    int arrestsToWin = -1;        // a human police car wins with this many arrests (car+0x2cc)
    const uint16_t* retired = nullptr;   // per slot: a split screen player who left the race (not ranked); may be null
    uint32_t* crtSeed = nullptr;  // the C library's rand() state; null: rand() gives 0
    std::vector<uint8_t*> traffic;     // the traffic cars (category 0x10)
    int32_t* hiddenCount = nullptr;    // cars hidden at the moment (traffic waiting to come back); may be null
    bool noOncoming = false;           // a track setting: traffic only in the race direction
};

/* per track tuning of the opponents (set at the race start from the game mode and the race options) */
struct AiTrackTuning
{
    int maxTraffic = 0;               // traffic cars on the road at the same time at most
    int hideTicks = 0;                // a hidden traffic car waits up to this many brain ticks before it comes back
    int c = 0;                        // the start grid uses the right-hand lanes only
    int d = 0;                        // the side rule
    float normal = 0, aggressive = 0, minSpeed = 0;   // speed scale for Normal / Aggressive opponents, a speed
};
struct AiTuningOptions
{
    int gameMode = 0, mode470 = 0;
    bool option4c8 = false, option4cc = false, option4c4 = false, reverse = false, option4fc8 = false, demo = false;
};
std::array<AiTrackTuning, 9> buildAiTrackTuning(const AiTuningOptions& o);

/* the fixed tuning of the AI dynamics (set once by the original at start up) */
struct AiTuning
{
    float slideStart = 7;         // lateral speed above which the car slides
    float latMax = 32, latAccMax = 40, latAccGain = 6, yawAccMax = 1;
    float yawGain = 3, yawMax = 3, yawAccGain = 10, latPerSpeed = 0.200000003f, yawPerSpeed = 0.0399999991f;
    // the slow mode (manoeuvring, backing up)
    float slowLatMax = 16, slowLatAccMax = 38, slowLatAccGain = 3, slowYawGain = 2.5f, slowYawMax = 1.60000002f;
    float slowYawAccMax = 0.800000012f, slowYawAccGain = 10, slowLatPerSpeed = 0.00999999978f, slowYawPerSpeed = 0.0199999996f;
    // the fast mode (on the racing line above 13.4 m/s)
    float fastLatGain = 5, fastLatMax = 32, fastLatAccMax = 38, fastLatAccGain = 4, fastYawGain = 2.5f, fastYawMax = 0.800000012f;
    float fastYawAccMax = 0.800000012f, fastYawAccGain = 5, fastLowSpeed = 22.3514996f, fastLatPerSpeed = 0.128999993f, fastYawPerSpeed = 0.0120000001f;
};
inline const AiTuning kAiTuning{};

/* the virtual road the AI reads: one 36 byte record per slice (centre x, y, z in 16.16; forward direction bytes at +0x14 / +0x16 in 1/128;
 * byte +0x13: the lanes on the left (high nibble) and on the right (low nibble) of the road centre) */
struct AiRoad
{
    const uint8_t* slices = nullptr;
    int count = 0;
    int trackId = 0;          // the track number (two Hometown special cases)
    bool reverse = false;     // the race runs the track backwards
    const uint8_t* slice(int i) const { return slices + 36 * i; }
    int32_t centre(int i, int axis) const { int32_t v; std::memcpy(&v, slice(i) + 4 * axis, 4); return v; }
    int lanesLeft(int i) const { return slice(i)[0x13] >> 4; }
    int lanesRight(int i) const { return slice(i)[0x13] & 15; }
    std::function<uint8_t*(uint32_t)> record;        // the car record a reference (car+0x624) points to
    std::function<uint32_t(const uint8_t*)> address; // the reverse: the reference to a record
    std::function<void(uint8_t*)> resetCar;          // puts a stuck car back on the road (the shared reset of the car tasks)
    std::function<void(uint8_t*)> tumble;            // the shared force step of a tipped / airborne car
    std::function<void(uint8_t*)> unported;          // the rare modes not ported yet (on rails, copying a car, finished); may be empty
    std::function<void(uint8_t*, uint8_t*)> unportedPoliceHit;   // a police car hit a racer (not ported); may be empty
    std::function<void(uint8_t*)> unportedBrain;
    /* puts a car onto the road: slice, offset (16.16 fixed point: across, up, along in the slice's frame), facing backwards */
    std::function<void(uint8_t*, int slice, const int32_t* offset, bool backwards)> placeCar;
    std::function<bool(uint8_t*)> unportedPoliceSpawn;   // a hidden police car may come back (not ported); may be empty
    std::function<void(uint8_t*)> unportedPoliceUnhide;  // a police car comes back (not ported); may be empty     // the brain's state 3 (set only by the player's own state task; not ported); may be empty
    std::function<bool(uint8_t*)> unportedGate;      // the brain's gate for traffic and police cars and for hidden cars (not ported); may be empty
    std::vector<uint8_t> speeds;  // the track's speeds file (speedsF.bin / speedsR.bin): planned speed (m/s) per two slices; empty: 64 everywhere
    float maxPlannedSpeed = 0;    // the largest of them
    std::array<AiTrackTuning, 9> tuning{};
    AiRace race;
};

/* record layouts of another game: the AI code is written with NFS3 offsets; a table maps each NFS3 offset to the other game's
   (NFS4). Null (the default): NFS3, the offsets are used as they are. Arrays keep their element order. */
struct AiLayout
{
    const uint16_t* car = nullptr;      // car record, 0x1000 entries
    const uint16_t* perf = nullptr;     // performance block (car+0x528 in NFS3)
    const uint16_t* driver = nullptr;   // driver block (car+0x220 in NFS3)
};
extern const AiLayout* g_aiLayout;
enum class AiRecord : uint8_t { Car, Perf, Driver };

/* the car record of the original (0x9ac bytes), seen by the AI */
struct AiCar
{
    uint8_t* r;
    AiRecord kind = AiRecord::Car;
    uint32_t at(uint32_t o) const
    {
        if (!g_aiLayout) return o;
        const uint16_t* t = kind == AiRecord::Car ? g_aiLayout->car : kind == AiRecord::Perf ? g_aiLayout->perf : g_aiLayout->driver;
        return t && o < 0x1000 ? t[o] : o;
    }
    float& f(uint32_t o) const { return *reinterpret_cast<float*>(r + at(o)); }
    int32_t& i(uint32_t o) const { return *reinterpret_cast<int32_t*>(r + at(o)); }
    uint8_t& b(uint32_t o) const { return r[at(o)]; }
    uint16_t& w(uint32_t o) const { return *reinterpret_cast<uint16_t*>(r + at(o)); }
    float* v(uint32_t o) const { return reinterpret_cast<float*>(r + at(o)); }

    int32_t& slice() const { return i(0x1c); }               // the road slice the car is on
    float* position() const { return v(0x98); }
    float* velocity() const { return v(0xa4); }
    float* axes() const { return v(0xc0); }                  // body axes, rows right, up, forward
    float* angularVelocity() const { return v(0xe4); }
    float* roadBasis() const { return v(0x124); }            // the basis of the road polygon under the car
    float* accel() const { return v(0x2e8); }                // world acceleration of this step
    float* angularAccel() const { return v(0x2f4); }         // local angular acceleration
    float* force() const { return v(0x4e0); }                // local acceleration the AI asks for
    uint8_t& aiFlags() const { return b(0x621); }             // 0x10 drives against the race direction, 0x08 / 0x20 / 0x80 target modes
    int32_t& lane() const { return i(0x638); }               // the lane the car keeps (0..13, 6 / 7 next to the centre)
    float& lateralTarget() const { return f(0x7b4); }        // where the lateral offset goes
    float& trackSpeed() const { return f(0x7c4); }           // |speed along the road|
    float& lateralOffset() const { return f(0x7c8); }        // offset of the target point from the road centre (m, along the road basis right row)
    int32_t& backing() const { return i(0x7d4); }            // 1: the car backs up (looks behind)
    uint32_t& followed() const { return *reinterpret_cast<uint32_t*>(r + at(0x624)); }   // the car this one follows or blocks (0: none)
    float& desiredSpeed() const { return f(0x7b0); }
    float& lateralPosition() const { return f(0x7b8); }      // the car's own offset from the road centre
    int32_t& headingFixed() const { return i(0x210); }       // heading in 1/1024 turns
    int32_t& stuckTicks() const { return i(0x7d8); }         // ticks off its lanes and slow
    int32_t& backingCount() const { return i(0x658); }       // how often the car backed up since it last drove
    uint32_t& category() const { return *reinterpret_cast<uint32_t*>(r + at(0x200)); }   // 0x01 racer, 0x02 AI dynamics, 0x08 opponent, 0x10 traffic, 0x20 police
    int32_t& progress() const { return i(8); }               // slices driven (lap * slices + slice)
    int32_t& slot() const { return i(0x1f0); }
    float& planarSpeed() const { return f(0xb8); }
    float* localVelocity() const { return v(0x4ec); }        // x lateral, y up, z forward
    float* localAngular() const { return v(0x4f8); }
    uint8_t& brakeState() const { return b(0x509); }         // 0xff while braking to a standstill
    int32_t& surfaceType() const { return i(0x18c); }
    int32_t& weather() const { return i(0x160); }
    float* slide() const { return v(0x5c0); }                // two slide values for the skid marks / sound
};

/* the per step values the AI functions share (the original keeps them in globals) */
/* the AI's working values of one car's tick (globals in the original; every tick sets them all again) */
struct AiStep
{
    float dt = 0.03125f;        // 1/32 s
    int substeps = 1;           // velocity damping is applied this many times
    float damping = 0;          // velocity factor of a damped step, 0: none
    float gravity[3] = {0, 0, 0};   // gravity in the road basis
    float heading = 0;          // the car's heading (turns, 0..1]
    float targetHeading = 0;    // the direction to the target point (turns, [0, 1))
    float headingError = 0;     // heading - target, folded to [-0.5, 0.5]
    bool hasTarget = true;      // false right after a reset (the original steers at an undefined point then)
};

int sliceDelta(const AiRoad& road, int a, int b);                       // a - b wrapped to half the road length
int sliceAhead(const AiRoad& road, const AiCar& car, int n);             // n slices ahead in the car's direction
int lookaheadSlice(const AiRoad& road, const AiCar& car, float k, int lo, int hi);   // round(track speed * k / 6) slices ahead, within [lo, hi]
float sliceDirectionDot(const AiRoad& road, int a, int b);               // dot of the two slices' forward directions (x, z)
bool laneBlocked(const AiRoad& road, const AiCar& car);                  // the lane and both neighbours are outside the slice's lanes
int racingLineSlice(const AiRoad& road, const AiCar& car);               // the slice the car aims at: ahead while the road runs straight on
void targetOnRacingLine(const AiRoad& road, const AiCar& car, float out[3]);   // target point relative to the car
void targetSliceCentre(const AiRoad& road, const AiCar& car, float out[3]);
void targetFollowedCar(const AiRoad& road, const AiCar& car, float out[3]);      // straight at the followed car, take over its lateral position
void targetAheadOfFollowedCar(const AiRoad& road, const AiCar& car, float out[3]);   // at where the followed car is in 0.4 s
void targetSliceCentreSetSpeed(const AiRoad& road, const AiCar& car, float out[3]);  // at the slice centre, desired speed = distance * 32
bool steeringTarget(const AiRoad& road, const AiCar& car, float out[3]);  // picks the target (modes, lanes, stuck reset); false: the car was put back, no target
void headingError(const AiRoad& road, const AiCar& car, AiStep& step);    // heading, target direction and their difference (turns)
int driverStyle(const AiRoad& road, const AiCar& car);                   // 0 calm .. 2 wild (from the driver's record)
float brakeDecel(const AiRoad& road, const AiCar& car, float speedError);   // deceleration when the car is too fast
float accelFromTable(const AiRoad& road, const AiCar& car);              // acceleration by track speed (the car's table), race options, catch up
void motionResponse(const AiRoad& road, const AiCar& car, AiStep& step);  // the normal mode: local forces and yaw towards the target
void slowMotion(const AiRoad& road, const AiCar& car, AiStep& step);   // the slow mode (below 13.4 m/s, backing up)
float lateralSpeedAhead(const AiRoad& road, const AiCar& car);           // velocity along the road's side vector two slices ahead
void fastMotion(const AiRoad& road, const AiCar& car, AiStep& step);      // the fast mode: forces along the road (step.gravity), yaw towards the target
void approachLateralTarget(const AiCar& car, float rate);              // the lateral offset moves towards its target by at most `rate`
void integrateVelocity(const AiCar& car, const AiStep& step);           // accelerations of the step into the velocities
float sectionSpeed(const AiRoad& road, int slice);                     // the speed the AI expects in this part of the track
void engineRpmAndGear(const AiRoad& road, const AiCar& car, const AiStep& step);   // simulated rpm and gear (for the sound and the dashboard)
void setBacking(const AiRoad& road, const AiCar& car, int mode, int ticks);  // 0 start backing up (for `ticks`), 1 stop, 2 toggle
void backingTimeout(const AiRoad& road, const AiCar& car);               // stops backing up when its time is over
void dispatchMotionMode(const AiRoad& road, const AiCar& car, AiStep& step);   // picks the motion mode and integrates
void aiStep(const AiRoad& road, const AiCar& car, AiStep& step);          // one tick of a computer driven car (instead of the force step)

/* the brain: the planned speed */
float plannedSpeedAt(const AiRoad& road, int slice);                    // from the speeds file
float maxPlannedSpeed(const AiRoad& road);
float trackSpeedScale(const AiRoad& road);                              // the track's scale for the opponents' skill
float styleSpeedFactor(const AiRoad& road, const AiCar& car);           // the driver's pace
float positionSpeedFactor(const AiRoad& road, const AiCar& car);        // slower when far ahead of the leading human, faster when far behind
float catchUpFactor(const AiRoad& road, const AiCar& car);              // the catch up option (not ported yet: 1 when off)
void desiredSpeed(const AiRoad& road, const AiCar& car);               // car+0x7b0 and the grip factor 0x7bc
void updateLeader(AiRace& race, const AiCar& human);                    // the leading human and how many opponents are ahead of him

/* the brain: lanes and the cars around */
int sideRule(const AiRoad& road);                                      // which side the opponents keep to (-1 / 1) of the track tuning
int racingLaneAt(const AiRoad& road, int slice);                        // the planned lane per slice from the speeds file (7 without)
void laneSpan(const AiRoad& road, const AiCar& car);                    // the car's lane and the lanes its box covers (0x638 / 0x63c / 0x640)
void laneSideScore(const AiRoad& road, const AiCar& car);               // votes for the lane left / own / right by the side rule
void scanCarsAround(const AiRoad& road, const AiCar& car);              // the nearest car ahead and behind in the lanes left / own / right
void prepareBrainScratch(const AiRoad& road, const AiCar& car);         // clears the work area, then the three above
void passTimer(const AiRoad& road, const AiCar& car);                   // ends the passing manoeuvre after its time
void startPass(const AiRoad& road, const AiCar& car);                   // starts one (alternating the side)
bool farAheadOfPlayer(const AiRoad& road, const AiCar& car, int margin); // the rank and progress test
void honk(const AiRoad& road, const AiCar& car, int a, int length, int pitch);
void blockedAhead(const AiRoad& road, const AiCar& car);                // too fast behind a car in its lane: pass it, honk at a human
void followSpeedAhead(const AiRoad& road, const AiCar& car);            // no faster than the car right ahead in the own lane
void laneSpeedScore(const AiRoad& road, const AiCar& car);              // votes against lanes with slower cars
void watchFollowed(const AiRoad& road, const AiCar& car);               // wild drivers: notes when the car they chase is close ahead
void laneTrafficScore(const AiRoad& road, const AiCar& car);            // free lanes up, lanes with a car close ahead down
void racingLineScore(const AiRoad& road, const AiCar& car);             // towards the planned lane of the speeds file
void humanBehindScore(const AiRoad& road, const AiCar& car);            // wild drivers: block a human close behind
void keepLaneBonus(const AiRoad& road);                                 // lanes that already have a score get a bonus
int laneBit(int lane);                                                  // the lane's bit in a slice's mask of open lanes
bool laneOpen(const AiRoad& road, int slice, int bit);
void backOntoRoad(const AiRoad& road, const AiCar& car, int ahead);     // the car's lane leaves the road at the look ahead slice
void lanesClosingAhead(const AiRoad& road, const AiCar& car, int ahead); // lanes that end before the look ahead slice
void roadEdgeScore(const AiRoad& road, const AiCar& car);               // lanes at and beyond the road's edges
void hazardScore(const AiRoad& road, const AiCar& car);                 // road hazards just ahead
void closingSpeedScore(const AiRoad& road, const AiCar& car);           // oncoming cars and cars much slower ahead
void sideNeighbourScore(const AiRoad& road);                            // cars right beside
void lookAhead(const AiRoad& road, const AiCar& car);                   // all of the above, looking 2.5 s ahead (at least 9 slices)
void chooseLane(const AiRoad& road, const AiCar& car);                  // the best of left / own / right by the summed scores
void targetLateral(const AiRoad& road, const AiCar& car);               // the lateral position of the chosen lane (car+0x7b4)

/* the brain: when it runs, and the checks before planning */
bool skipTickForRate(int tick, int rate, int id);                       // spreads a task of `rate` Hz over the cars
bool brainRate(const AiRoad& road, const AiCar& car);                   // 8 Hz, not while paused (car+0x620 bit 0)
bool brainGate(const AiRoad& road, const AiCar& car);                   // the rate and the hidden / parked state (car+0x630)
void stuckWatchdog(const AiRoad& road, const AiCar& car);               // no progress for 6 s: reset the car
bool slowAfterHit(const AiRoad& road, const AiCar& car);                // after a hard hit: slower, skip the planning
void markFollowed(const AiRoad& road, const AiCar& car);                // car+0x620 bit 0x20: another car chases this one
bool driverWaits(const AiRoad& road, const AiCar& car);                 // the driver record's state 2
bool sliceInRange(const AiRoad& road, int slice, int from, int length);  // from .. from+length round the lap
bool policeNear(const AiRoad& road, const AiCar& car);                  // the last police car of the list is just behind
void resetDrivetrainState(const AiCar& car);                            // clears the wheel and slide state of the record
void restartStopped(const AiRoad& road, const AiCar& car);              // upright and on the ground: halves the motion, clears the drivetrain
void finishedSpeed(const AiRoad& road, const AiCar& car);               // after the finish: 11 m/s, stop 20 slices on or off the road
void pullOverSpeed(const AiRoad& road, const AiCar& car);               // the driver waits: 11 m/s until at the road's edge
void pullOverScore(const AiRoad& road, const AiCar& car);               // votes for the edge lane
void restartBrain(const AiRoad& road, const AiCar& car);                // back to racing (state 1), with a reset if asked
void brain(const AiRoad& road, const AiCar& car);
/* the race setup and the reactions to hits (run from the collision and the post collision tasks) */
/* the race statistics task of every racer: top speed per lap, lap times, the gap to the leader, the finish (car+0x2c4 = 3), and
 * car+0x224 (progress in slices) / car+0x228 (the tick it was reached), which the ranking sorts by */
void raceStats(const AiRoad& road, const AiCar& car);
void rankCars(const AiRoad& road);
/* the order of the cars on the road (part of the track position task): insertion sorts of the lists of the previous tick,
 * by slice (reversed on a backwards race; car+0x1fc = the place in it) and by progress */
void sortCars(AiRoad& road);   // car+0x2bc = 1.. by the race order (0 for cars not ranked)
int crtRand(const AiRace& race);
/* the race setup's choice of the opponents' drivers: for the racer at `index` (the humans come first) a start from the shuffle
 * table and the race seed (the system time in the game), then the next driver not used more often than the others (7 drivers) */
std::vector<int> pickDrivers(int32_t raceSeed, int firstIndex, int count);
/* the same choice from n items: the traffic models use it with the length of the track's list */
std::vector<int> pickLeastUsed(int32_t raceSeed, int firstIndex, int count, int n);
void finishedRollOut(const AiCar& car);
/* traffic: hidden cars wait, come back ahead of a human (oncoming or with the race), go when no human is near */
uint32_t smallRandom(const AiRace& race);                              // the game's 16 bit generator: (product & 0xffff00) >> 8
int trafficHideTicks(const AiRoad& road);
void hideCar(const AiRoad& road, const AiCar& car);
void unhideCar(const AiRoad& road, const AiCar& car);
bool nearHuman(const float* pos, const AiCar* human);                  // within 366 m (larger + 1/4 smaller of |dx|, |dz|)
uint8_t* humanNearPoint(const AiRoad& road, const float* pos);
uint8_t* humanNearSlice(const AiRoad& road, int slice);                // a human within 50 slices
bool trafficMayReturn(const AiRoad& road, const AiCar& car);
bool hiddenCarReturns(const AiRoad& road, const AiCar& car);
bool trafficLeaves(const AiRoad& road, const AiCar& car);
uint8_t* leastWatchedHuman(const AiRoad& road);
void trafficSpawnSlice(const AiRoad& road, const AiCar& car);
/* the start place of grid slot `index` (no start.dat in the game data): the slice and the offset for
   (16.16: across, up, along); `racers` = humans + opponents (for reverse races, where the order turns round) */
void gridPlace(const AiRoad& road, int index, int racers, int& slice, int32_t offset[3]);
void trafficSpeed(const AiRoad& road, const AiCar& car);
/* the traffic brain (state car+0x6dc: 1 drive, 3 police at work ahead, 4 stopped at the side) */
void trafficBrain(const AiRoad& road, const AiCar& car);
void trafficLane(const AiRoad& road, const AiCar& car);
void trafficPutOnRoad(const AiRoad& road, const AiCar& car);
void placeTraffic(const AiRoad& road, const AiCar& car);   // the motion of a finished racer (in the AI step)
void initSlotTable(const AiRoad& road, const AiCar& car);              // the revenge values by the driver's pace (computer cars)
void objectHitReaction(const AiRoad& road, const AiCar& car);           // slow and hit: back up
void wallHitReaction(const AiRoad& road, const AiCar& car, const float* wallNormal);   // the same when the wall is ahead
void carHitReaction(const AiRoad& road, const AiCar& car);              // car+0x16c hit this car: revenge of aggressive drivers, 0x65c                       // the opponent's input task: states 0..7 (car+0x6e0)

/* the track position task (every car, every tick, before the AI): what the AI reads about where a car is */
float halfWidthAcrossRoad(const AiCar& car);                            // the box's extent along the road's right axis (car+0x21c)
float lateralPositionOnSlice(const AiRoad& road, const AiCar& car);      // offset of the origin from the slice centre along the road's right axis
int laneAt(const AiRoad& road, int slice, float lateral);              // lane 0..13 of a lateral offset (lanes are a quarter of the side width)
int headingOf(const float frame[9]);                                    // the frame's forward direction in 1/1024 turns (truncated)
void trackPosition(const AiRoad& road, const AiCar& car);
void updateProgress(const AiRoad& road, const AiCar& car);              // car+8: laps * slices + slice (0 while a backwards crossing is owed)              // all of the above, the track speed and the backwards flag (without laps and ranking)

} // namespace lib4speed::physics
