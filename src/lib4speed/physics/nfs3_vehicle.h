/* lib4speed: a car driven by the ported NFS III physics (physics/car_tick) on the track's terrain.
 * Same interface as the old bicycle model (vehicle.h) so the viewer can use either. The physics runs in the game's own coordinates (the viewer's x axis negated)
 * at the original's 32 Hz; position and orientation are integrated at 64 Hz like the original's two list B tasks. The ground is the terrain triangles (Ground) with the road as fallback. */
#pragma once
#include "../track_quads.h"
#include "../carspec.h"
#include "../ground.h"
#include "../parity.h"
#include "../road.h"
#include "../nfs4_vroad.h"
#include "../vehicle.h"
#include "car_collision.h"
#include "car_data.h"
#include "car_tick.h"
#include "ground_contact.h"

#include <array>
#include <functional>
#include <glm/glm.hpp>
#include <algorithm>
#include <string>
#include <vector>

namespace lib4speed::physics { struct GameMemory; }

namespace lib4speed {

class Nfs3Vehicle {
public:
    bool init(const CarSpec& spec, const Road* road, const glm::vec3& groundPosition, const glm::vec3& forward, const Ground* ground);
    void respawn();
    /* puts the car at a ground point with a heading, in the original's (game) coordinates, without snapping it to the road centre */
    void placeGame(const glm::vec3& groundG, const glm::vec3& forwardG, const glm::vec3& upG);
    void setManualGearbox(bool manual) { m_manual = manual; }   // before init()
    bool manualGearbox() const { return m_manual; }
    void setTrackQuads(const TrackQuads* quads) { m_quads = quads; m_quadCursor = {}; }   // the walls: edges of the road polygons
    /* solid objects that move (NFS4 roadblock barriers, game coordinates): tested like the track's solid objects, in every block */
    void setMovingObjects(const std::vector<TrackObject>* objects) { m_movingObjects = objects; }
    void step(float dt, const VehicleInput& input);
    /* parity (see ../parity.h): starts from the state of the original's trace record, runs exactly one 32 Hz tick with the controller bytes of that tick, samples the state before a tick */
    void parityInit(const ParityRecord& start);
    /* another car that tests against this one in the next tick, in the state the original's sees it (cars are processed one after the other; a later car
     * tests against the earlier ones after their own collision task). Consumed by that tick. */
    void queueCarContact(const physics::CarBody& other) { m_carContacts.push_back(other); }
    /* cars processed before this one in the tick (the player first): this car tests against them in its collision task and both take the impulse (with this car as a) */
    void setEarlierCars(std::vector<Nfs3Vehicle*> cars) { m_earlier = std::move(cars); }
    physics::CarBody carBody(const glm::vec3& origin) const;
    void absorbCarBody(const physics::CarBody& b, bool tried, bool strong);
    void setWeather(int w) { m_weather = w; }
    int weather() const { return m_weather; }
    glm::vec3 originGame() const { return m_originG; }
    glm::vec3 halfSize() const { return glm::vec3(m_half[0], m_half[1], m_half[2]); }   // the body box (x across, y up, z along)
    /* NFS4: the track's virtual road; the car follows its slice (car+0xf8) for the covered road and the wall kinds of hits */
    void setNfs4Vroad(const Nfs4Vroad* v) { m_vroad4 = v; m_slice4 = -1; }
    /* NFS4: the surface records of nfs4.exe (3 weather sets x 24 road kinds, the NFS III layout); the wheels then look
       them up by the road kind under each wheel instead of the NFS III polygon type */
    void setNfs4Surfaces(const physics::OriginalData::TyreSound* table) { m_surf4 = table; }
    int nfs4Slice() const { return m_slice4; }
    /* NFS4 hit effects (car tick): every tick's strongest hit above 5, game coordinates. kind = the original's type:
       0x3xxxx road contact | road kind, 0x4xxxx vroad wall | the slice's side kind, 0x5xxxx another car (sub 0: no class), 0x6xxxx object */
    struct HitEffect { uint32_t kind; float strength; glm::vec3 point; int tick; };
    std::vector<HitEffect> takeHitEffects() { std::vector<HitEffect> e; e.swap(m_hitEffects); return e; }   // car+0x98 in game coordinates
    bool roadCovered() const { return m_roadCovered; }   // NFS4: byte 8 of the record under the car has bit 0x20 (the wind + 30)
    int roadKind() const { return m_roadKind; }   // NFS4 car+0x1d8 (sounds: wind, bumps, impact ids) // the road condition: 0 dry, 1 wet (the original's when the race has weather)
    void parityTick(int steer, int thr, int brk, int btn = 0);
    /* test harness: for every tick of a memory dump of the original (lockstep.h) load its complete car state, run one tick and compare with the original's next one */
    void lockstep(const std::string& dumpFile, int from, int to);
    void lockstepLoad(const physics::GameMemory& m, int n);
    bool replayLoad(const std::string& dumpFile, int n);   // the complete car state of record n of a memory dump, to start a free replay from it
    std::function<void(const physics::CarParams&, const physics::CarWorld&, const physics::CarState&)> m_beforeForce;   // test harness only: called with the inputs of the force step
    ParityRecord parityRecord() const;
    /* computer driven cars (physics/ai_world.h): the car's physical state in the original's car record layout and back, a replacement of the force step
     * (the original's AI dynamics run instead of the player's force tick; the body turns at 32 Hz then) and a hook at the start of every tick */
    void writeAiRecord(uint8_t* rec) const;
    void readAiResult(const uint8_t* rec);
    void setForceStep(std::function<void()> f) { m_forceStep = std::move(f); }
    void setBeforeTick(std::function<void()> f) { m_beforeTick = std::move(f); }
    void aiTumble() { tumble(m_tickNormal, m_tickNDotUp); }   // the shared force step of a tipped car, with the plane of the running tick
    void requestReset() { m_userReset = true; }
    /* the category of the car (car+0x200): a computer driven car (no flag 4) runs the other branches of the move task: doubled down force, the frame
     * from the body axes when upright, no force coupling at take-off, its own reset timer; it reacts to hits (kind 0 object, 1 wall with its normal, 2 car) */
    void setComputer(bool computer) { m_human = !computer; }
    /* puts the car onto a road slice (offset in the slice's frame: across, up, along), at rest, optionally facing backwards */
    void placeAt(int slice, const glm::vec3& offset, bool backwards);
    void readAiMotion(const uint8_t* rec);   // only the velocity and the rotation from the record
    /* a hidden car (traffic waiting to come back) takes no part: no tick, no drawing, no collisions */
    void setActive(bool active) { m_active = active; }
    bool active() const { return m_active; }
    void setHitReaction(std::function<void(int kind, float impulse, const Nfs3Vehicle* other, const float* normal)> f) { m_hitReaction = std::move(f); }

    glm::mat4 matrix() const;                                 // car origin -> world (viewer coordinates, +x left, +y up, +z front), origin 0.65 above the ground
    void setRaceLaps(int laps) { m_raceLaps = laps; }   // 0 = drive without end
    int completedLaps() const { return m_lap; }
    bool finished() const { return m_finished; }          // the race distance is done: the car brakes to a stop in neutral
    /* an object the car has knocked over: when, which of the two falls, the car's direction then (256 per turn) */
    struct Knock { int id, tick, variant, heading; };
    const std::vector<Knock>& knocks() const { return m_knocked; }
    int ticks() const { return m_ticks; }    // 32 Hz ticks since the start; record n of the original's recordings
    const glm::vec3& position() const { return m_renderPos; }   // ground point under the car origin (viewer coordinates), interpolated between the 32 Hz ticks
    glm::vec3 forward() const { return m_renderForward; }
    glm::vec3 up() const { return m_renderUp; }
    glm::vec3 left() const { return glm::normalize(glm::cross(m_renderUp, m_renderForward)); }
    glm::vec3 velocity() const;
    /* attitude in the air: Original keeps the angular velocity from take-off like the original game; Realistic adds an aerodynamic torque that slowly turns the nose into the flight direction */
    enum class AirModel { Original, Realistic };
    void setAirModel(AirModel m) { m_airModel = m; }
    AirModel airModel() const { return m_airModel; }
    /* strongest impact speed since the last call (for sound/camera effects), resets */
    float takeImpact() { const float i = m_impact; m_impact = 0.f; return i; }
    /* NFS4 damage (car_damage_update): ten values 0..1 at car+0x558..0x57c, grown by the strongest hit of each tick.
       0..3 the panels front left, front right, rear right, rear left; 4..7 the parts behind them; 8 the body (grip: stiffness * (1 - d / 2)); 9 the engine.
       The engine takes front hits, or rear hits for a rear engine (the car record byte 0x3b9, not in carp.txt). Off unless enabled. */
    void enableNfs4Damage(bool rearEngine) { m_damageOn = true; m_rearEngine = rearEngine; }
    /* NFS4 flat tyres (car+0xa0c, one bit per wheel FL FR RR RL; car+0xa10 the ticks since the puncture), from the spike strips
       (Nfs4AiRace). New bits damage the wheel's part to at least 0.8 (with damage on); the effects run in the tyre tick */
    void setFlatTyres(uint32_t bits, int ticks);
    uint32_t flatTyres() const { return m_flat; }
    bool flatUpright() const;   // car+0x1a4 == 0, car+0x80 > 0.9
    /* the sound events of the flat tyres since the last call: the puncture (kind 6 id 0x16) and the rim scraping ticks (kind 5 id 0x14) */
    struct FlatSound { bool pop = false; int scrape = 0; };
    FlatSound takeFlatSound() { FlatSound s = m_flatSound; m_flatSound = {}; return s; }
    const std::array<float, 10>& damage() const { return m_damage; }
    /* the tyre sound of an axle (0 front: channel 8, 1 rear: channel 10) after: the sound of the surface
       (car+0x990.., 0 = silent) and the strength 0..10 */
    struct TyreSound { int sound = 0; float strength = 0.f; };
    TyreSound tyreSound(int axle) const { return m_tyreSound[axle & 1]; }
    /* particles the wheels threw since the last call (tyre smoke: the surface's own; each a call):
       wheel 0..3 (0 front left, 1 front right, 2 rear right, 3 rear left), particle type, tick, the speed car+0xb8 then */
    struct ParticleEmit { int wheel, type, tick; float speed; };
    std::vector<ParticleEmit> takeParticleEmits() { std::vector<ParticleEmit> e; e.swap(m_emits); return e; }
    float slideFront() const { return m_state.slideFront; }
    float slideRear() const { return m_state.slideRear; }
    bool airborne() const { return m_world.airborne != 0; }
    float speed() const { return m_state.localVelocity[2]; }
    float speedKmh() const { return std::fabs(m_state.localVelocity[2]) * 3.6f; }
    float rpm() const { return float(m_state.engine.rpm); }
    int pedalByte() const { return int(m_state.pedalGear.controls.throttle); }   // car+0x508, the smoothed throttle
    int airTicks() const { return int(m_airCounter); }                           // car+0x164
    int gear() const { return int(m_state.pedalGear.selector.state) - 1; }
    float steerAngle() const;
    float wheelOmega(bool front) const;
    float lateralAccel() const { return m_ayVis; }
    float longitudinalAccel() const { return m_axVis; }
    const RoadSample& roadSample() const { return m_sample; }
    int lapIndexHint() const { return m_hint; }
    std::string debug() const;
    std::vector<std::string> overlayLines(const VehicleInput& input) const;

private:
    void tick(const VehicleInput& input);
    void carContacts(glm::vec3& originG);   // as seen from the earlier car: after its own collision task
    bool userReset();                       // the reset the driver asks for, then 32 ticks without another one
    void placeOnSlice(glm::vec3& originG, int slice, const glm::vec3& offset, bool backwards);
    void placeOnRoad(glm::vec3& originG);   // five slices ahead, above the road, aligned with it and at rest
    void settleDrive(const glm::vec3& vel);
    void queryGround(physics::CarWorld& world);
    void collideWalls();
    bool contactDeepest(glm::vec3& pos, glm::vec3& vel, const glm::vec3& n, const glm::vec3& point, float threshold, float& impulse);
    void ceilingContact(glm::vec3& originG, glm::vec3& vel);   // under a roof
    void wheelQueries(const glm::vec3& originG);
    void objectContact(glm::vec3& originG); // the fixed objects of the track block the car is in (runs before the walls)
    bool wallContact(glm::vec3& originG);   // against the edges of the road polygons: corners at the predicted pose, the first corner behind a wall gets the impulse
    void landing(glm::vec3& originG, glm::vec3& vel, const glm::vec3& n, float nDotUp);   // runs instead of the ground handler while the airborne counter is not zero
    void tumble(const glm::vec3& n, float nDotUp);   // replaces the whole force step while the car is tipped against the ground plane (car+0x10c < 0.9)
    void resetCheck(glm::vec3& originG, float nDotUp);   // damps a car lying on its side or roof and puts it back on the road when its timer runs out
    void roadLimit(glm::vec3& originG) const;   // no box corner leaves the virtual road of the current slice
    void updateRenderState();
    void tyreSoundTick();   // (its sound part:) and
    bool groundAt(const glm::vec3& at, float& avgY, glm::vec3& normal, const glm::vec3& fwd, const glm::vec3& lft) const;
    /* the ground plane under the car origin (viewer coordinates in, game coordinates out, like the original's car+0x130/0x148) and the box gap; false when there is no ground */
    bool roadPlaneEnabled() const;
    bool groundPlane(const glm::vec3& originViewer, physics::GroundPlane& plane) const;
    void bodyAxes(float axes[9]) const;   // the body axes car+0xc0 (rows right, up, forward; game coordinates)
    void setAxesFromView();               // m_axes from m_forward / m_up (respawn)
    void viewFromAxes();                  // m_forward / m_up from m_axes
    void rotateAxes(float dtTurns);       // m_axes = m_axes * R(angular velocity * dt) (angles in turns), orthonormalised from time to time
    float boxGapAt(bool& haveGround, physics::GroundPlane& plane) const;

    CarSpec m_spec;
    physics::CarParams m_params;
    physics::CarState m_state;
    physics::CarWorld m_world;
    const Road* m_road = nullptr;
    const TrackQuads* m_quads = nullptr;
    const std::vector<TrackObject>* m_movingObjects = nullptr;
    TrackQuads::Cursor m_quadCursor;     // the quad under the car (car+0xc)
    const Ground* m_ground = nullptr;
    glm::vec3 m_originG{0};              // car+0x98: the car origin in game coordinates, the position state (storing the ground point instead would round it anew every tick)
    glm::vec3 m_pos{0};                  // viewer coordinates: the ground point under the origin, derived from m_originG
    glm::vec3 m_forward{0, 0, 1}, m_up{0, 1, 0};
    glm::vec3 m_prevPos{0}, m_prevForward{0, 0, 1}, m_prevUp{0, 1, 0};           // the state one tick ago
    glm::vec3 m_renderPos{0}, m_renderForward{0, 0, 1}, m_renderUp{0, 1, 0};     // what is drawn: interpolated
    float m_accumulator = 0;
    int m_hint = 0;
    int m_ticks = 0;
    void countLaps();                      // and the finish test
    int m_raceLaps = 0;
    int m_lap = 0, m_lapBack = 0;          // car+0x204 completed laps, car+0x208 crossings of the line backwards still to be made up
    int m_prevSlice = -1;                  // car+4: the track slice at the last lap test
    bool m_finished = false;               // car+0x2c4 == 3
    int m_planeQuad = -1;
    int m_weather = 0;
    bool m_manual = false;
    std::vector<Knock> m_knocked;          // objects already knocked over (the original's table)
    std::vector<physics::CarBody> m_carContacts;
    std::vector<Nfs3Vehicle*> m_earlier;
    int m_cooldown = 0;                    // car+0x524: ticks after a user reset; the forces are off meanwhile
    bool m_gearUp = false, m_gearDown = false, m_userReset = false;   // button presses waiting for the next tick
    float m_gripTick = 1.f;   // car+0x20c
    float m_speedB8 = 0.f;                 // car+0xb8: rough horizontal speed
    int m_resetTimer = 0;                  // car+0x8a0: ticks until a car that is not upright or off the road is put back (0 = not running)
    float m_planeBasis[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};   // car+0x124
    float m_planePoint[3] = {0, 0, 0};    // car+0x148
    float m_planeNormal[3] = {0, 1, 0};   // game coordinates, the plane found by the last queryGround
    bool m_havePlane = false;
    physics::GroundPlane m_cursorPlane;    // the plane the original's cursor holds: found at the PREDICTED position of the previous tick (pos + v / 32), used from this tick on
    bool m_cursorValid = false;
    bool m_tookOff = false;                // car+0x8b
    float m_lastImpulse = 0.f;             // car+0x168 of this tick
    uint8_t m_underFlags = 0xc0;   // car+0x188: the flag byte of the road polygon under the car; 0x40: test the fixed objects, 0x80: test the walls
    int m_underType = -1;   // type of the polygon under the car origin (car+0x18c)
    bool m_roadCovered = false;   // NFS4: (flags[4] & 0x20) of the polygon under the origin
    int m_roadKind = 1;     // NFS4 car+0x1d8: the road kind under the origin (HS polyVroadData flags[4] & 0x1f), 1 without a polygon
    TyreSound m_tyreSound[2];
    std::vector<ParticleEmit> m_emits;
    int m_wheelType[4] = {-1, -1, -1, -1};   // surface type under each wheel from the queries (-1: none yet, the car's own type counts)
    uint16_t m_airCounter = 0;             // car+0x164: 0 = on the ground, counts the ticks in the air
    bool m_keepPlace = false;   // respawn keeps m_pos (placeGame)
    float m_axes[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};   // car+0xc0: the integrated body orientation (state)
    float m_rotAccum = 0.f;                          // car+0x94: accumulated rotation since the last orthonormalisation
    int m_rotCounter = 64;                           // car+0x8c
    int m_tickBase = 0x400, m_tickStep = 1;   // the game counter handed to the physics: base + step * ticks
    glm::vec3 m_pitchRate{0.f};   // pitch/roll rate measured on the ground (turns/s, game coordinates)
    bool m_wasAirborne = false;
    float m_impact = 0.f;   // strongest wall hit speed since the last query (m/s)
    /* the strongest hit of this tick for the damage: impulse (car+0x1ac), contact point (car+0x1bc) and normal towards the car (car+0x1b0), game coordinates */
    struct Hit { float strength = 0.f; glm::vec3 point{0.f}, normal{0.f}; uint32_t kind = 0; };
    Hit m_hit;
    std::vector<HitEffect> m_hitEffects;
    const Nfs4Vroad* m_vroad4 = nullptr;
    const physics::OriginalData::TyreSound* m_surf4 = nullptr;   // [3][24]
    int m_wheelKind[4] = {1, 1, 1, 1};   // NFS4: the road kind under each wheel (car+0x32c record byte 8 & 0x1f, 1 without one)
    int m_slice4 = -1;
    void noteHit(float impulse, const glm::vec3& point, const glm::vec3& normal, uint32_t kind);
    void vroadHit(const glm::vec3& wallG, float speedIn);
    void applyDamage(const glm::vec3& originG);   // car_damage_update
    glm::vec3 m_deepest{0.f};   // the corner contactDeepest pushed last
    bool m_damageOn = false, m_rearEngine = false;
    uint32_t m_flat = 0;
    int m_flatTicks = 0;
    FlatSound m_flatSound;
    void flatTyreTick();
    std::array<float, 10> m_damage{};
    AirModel m_airModel = AirModel::Original;
    float m_axVis = 0, m_ayVis = 0;
    glm::vec3 m_lastVelocity{0};
    float m_groundGap = 0;
    float m_wheelRadius = 0.34f;
    float m_half[3] = {1.18325889f, 0.668848336f, 2.40644169f};   // car+0x114/0x118/0x11c: half sizes of the body box, from the car model (CarSpec::halfSize)
    float m_wheelBase = 2.65f, m_frontShare = 0.5f;
    RoadSample m_sample;
    std::function<void()> m_forceStep, m_beforeTick;
    std::function<void(int, float, const Nfs3Vehicle*, const float*)> m_hitReaction;
    bool m_human = true;                    // car+0x200 flag 4
    bool m_active = true;                   // car+0x89
    const Nfs3Vehicle* m_lastHitCar = nullptr;   // car+0x16c
    glm::vec3 m_tickNormal{0, 1, 0};
    float m_tickNDotUp = 1.f;
};

} // namespace lib4speed
