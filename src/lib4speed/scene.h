/* lib4speed: backend-neutral render scene built from a LibOpenNFS track. No graphics API in here: the OpenGL and (later) Vulkan
 * backends only consume this CPU-side data. Coordinates are the loader's world space (NFS3 raw x negated, y up). */
#pragma once
#include "track_quads.h"
#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace lib4speed {

constexpr int kParticleTypes = 16;   // particle types: NFS III has 14 (0..13), NFS4 16 (0..15)

struct Vertex {
    float pos[3];
    float uv[2];       // already scaled into the texture layer (u,v in 0..maxU/maxV)
    float shade[4];    // per-vertex colour from the track file (rgba 0..1)
    float normal[3];
    uint32_t layer;    // low 16 bits: texture array layer; high 16 bits: polygon flags (extra objects; 0x40 = single-sided sign face, 0x8000 = drawn additively, 0x4000 = car: layer indexes Scene::carTex, 0x2000 = blob shadow, 0x1000 = car window glass, 0x0400 = car part without chrome reflection (wheels, lamps), 0x0800 = lamp glow billboard: pos = centre, uv = corner -1..1, normal.x = size, shade = colour)
};
static_assert(sizeof(Vertex) == 52, "Vertex layout is shared with the backends");

/* a contiguous triangle range in Scene::vertices (one track block, or the global objects when always == true) */
struct DrawRange {
    uint32_t first = 0;
    uint32_t count = 0;
    float centre[3] = {0, 0, 0};
    float radius = 0;
    bool always = false;
    uint32_t model = 0;   // index into Scene::models (0 = identity, the track)
};

/* an object a car can knock over (record type 2): its own draw range with a model matrix */
struct KnockObject {
    int id = 0;              // number among the track's objects
    uint32_t model = 0;      // index into Scene::models
    float pivot[3] = {};     // reference point, viewer coordinates
    int orient = 0;          // the object's own direction, 256 per turn
};

/* sky and fog from the track's HRZ file (gamedata/tracks/trkNNN/3trNN.hrz) */
struct SkyParams {
    bool valid = false;
    float top[3] = {0.47f, 0.71f, 0.94f};       // colour at the top of the sky dome
    float baseSun[3] = {0.87f, 0.82f, 0.59f};   // colour at the base of the dome on the side of the sun
    float baseOpposite[3] = {0.47f, 0.67f, 0.8f};
    float fog[3] = {0.52f, 0.52f, 0.55f};
    float fogDensity = 0.05f;
    float fogScale = 1.0f;   // the original's fog table of the track = Hometown's table stretched by this factor along the depth (measured on 7 tracks, error < 0.5 %)
    float sunYawDeg = -107.4f;   // world azimuth of the sun (same convention as the viewer yaw: larger yaw = further left); fitted on Hometown (the sun colour is at the left screen edge, 29.7 deg left of the view yaw -137.06), unknown for the other tracks
    float spanDeg = 130.f;       // azimuth distance over which the base colour goes from the sun side to the opposite side (fitted)
    float cloudAdd[3] = {0.18f, 0.16f, 0.09f};   // the additive cloud layer (HRZ: Cloud Type 1 additive, bright 235) brightens the dome; fitted: original minus vertex colour at several heights
    float sunElevationDeg = 32.f;   // NOT measured (the sun is outside the reference frame); sun azimuth = sunYawDeg
    float midFrac = 0.44f;       // colour at the horizon = base + midFrac * (top - base) (measured in the original's dome vertices)
    float baseElevationDeg = -7.6f, topElevationDeg = 9.66f;   // dome vertex elevations seen in the original's triangle log (fitted, 46.4 deg view)
};

/* car textures: one 256x256 RGBA layer per car (separate from the track array, whose layers are 128x128) */
struct CarTextures {
    uint32_t width = 0, height = 0, layers = 0;
    std::vector<uint8_t> texels;
};

/* an animated car: the body model plus four wheel models whose matrices the application updates every frame */
struct CarInstance {
    uint32_t bodyModel = 0;
    uint32_t wheelModel[4] = {0, 0, 0, 0};
    float wheelCentre[4][3] = {};   // in car space
    float wheelRadius[4] = {};
    bool wheelFront[4] = {};
    int wheels = 0;
    // pop-up headlights (FCE part "headlights"): two lamp pods with their own model matrix and the hinge point (car space) they turn about
    int lamps = 0;
    uint32_t lampModel[2] = {0, 0};
    float lampPivot[2][3] = {};
    uint32_t lampRange[2] = {0, 0};   // indices into Scene::ranges (hidden when the pods are fully closed)
    // glow sprites at the lamp dummies (HF* = headlights, TR* = tail lights), as indices into Scene::ranges so the application can switch them
    std::vector<uint32_t> headGlowRanges, tailGlowRanges;
    // NFS4 siren lamps (dummies S<colour><flag><O|E><d><period exponent><offset>): the glow billboards the application fades
    struct SirenLamp { uint32_t range = 0, firstVertex = 0; float colour[3] = {1, 1, 1}; float size = 0.2f; bool odd = true; int periodExp = 5, offset = 0; };
    std::vector<SirenLamp> sirenLamps;
    float placement[16] = {};       // column-major car -> world matrix at the start
    std::string name;
    std::string specPath;   // carp.txt of the unpacked car
    std::string sourceDir;  // the car's folder in the game data (NFS4: DATA/CARS/<NAME> with CAR.VIV)
    std::vector<std::array<float, 3>> paints;   // the FCE primary colours (brightness corrected)
    std::vector<std::string> paintNames;
};

/* sphere (chrome) reflection map of the track: gamedata/tracks/trkNNN/sky.fsh "CHRD" (day), 128x128 RGBA, alpha = reflection strength */
struct EnvMap {
    uint32_t width = 0, height = 0;
    std::vector<uint8_t> texels;
};

/* a point of the track's virtual road (every ~6 m): the ground and the boundary for the driving model */
struct RoadPointData {
    float position[3], forward[3], up[3];
    float distLeft = 20, distRight = 20;
    float right[3] = {};   // the record's right vector (bytes / 128)
    uint8_t limitFlags = 0;   // record byte 0x0e
};

/* a movable prop (NFS4 roadblock flare or barrier): its own model matrix and draw range, hidden until the application places it */
struct PropInstance {
    bool barrier = false;
    uint32_t model = 0, range = 0;
    float lo[3] = {}, hi[3] = {};   // the model's bounding box (model space)
};

struct Scene {
    std::string name;
    std::vector<Vertex> vertices;       // triangle list
    std::vector<DrawRange> ranges;
    uint32_t texWidth = 0, texHeight = 0, texLayers = 0;
    std::vector<uint8_t> texels;        // texLayers * texHeight * texWidth * 4 (RGBA8), layer 0 is a white fallback
    uint32_t particleLayer[2][kParticleTypes] = {};       // the particle sprites of sfx.fsh in the track array: [0] SPnn (day), [1] SNnn (night); 0 = missing
    float particleUv[2][kParticleTypes][2] = {};
    uint32_t shadowLayer = 0;                 // NFS4: the car shadow sprite "shad" of GAMEART/SFX.FSH (0 = none: the blob shadow of the car model)
    float shadowUv[2] = {};          // their extent in the layer (u, v)
    uint32_t spikeLayer = 0;                  // NFS4: the police spike strip sprite "spkb" of GAMEART/SFX.FSH (one spike, repeated along the strip)
    float spikeUv[2] = {};
    std::vector<std::array<float, 16>> models;   // column-major model matrices (index 0 = identity)
    std::vector<CarInstance> cars;
    std::vector<RoadPointData> road;
    std::vector<float> groundOrigins;     // 3 floats per ground triangle: the plane's origin point = vertex 1 of the quad (car+0x148 in the original), viewer coordinates; 0 0 0 with a zero normal = none
    std::vector<uint8_t> groundRoadKind;  // NFS4: one byte per ground triangle, HS polyVroadData flags[4] & 0x3f: & 0x1f the road kind (car+0x1d8), 0x20 covered, 255 = unknown
    std::vector<uint8_t> groundSurface;   // one byte per ground triangle: the original's surface type = FRD polyData.flags & 0x3f (index into the grip table), 255 = unknown
    std::vector<float> groundNormals;     // 3 floats per ground triangle: the original's stored plane normal (FRD vroad vector of the polygon, viewer coordinates), 0 0 0 = none
    std::vector<float> groundTriangles;   // the drivable surface (road and terrain polygons of the track blocks): 9 floats per triangle (3 x xyz)
    std::vector<TrackQuad> trackQuads;     // road polygons (game coordinates) and their slices: the walls of the driving model
    std::vector<TrackSlice> trackSlices;
    std::vector<TrackObject> trackObjects;
    std::vector<KnockObject> knockObjects;
    std::vector<PropInstance> props;
    SkyParams sky;
    CarTextures carTex;
    EnvMap carEnv;
    EnvMap cloud;   // sky.fsh CLDD (64x64 grey, additive clouds)
    EnvMap sun;     // sky.fsh SUND (64x64 RGBA sun sprite)
    float startUp[3] = {0, 1, 0};
    float startPosition[3] = {0, 50, 0};
    float startForward[3] = {0, 0, 1};
    float boundsMin[3] = {0, 0, 0}, boundsMax[3] = {0, 0, 0};
};

/* car textures are 256x256: they are resampled by this integer factor (Lanczos-3, 1 = original size, default 2) when a car is loaded */
void setCarTextureScale(int factor);

/* adds an NFS III car (gamedata/carmodel/<name>, car.viv is unpacked into <game>/../exports/cars/<name>) at `position`, facing `forward` with `up` as its roof direction */
/* NFS II SE cars (addNfs3Car with <nfs2se game>/GAMEDATA/CARMODEL/PC/<NAME>) take carp.txt from this NFS4 car (DATA/CARS/<NAME>) */
void setNfs2CarDonor(const std::string& nfs4CarDirectory);
bool addNfs3Car(Scene& scene, const std::string& carDirectory, const float position[3], const float forward[3], const float up[3], std::string& error);

/* NFS4 roadblock props from DATA/GAMEART: `barriers` copies of <barrier>.fce (MEDIAN or HAYBALE) and `flares` of FLARE.fce, with their
   .art textures (call after the cars: they take car texture layers) */
bool addNfs4Props(Scene& scene, const std::string& gameartDirectory, const std::string& barrier, int barriers, int flares, std::string& error);
/* loads gamedata/tracks/trkNNN (NFS III). Returns false and fills `error` on failure. */
bool loadNfs3Scene(const std::string& trackDirectory, Scene& scene, std::string& error);
/* NFS4 (High Stakes) track folder (DATA/TRACKS/<name>, TR.FRD): geometry, textures and the virtual road; no slices, objects yet */
bool loadNfs4Scene(const std::string& trackDirectory, Scene& scene, std::string& error);
bool isNfs4TrackDirectory(const std::string& trackDirectory);

} // namespace lib4speed
