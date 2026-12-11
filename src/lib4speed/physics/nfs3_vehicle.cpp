#include "nfs3_vehicle.h"
#include "x87.h"
#include "car_memory.h"
#include "original_data.h"
#include "rigid_contact.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <cstdio>
#include <cstdlib>

namespace lib4speed {

namespace {
constexpr float kDt = 1.f / 32.f;
constexpr float kGravityStep = 0.3065625f;   // 9.81 / 32

glm::vec3 toGame(const glm::vec3& v) { return glm::vec3(-v.x, v.y, v.z); }   // viewer <-> game: the x axis is mirrored
void setRows(physics::CarState& c, const glm::vec3& right, const glm::vec3& up, const glm::vec3& fwd)
{
    for (int i = 0; i < 3; ++i) { c.matrix[i] = right[i]; c.matrix[3 + i] = up[i]; c.matrix[6 + i] = fwd[i]; }
}
glm::vec3 rowOf(const physics::CarState& c, int r) { return glm::vec3(c.matrix[3 * r], c.matrix[3 * r + 1], c.matrix[3 * r + 2]); }
} // namespace

bool Nfs3Vehicle::init(const CarSpec& spec, const Road* road, const glm::vec3& groundPosition, const glm::vec3& forward, const Ground* ground)
{
    m_spec = spec;
    m_road = road;
    m_ground = ground && !ground->empty() ? ground : nullptr;
    std::string error;
    physics::CarDataOptions options;
    options.automaticGearbox = !m_manual;
    if (!physics::buildCarParams(spec, options, m_params, error))
    {
        std::fprintf(stderr, "lib4speed: car physics: %s\n", error.c_str());
        return false;
    }
    if (std::getenv("L4S_PHYS_TRACE")) physics::dumpCarParams(m_params);
    if (std::getenv("L4S_PHYS_TRACE")) std::printf("PARAMS split %.6g maxBrake %.6g bias %.6g wt %.6g steer %.6g grip %.6g stiff %.6g roll %.6g yaw %.6g abs %d massA %.6g massB %.6g drvGrip %.6g drvSkill %.6g players %d mode %d f4a4 %d f4fc 0x%x tick %d\n", double(m_params.driveSplitFront), double(m_params.maxBrake), double(m_params.brakeBias), double(m_params.weightTransfer), double(m_params.steerScale), double(m_params.gripScale), double(m_params.stiffness), double(m_params.rollFactor), double(m_params.yawFactor), int(m_params.absOn), double(m_params.massA), double(m_params.massB), double(m_params.driverGrip), double(m_params.driverSkill), m_params.playerCount, m_params.gameMode, m_params.arcadeRace, unsigned(m_params.raceOptionFlags), m_params.tick);
    for (int i = 0; i < 3; ++i) m_half[i] = float(spec.halfSize[i]);
    m_wheelRadius = float(spec.rearWheelRadius());
    m_wheelBase = float(spec.wheelBase);
    m_frontShare = float(spec.frontGripBias);
    m_pos = groundPosition;
    m_forward = glm::normalize(forward);
    m_up = glm::vec3(0, 1, 0);
    respawn();
    return true;
}

void Nfs3Vehicle::respawn()
{
    m_quadCursor = {};
    if (m_road && !m_road->empty() && !m_keepPlace)
    {
        const RoadSample s = m_road->query(m_pos, m_hint);
        m_hint = s.index;
        m_pos = s.centre;
        m_forward = glm::normalize(s.forward);
        m_up = s.up;
    }
    m_originG = toGame(m_pos + m_up * m_half[1]);
    m_state = physics::CarState{};
    m_state.pedalGear.selector.state = physics::GearNeutral;
    m_state.pedalGear.selector.requested = physics::GearNeutral;
    m_state.engine.rpm = m_params.engine.idleRpm;
    m_state.pedalGear.controls.brake = 0;
    setAxesFromView();
    { const glm::vec3 fg = toGame(m_forward), ug = toGame(m_up); setRows(m_state, glm::normalize(glm::cross(ug, fg)), ug, fg); }
    m_world = physics::CarWorld{};
    m_airCounter = 0;
    m_resetTimer = 0;
    m_cooldown = 0;
    for (int& t : m_wheelType) t = -1;
    m_knocked.clear();
    m_speedB8 = 0.f;
    m_cursorValid = false;
    m_prevPos = m_pos; m_prevForward = m_forward; m_prevUp = m_up;
    m_renderPos = m_pos; m_renderForward = m_forward; m_renderUp = m_up;
    m_accumulator = 0;
    m_ticks = 0;
    m_lap = m_lapBack = 0; m_prevSlice = -1; m_finished = false;
    m_axVis = m_ayVis = 0;
}

void Nfs3Vehicle::placeGame(const glm::vec3& groundG, const glm::vec3& forwardG, const glm::vec3& upG)
{
    m_pos = toGame(groundG);
    m_forward = glm::normalize(toGame(forwardG));
    m_up = glm::normalize(toGame(upG));
    if (m_road && !m_road->empty()) m_hint = m_road->query(m_pos, m_hint).index;
    m_keepPlace = true;
    respawn();
    m_keepPlace = false;
}

glm::vec3 Nfs3Vehicle::velocity() const
{
    return glm::vec3(-m_state.velocity[0], m_state.velocity[1], m_state.velocity[2]);
}

float Nfs3Vehicle::steerAngle() const
{
    // the front wheels' steering angle (turns -> radians); the original's x axis points to the right: positive turns = right, the viewer wants positive = left
    return -m_state.pedalGear.controls.steerMagnitude * (m_state.pedalGear.controls.steer < 0 ? -1.f : 1.f) * 0.5f;
}

float Nfs3Vehicle::wheelOmega(bool) const
{
    return m_state.localVelocity[2] / std::max(0.1f, m_wheelRadius);
}


bool Nfs3Vehicle::groundAt(const glm::vec3& at, float& avgY, glm::vec3& normal, const glm::vec3& fwd, const glm::vec3& lft) const
{
    const float a = m_wheelBase * (1.f - m_frontShare), b = m_wheelBase * m_frontShare, hw = 0.85f;
    const glm::vec3 pts[4] = {at + fwd * a + lft * hw, at + fwd * a - lft * hw, at - fwd * b + lft * hw, at - fwd * b - lft * hw};
    glm::vec3 q[4];
    for (int i = 0; i < 4; ++i)
    {
        q[i] = pts[i];
        float y; glm::vec3 n;
        if (m_ground && m_ground->query(pts[i].x, pts[i].z, at.y, 0.9f, y, n)) q[i].y = y;
        else if (m_road) q[i].y = m_road->query(pts[i], m_hint).groundY;
    }
    avgY = (q[0].y + q[1].y + q[2].y + q[3].y) * 0.25f;
    normal = glm::cross(q[0] - q[3], q[1] - q[2]);
    if (glm::length(normal) > 1e-4f)
    {
        normal = glm::normalize(normal);
        if (normal.y < 0.f) normal = -normal;
    }
    else
        normal = glm::vec3(0, 1, 0);
    return true;
}

void Nfs3Vehicle::bodyAxes(float axes[9]) const
{
    for (int i = 0; i < 9; ++i) axes[i] = m_axes[i];
}

void Nfs3Vehicle::setAxesFromView()
{
    const glm::vec3 fg = toGame(m_forward), ug = toGame(m_up);
    glm::vec3 right = glm::cross(ug, fg);
    right = glm::length(right) > 1e-6f ? glm::normalize(right) : glm::vec3(1, 0, 0);
    const glm::vec3 fwd = glm::normalize(glm::cross(right, ug));
    const glm::vec3 rows[3] = {right, ug, fwd};
    for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) m_axes[3 * i + j] = rows[i][j];
    m_rotAccum = 0.f; m_rotCounter = 64;
}

void Nfs3Vehicle::viewFromAxes()
{
    m_up = toGame(glm::vec3(m_axes[3], m_axes[4], m_axes[5]));
    m_forward = toGame(glm::vec3(m_axes[6], m_axes[7], m_axes[8]));
}

/* R = rotX(x) * rotY(y) * rotZ(z), angles in turns (sin/cos of angle * 2 pi, the original's 6.283184714); a factor with angle 0 is left out. False when all are 0. */
static bool rotation(const float ang[3], float r[9])
{
    if (ang[0] == 0.f && ang[1] == 0.f && ang[2] == 0.f) return false;
    constexpr double kTwoPi = 6.283184714;
    auto sn = [&](float a) { return float(std::sin(double(physics::mulK(a, kTwoPi)))); };
    auto cs = [&](float a) { return float(std::cos(double(physics::mulK(a, kTwoPi)))); };
    const float sx = sn(ang[0]), cx = cs(ang[0]), sy = sn(ang[1]), cy = cs(ang[1]), sz = sn(ang[2]), cz = cs(ang[2]);
    const float rx[9] = {1, 0, 0, 0, cx, sx, 0, -sx, cx};
    const float ry[9] = {cy, 0, -sy, 0, 1, 0, sy, 0, cy};
    const float rz[9] = {cz, sz, 0, -sz, cz, 0, 0, 0, 1};
    for (int i = 0; i < 9; ++i) r[i] = ry[i];
    if (ang[0] != 0.f) physics::matMul(rx, ry, r);
    if (ang[2] != 0.f) physics::matMul(r, rz, r);
    return true;
}

void Nfs3Vehicle::rotateAxes(float dtTurns)
{
    if (std::getenv("L4S_FORCE_TRACE")) std::printf("FR %d w %.9g %.9g %.9g accum %.9g counter %d\n", m_ticks, double(m_state.angularVelocity[0]), double(m_state.angularVelocity[1]), double(m_state.angularVelocity[2]), double(m_rotAccum), m_rotCounter);
    const float ang[3] = {m_state.angularVelocity[0] * dtTurns, m_state.angularVelocity[1] * dtTurns, m_state.angularVelocity[2] * dtTurns};
    m_rotAccum = ((std::fabs(ang[0]) + std::fabs(ang[1])) + std::fabs(ang[2])) + m_rotAccum;
    float r[9];
    if (!rotation(ang, r)) return;
    physics::matMul(m_axes, r, m_axes);
    // re-orthonormalise when the accumulated angle exceeds 1/32 turn or the byte counter car+0x8c (reloaded with 64) runs out. The counter starts at an arbitrary value at the race
    // start, so the original's axes stay slightly non-orthonormal (|row| 0.9999) for a while: a round trip through the axes shrinks the velocity by that.
    if (m_rotAccum <= 0.03125f)
    {
        m_rotCounter = (m_rotCounter - 1) & 0xff;
        if (m_rotCounter != 0) return;
    }
    physics::orthonormalise(m_axes);
    m_rotAccum = 0.f; m_rotCounter = 64;
}

bool Nfs3Vehicle::roadPlaneEnabled() const
{
    static const bool old = std::getenv("L4S_OLD_PLANE") != nullptr;   // the terrain lookup with the fitted prediction, for comparison
    return !old && m_quads && !m_quads->empty();
}

bool Nfs3Vehicle::groundPlane(const glm::vec3& originViewer, physics::GroundPlane& plane) const
{
    if (roadPlaneEnabled())
    {   // the original's plane: the road polygon under the point; stored normal, first vertex, quantised basis
        const glm::vec3 p = toGame(originViewer);
        TrackQuads::Cursor c = m_quadCursor;
        m_quads->follow(c, p);
        if (c.valid())
        {
            const TrackQuad& q = m_quads->quad(c);
            if (q.normal.y > 0.f && std::fabs(q.v[0].y - p.y) < 20.f)
            {
                for (int i = 0; i < 3; ++i) { plane.normal[i] = plane.geo[i] = q.normal[i]; plane.point[i] = q.v[0][i]; }
                physics::polygonBasis(&q.normal.x, &q.forward.x, plane.basis);
                plane.quad = c.slice * 1024 + c.index;
                return true;
            }
        }
    }
    float y = 0.f; glm::vec3 n(0, 1, 0), org(originViewer.x, 0.f, originViewer.z), geo(0, 1, 0);
    if (m_ground && m_ground->query(originViewer.x, originViewer.z, originViewer.y, 0.9f, y, n, nullptr, &org, &geo)) {}
    else if (m_road) { y = m_road->query(originViewer, m_hint).groundY; org = glm::vec3(originViewer.x, y, originViewer.z); }
    else return false;
    if (n.y < 0.f) n = -n;
    if (m_road && !m_road->empty())
    {   // on the road the original's plane normal is the virtual road slice's up vector (int16 / 32768, found in the FRD block data), not the triangle's normal
        static const int mode = std::getenv("L4S_ROAD_NORMAL") ? std::atoi(std::getenv("L4S_ROAD_NORMAL")) : 0;   // experiment, off: see docs (the 12 byte table is NOT the virtual road)
        const RoadSample rs = m_road->query(originViewer, m_hint);
        if (mode != 0 && rs.lateral < rs.distLeft && -rs.lateral < rs.distRight)
            n = mode == 2 ? rs.up : m_road->point(size_t(rs.index)).up;
    }
    const glm::vec3 ng = toGame(n), pg = toGame(org);
    const glm::vec3 gg = toGame(glm::length(geo) > 0.f ? geo : n);
    for (int i = 0; i < 3; ++i) { plane.normal[i] = ng[i]; plane.point[i] = pg[i]; plane.geo[i] = gg[i]; }
    // off the road polygons: a basis around the plane normal
    plane.quad = -1;
    const glm::vec3 u = glm::normalize(gg), r = glm::normalize(glm::cross(u, std::fabs(u.z) < 0.9f ? glm::vec3(0, 0, 1) : glm::vec3(1, 0, 0))), f = glm::cross(r, u);
    for (int i = 0; i < 3; ++i) { plane.basis[i] = r[i]; plane.basis[3 + i] = u[i]; plane.basis[6 + i] = f[i]; }
    return true;
}

float Nfs3Vehicle::boxGapAt(bool& haveGround, physics::GroundPlane& plane) const
{
    const glm::vec3 origin = toGame(m_originG);
    static const bool useCursor = !std::getenv("L4S_NO_CURSOR");
    if (useCursor && m_cursorValid && !roadPlaneEnabled()) { plane = m_cursorPlane; haveGround = true; }
    else haveGround = groundPlane(origin, plane);
    if (!haveGround) return 100.f;
    float axes[9]; bodyAxes(axes);
    const float pos[3] = {m_originG.x, m_originG.y, m_originG.z};
    return physics::boxGap(plane, pos, axes, m_half);
}

void Nfs3Vehicle::queryGround(physics::CarWorld& world)
{
    // the original's contact: one plane under the car origin and the distance of the body box to it; below 0.6 the car touches
    physics::GroundPlane plane;
    bool have = false;
    const int entrySlice = m_quadCursor.slice;   // car+0x1c as the force tick finds it: the weather test comes before the query moves on
    if (m_quads && !m_quads->empty())
        m_quads->follow(m_quadCursor, m_originG);
    m_underFlags = m_quads && m_quadCursor.valid() ? m_quads->quad(m_quadCursor).flags : 0xc0;   // without a road quad both contact tests run
    m_groundGap = boxGapAt(have, plane);
    m_havePlane = have;
    for (int i = 0; i < 3; ++i) { m_planeNormal[i] = plane.normal[i]; m_planePoint[i] = plane.point[i]; }
    for (int i = 0; i < 9; ++i) m_planeBasis[i] = plane.basis[i];
    m_planeQuad = plane.quad;
    // surface grip: the polygon's type (FRD polyData.flags & 0x3f) indexes the original's grip table; the car's value (car+0x18c) is the one under the origin, the wheels use the polygons found at the end of the previous tick (in the air the car's own)
    {
        const glm::vec3 origin = toGame(m_originG);
        const glm::vec3 left = this->left();
        auto typeAt = [&](const glm::vec3& at) -> int {
            if (!m_ground) return -1;
            float y; glm::vec3 n; int type = -1;
            return m_ground->query(at.x, at.z, origin.y, 0.9f + m_half[1], y, n, &type) ? type : -1;
        };
        // car+0x160 is NOT the polygon type but the weather on the road (0 dry, otherwise the weather unless the car is under a roof)
        world.surface = m_weather != 0 && !(m_quads && m_quads->roofed(entrySlice >= 0 ? entrySlice : m_quadCursor.slice, toGame(origin))) ? m_weather : 0;
        // car+0x18c: the type of the polygon the car is on
        world.gripTick = physics::surfaceGrip(m_quads && m_quadCursor.valid() ? m_quads->quad(m_quadCursor).flags & 0x3f : typeAt(origin));
        const int under = typeAt(origin);
        m_underType = under;
        if (m_ground) { const int k = m_ground->roadKind(origin.x, origin.z, origin.y, 0.9f + m_half[1]); m_roadKind = k >= 0 ? k & 0x1f : 1; m_roadCovered = k >= 0 && (k & 0x20) != 0; }
        if (m_vroad4) m_vroad4->follow(m_slice4, &m_originG[0]);
        for (int i = 0; i < 4; ++i) world.wheelSurfaceGrip[size_t(i)] = physics::surfaceGrip(m_airCounter == 0 && m_wheelType[i] >= 0 ? m_wheelType[i] : under);
    }
    world.flag524 = m_cooldown;
    world.flag184 = 0;
    world.contact = have ? plane.normal[1] : 1.f;   // car+0x134 holds the plane's normal y
    world.airborne = m_groundGap < physics::kTouchDistance ? 0 : uint16_t(1);
    m_sample = m_road ? m_road->query(m_pos, m_hint) : RoadSample{};
    m_hint = m_sample.index;
}

/* a hit of the vroad wall fallback for the damage: the wall lies in direction wallG (game coordinates), the car's speed into it
   stands for the impulse; the contact is the lower corner of the body box leading into the wall */
void Nfs3Vehicle::vroadHit(const glm::vec3& wallG, float speedIn)
{
    const glm::vec3 R0(m_axes[0], m_axes[1], m_axes[2]), R1(m_axes[3], m_axes[4], m_axes[5]), R2(m_axes[6], m_axes[7], m_axes[8]);
    const float sx = glm::dot(R0, wallG) < 0.f ? -1.f : 1.f, sz = glm::dot(R2, wallG) < 0.f ? -1.f : 1.f;
    // kind 0x4xxxx with the side kind of the slice on the wall's side (across >= 0 the right byte +0x51, else +0x50; 0 or >= 8: 4)
    uint32_t side = m_vroad4 ? m_vroad4->sideKind(m_slice4, &wallG[0]) : 4u;
    if (side == 0 || side >= 8) side = 4;
    noteHit(speedIn, m_originG + R0 * (sx * m_half[0]) - R1 * m_half[1] + R2 * (sz * m_half[2]), -wallG, 0x40000u | side);
}

void Nfs3Vehicle::collideWalls()
{
    if (!m_road || m_road->empty())
        return;
    const RoadSample s = m_road->query(m_pos, m_hint);
    m_hint = s.index;
    const float margin = 1.0f;
    if (std::getenv("L4S_WALL_TRACE")) std::printf("WALL %d lateral %.3f distLeft %.3f distRight %.3f idx %d\n", m_ticks, double(s.lateral), double(s.distLeft), double(s.distRight), s.index);
    const glm::vec3 lft = glm::normalize(glm::cross(s.up, s.forward));
    glm::vec3 v = velocity();
    if (s.lateral > s.distLeft - margin)
    {
        m_pos -= lft * (s.lateral - (s.distLeft - margin));
        m_originG = toGame(m_pos + m_up * m_half[1]);
        const float vl = glm::dot(v, lft);
        if (vl > 0.f) { v -= lft * (vl * 1.35f); v *= 1.f - std::min(0.6f, 0.05f * vl); m_state.angularVelocity[1] += 0.012f * vl; m_impact = std::max(m_impact, vl); vroadHit(toGame(lft), vl); }
    }
    else if (s.lateral < -(s.distRight - margin))
    {
        m_pos += lft * (-(s.lateral) - (s.distRight - margin));
        m_originG = toGame(m_pos + m_up * m_half[1]);
        const float vl = glm::dot(v, lft);
        if (vl < 0.f) { v -= lft * (vl * 1.35f); v *= 1.f - std::min(0.6f, -0.05f * vl); m_state.angularVelocity[1] -= 0.012f * -vl; m_impact = std::max(m_impact, -vl); vroadHit(-toGame(lft), -vl); }
    }
    else
        return;
    m_state.velocity[0] = -v.x; m_state.velocity[1] = v.y; m_state.velocity[2] = v.z;
}


/* the body corner deepest behind the plane (below `threshold`; 4 corners at the height of the origin on the ground, 8 in the air) goes into the rigid contact */
bool Nfs3Vehicle::contactDeepest(glm::vec3& pos, glm::vec3& vel, const glm::vec3& n, const glm::vec3& point, float threshold, float& impulse)
{
    static const double air[8][3] = {{-1, -1, 1}, {1, -1, 1}, {1, -1, -1}, {-1, -1, -1}, {-.75, .5, .8}, {.75, .5, .8}, {1, 1, -.8}, {-1, 1, -.8}};   // factors: doubles
    static const double ground[4][3] = {{-1, 0, 1}, {1, 0, 1}, {1, 0, -1}, {-1, 0, -1}};
    const glm::vec3 R0(m_axes[0], m_axes[1], m_axes[2]), R1(m_axes[3], m_axes[4], m_axes[5]), R2(m_axes[6], m_axes[7], m_axes[8]);
    const bool flying = m_airCounter != 0;
    glm::vec3 deepest(0.f);
    float depth = threshold;
    for (int i = 0; i < (flying ? 8 : 4); ++i)
    {
        const double* k = flying ? air[i] : ground[i];
        const float local[3] = {physics::mulK(m_half[0], k[0]), physics::mulK(m_half[1], k[1]), physics::mulK(m_half[2], k[2])};
        float turned[3];
        physics::rowTimes(local, m_axes, turned);
        const glm::vec3 p = glm::vec3(turned[0], turned[1], turned[2]) + pos;
        const float d = glm::dot(p - point, n);
        if (d < depth) { depth = d; deepest = p; }
    }
    if (!(depth < threshold))
        return false;
    physics::ContactBody body;
    body.pos = pos; body.vel = vel;
    body.angVel = glm::vec3(m_state.angularVelocity[0], m_state.angularVelocity[1], m_state.angularVelocity[2]);
    body.mass = m_params.massA; body.invMass = m_params.massA > 0.f ? 1.f / m_params.massA : 0.f;
    body.inertiaScale = std::sqrt(m_half[0] * m_half[0] + m_half[1] * m_half[1] + m_half[2] * m_half[2]);
    body.right = R0; body.up = R1; body.fwd = R2;
    const bool hit = physics::cornerContact(body, deepest, n, point);
    m_deepest = deepest;
    pos = body.pos; vel = body.vel;
    for (int k = 0; k < 3; ++k) m_state.angularVelocity[k] = body.angVel[k];
    impulse = body.impulse;
    return hit;
}

physics::CarBody Nfs3Vehicle::carBody(const glm::vec3& origin) const
{
    physics::CarBody self;
    self.pos = origin;
    self.vel = glm::vec3(m_state.velocity[0], m_state.velocity[1], m_state.velocity[2]);
    self.angVel = glm::vec3(m_state.angularVelocity[0], m_state.angularVelocity[1], m_state.angularVelocity[2]);
    self.mass = m_params.massA; self.invMass = m_params.massA > 0.f ? 1.f / m_params.massA : 0.f;
    self.inertiaScale = std::sqrt(m_half[0] * m_half[0] + m_half[1] * m_half[1] + m_half[2] * m_half[2]);
    self.half = glm::vec3(m_half[0], m_half[1], m_half[2]);
    self.right = glm::vec3(m_axes[0], m_axes[1], m_axes[2]); self.up = glm::vec3(m_axes[3], m_axes[4], m_axes[5]); self.fwd = glm::vec3(m_axes[6], m_axes[7], m_axes[8]);
    return self;
}

void Nfs3Vehicle::absorbCarBody(const physics::CarBody& b, bool tried, bool strong)
{
    m_originG = b.pos;
    for (int k = 0; k < 3; ++k) { m_state.velocity[k] = b.vel[k]; m_state.angularVelocity[k] = b.angVel[k]; }
    if (tried) { m_lastImpulse = b.impulse; m_impact = std::max(m_impact, std::fabs(b.impulse)); }
    if (strong) ++m_airCounter;
}

void Nfs3Vehicle::noteHit(float impulse, const glm::vec3& point, const glm::vec3& normal, uint32_t kind)
{
    if (!(impulse > m_hit.strength)) return;
    m_hit.strength = impulse; m_hit.point = point; m_hit.normal = normal; m_hit.kind = kind;
}

/* car_damage_update (called from the car tick after the collisions): the hit strength k grows a part's damage d by k * c * 0.2 when k * c > d * 0.2, clamped to 0..1.
   Hits above 5 grow the body (c = 0.00625). The contact point in the car's frame picks a quadrant; there a normal across the car (|nx| > 0.5) and a
   contact below the centre (y < 0) grow the quadrant's panel (c = 0.0238095) and the part behind it (c = 0.0285714); a normal along the car grows the
   engine (c = 0.00714286): front hits (nz < -0.5) for a front engine, rear hits (nz > 0.5) for a rear one. Not ported: the extra kind 0x10000, the
   skip for human cars in state 3/4 (car+0x2ac), the damage option (off unless enabled by the caller). */
void Nfs3Vehicle::applyDamage(const glm::vec3& originG)
{
    const Hit h = m_hit;
    m_hit = Hit{};
    if (h.strength > 5.f && m_hitEffects.size() < 64) m_hitEffects.push_back({h.kind, h.strength, h.point, m_ticks});   // (after the damage)
    if (!m_damageOn || !(h.strength > 0.f)) return;
    auto grow = [&](int part, float c) {
        float& d = m_damage[size_t(part)];
        if (!(h.strength * c > d * 0.2f)) return;
        d = std::min(1.f, std::max(0.f, d + h.strength * c * 0.2f));
    };
    const glm::vec3 R0(m_axes[0], m_axes[1], m_axes[2]), R1(m_axes[3], m_axes[4], m_axes[5]), R2(m_axes[6], m_axes[7], m_axes[8]);
    const glm::vec3 d = h.point - originG;
    const glm::vec3 p(glm::dot(d, R0), glm::dot(d, R1), glm::dot(d, R2));
    glm::vec3 n(glm::dot(h.normal, R0), glm::dot(h.normal, R1), glm::dot(h.normal, R2));
    if (glm::dot(n, -p) < 0.f) n = -n;   // towards the car's centre
    if (glm::length(n) > 0.f) n = glm::normalize(n);
    if (h.strength > 5.f) grow(8, 0.00625f);
    const bool front = p.z > 0.f, left = p.x < 0.f;
    const int quadrant = front ? (left ? 0 : 1) : (left ? 3 : 2);
    const bool across = quadrant == 0 || quadrant == 3 ? n.x > 0.5f : n.x < -0.5f;
    if (across && p.y < 0.f) { grow(quadrant, 0.0238095f); grow(quadrant + 4, 0.0285714f); }
    if (front ? (n.z < -0.5f && !m_rearEngine) : (n.z > 0.5f && m_rearEngine)) grow(9, 0.00714286f);
    if (std::getenv("L4S_DAMAGE_TRACE"))   // L4S_DAMAGE_TRACE: one line per damaging hit
        std::printf("DAMAGE %d k %.2f at %.2f %.2f %.2f n %.2f %.2f %.2f | %.3f %.3f %.3f %.3f %.3f %.3f %.3f %.3f body %.3f engine %.3f\n", m_ticks, double(h.strength), double(p.x), double(p.y), double(p.z), double(n.x), double(n.y), double(n.z),
            double(m_damage[0]), double(m_damage[1]), double(m_damage[2]), double(m_damage[3]), double(m_damage[4]), double(m_damage[5]), double(m_damage[6]), double(m_damage[7]), double(m_damage[8]), double(m_damage[9]));
    m_params.bodyDamage = m_damage[8];
    for (int i = 0; i < 4; ++i) m_params.wheelDamage[i] = m_damage[size_t(4 + i)];
}

bool Nfs3Vehicle::flatUpright() const
{
    return m_airCounter == 0 && (m_havePlane ? physics::dotX(m_planeNormal, m_axes + 3) : 1.f) > 0.9f;
}

void Nfs3Vehicle::setFlatTyres(uint32_t bits, int ticks)
{
    const uint32_t fresh = bits & ~m_flat;
    m_flat = bits & 0xf;
    m_flatTicks = ticks;
    if (!fresh || !m_damageOn) return;
    for (int w = 0; w < 4; ++w)
        if (fresh & (1u << w)) m_damage[size_t(4 + w)] = std::max(m_damage[size_t(4 + w)], 0.8f);
    for (int i = 0; i < 4; ++i) m_params.wheelDamage[i] = m_damage[size_t(4 + i)];
}

/* the flat tyres' effects of one tick: (upright > 0.9, on the ground, the first 3 ticks: type 0xd at each flat wheel, the
   puncture sound on tick 1) and per flat wheel (upright >= 0.9, on the ground): speed > 5 smoke (6), > 20 type 9, > 10 the
   spark shower at speed / 2 from the wheel and the rim's sound (kind 5 id 0x14) */
void Nfs3Vehicle::flatTyreTick()
{
    if (!m_flat || m_airCounter != 0) return;
    const float up = m_havePlane ? physics::dotX(m_planeNormal, m_axes + 3) : 1.f;   // car+0x80
    const float speed = glm::length(glm::vec3(m_state.velocity[0], m_state.velocity[1], m_state.velocity[2]));   // car+0x19c
    if (up > 0.9f && m_flatTicks < 3)
    {
        if (m_flatTicks == 1) m_flatSound.pop = true;
        for (int w = 0; w < 4; ++w) if ((m_flat & (1u << w)) && m_emits.size() < 256) m_emits.push_back({w, 0xd, m_ticks, m_speedB8});
    }
    if (!(up >= 0.9f)) return;
    for (int w = 0; w < 4; ++w)
    {
        if (!(m_flat & (1u << w)) || m_emits.size() >= 250) continue;
        if (speed > 5.f) m_emits.push_back({w, 6, m_ticks, m_speedB8});
        if (speed > 20.f) m_emits.push_back({w, 9, m_ticks, m_speedB8});
        if (speed > 10.f) { m_emits.push_back({w, -1, m_ticks, speed * 0.5f}); ++m_flatSound.scrape; }   // type -1: the spark shower, speed = its strength
    }
}

void Nfs3Vehicle::carContacts(glm::vec3& originG)
{
    for (Nfs3Vehicle* e : m_earlier)   // this car is the later one (a): it tests against the cars before it
    {
        if (!e->m_active) continue;
        physics::CarBody a = carBody(originG), b = e->carBody(e->m_originG);
        if (!physics::carsNear(a, b)) continue;
        const physics::PairResult r = physics::collideCars(a, b);
        if (!r.touched) continue;
        originG = a.pos;
        for (int k = 0; k < 3; ++k) { m_state.velocity[k] = a.vel[k]; m_state.angularVelocity[k] = a.angVel[k]; }
        if (r.a.tried) { m_lastImpulse = a.impulse; m_impact = std::max(m_impact, std::fabs(a.impulse)); }
        if (r.a.hit) { m_lastHitCar = e; noteHit(std::fabs(a.impulse), r.contact.point, r.contact.normal, 0x50000u); }
        if (r.a.strong) ++m_airCounter;
        e->absorbCarBody(b, r.b.tried, r.b.strong);
        if (r.b.hit) { e->m_lastHitCar = this; e->noteHit(std::fabs(b.impulse), r.contact.point, r.contact.normal, 0x50000u); }
    }
    for (physics::CarBody other : m_carContacts)
    {
        physics::CarBody self;
        self.pos = originG;
        self.vel = glm::vec3(m_state.velocity[0], m_state.velocity[1], m_state.velocity[2]);
        self.angVel = glm::vec3(m_state.angularVelocity[0], m_state.angularVelocity[1], m_state.angularVelocity[2]);
        self.mass = m_params.massA; self.invMass = m_params.massA > 0.f ? 1.f / m_params.massA : 0.f;
        self.inertiaScale = std::sqrt(m_half[0] * m_half[0] + m_half[1] * m_half[1] + m_half[2] * m_half[2]);
        self.half = glm::vec3(m_half[0], m_half[1], m_half[2]);
        self.right = glm::vec3(m_axes[0], m_axes[1], m_axes[2]); self.up = glm::vec3(m_axes[3], m_axes[4], m_axes[5]); self.fwd = glm::vec3(m_axes[6], m_axes[7], m_axes[8]);
        if (!physics::carsNear(other, self)) continue;
        const physics::PairResult r = physics::collideCars(other, self);   // we are the earlier car: b
        if (!r.touched) continue;
        originG = self.pos;
        for (int k = 0; k < 3; ++k) { m_state.velocity[k] = self.vel[k]; m_state.angularVelocity[k] = self.angVel[k]; }
        if (r.b.tried) { m_lastImpulse = self.impulse; m_impact = std::max(m_impact, std::fabs(self.impulse)); }
        if (r.b.hit) noteHit(std::fabs(self.impulse), r.contact.point, r.contact.normal, 0x50000u);
        if (r.b.strong) ++m_airCounter;
    }
    m_carContacts.clear();
}

void Nfs3Vehicle::ceilingContact(glm::vec3& originG, glm::vec3& vel)
{
    if (!m_quads || !m_quadCursor.valid() || !(m_planeNormal[1] > 0.1f) || !m_quads->roofed(m_quadCursor.slice, originG))
        return;
    const float height = m_quads->slice(m_quadCursor.slice).ceiling;
    const glm::vec3 n(m_planeNormal[0], m_planeNormal[1], m_planeNormal[2]), p(m_planePoint[0], m_planePoint[1], m_planePoint[2]);
    const float ground = p.y - (n.x * (originG.x - p.x) + n.z * (originG.z - p.z)) / n.y;   // car+0x158
    if (!(ground + height < originG.y))
        return;
    float impulse = 0.f;
    if (contactDeepest(originG, vel, -n, p + glm::vec3(0.f, height, 0.f), 0.f, impulse)) { m_impact = std::max(m_impact, std::fabs(impulse)); m_lastImpulse = impulse; }
    for (int k = 0; k < 3; ++k) m_state.angularVelocity[k] = std::min(2.4f, std::max(-2.4f, m_state.angularVelocity[k]));
}

void Nfs3Vehicle::objectContact(glm::vec3& originG)
{
    if (!m_quads)
        return;
    // NFS4 tracks (no road quads yet): the block from the virtual road (8 points per block), its neighbours too (no cursor of the original)
    const bool byRoad = m_quads->empty();
    if (!byRoad && !m_quadCursor.valid())
        return;
    const int block = byRoad ? m_hint / 8 : m_quadCursor.slice / 8;
    std::vector<const TrackObject*> list;
    for (const TrackObject& o : m_quads->objects())
        if (byRoad ? std::abs(o.block - block) <= 1 : o.block == block) list.push_back(&o);
    if (m_movingObjects) for (const TrackObject& o : *m_movingObjects) list.push_back(&o);
    for (const TrackObject* op : list)
    {
        const TrackObject& o = *op;
        const glm::vec3 centre(o.pos.x, 0.f, o.pos.z);
        const float dx = std::fabs(o.pos.x - originG.x), dz = std::fabs(o.pos.z - originG.z);
        const float distance = std::max(dx, dz) + 0.25f * std::min(dx, dz);
        const float bodyRadius = std::sqrt(m_half[0] * m_half[0] + m_half[1] * m_half[1] + m_half[2] * m_half[2]);
        if (!(o.radius + bodyRadius > distance) || !(o.radius * 2.f > m_groundGap))
            continue;
        const glm::vec3 R0(m_axes[0], m_axes[1], m_axes[2]), R1(m_axes[3], m_axes[4], m_axes[5]), R2(m_axes[6], m_axes[7], m_axes[8]);
        const glm::vec3 d(o.pos.x - originG.x, 0.f, o.pos.z - originG.z);
        if (std::fabs(glm::dot(d, R0)) > m_half[0] + o.radius || std::fabs(glm::dot(d, R2)) > m_half[2] + o.radius)
            continue;
        const bool knocked = std::any_of(m_knocked.begin(), m_knocked.end(), [&](const Knock& k) { return k.id == o.id; });
        if (o.type == 2)
        {   // for the human car the first hit knocks the object over without slowing the car; afterwards it is gone
            if (!knocked)
            {
                const float vx = m_state.velocity[0], vz = m_state.velocity[2];
                const int heading = int(std::floor(std::atan2(double(std::nearbyint(vx * 65536.f)), double(std::nearbyint(vz * 65536.f))) * (128.0 / 3.14159265358979323846)));
                m_knocked.push_back({o.id, m_ticks, std::nearbyint(std::fabs(vx) + std::fabs(vz)) < 25.f ? 2 : 3, int(int8_t(uint8_t(heading & 255)))});
                if (std::getenv("L4S_WALL_TRACE")) std::printf("OBJKNOCK %d object %d radius %.2f at %.2f %.2f %.2f\n", m_ticks, o.id, double(o.radius), double(o.pos.x), double(o.pos.y), double(o.pos.z));
                m_impact = std::max(m_impact, 15.f);
            }
            continue;
        }
        if (o.type == 3) { if (m_speedB8 > 2.f) m_impact = std::max(m_impact, 15.f); continue; }
        // solid: a plane touching the object's circle, facing the car; takes the corner deepest behind it
        glm::vec3 n(originG.x - o.pos.x, 0.f, originG.z - o.pos.z);
        if (glm::length(n) < 1e-6f)
            continue;
        n = glm::normalize(n);
        const glm::vec3 point = centre + n * o.radius;
        glm::vec3 vel(m_state.velocity[0], m_state.velocity[1], m_state.velocity[2]);
        float impulse = 0.f;
        const bool hit = contactDeepest(originG, vel, n, point, 0.f, impulse);
        for (int k = 0; k < 3; ++k) m_state.velocity[k] = vel[k];
        if (hit) { m_impact = std::max(m_impact, 0.5f * std::fabs(impulse)); m_lastImpulse = impulse; noteHit(0.5f * std::fabs(impulse), m_deepest, n, 0x60000u); }   // car_damage_update scales object hits (0x6xxxx) by 0.5
        if (hit && !m_human && m_hitReaction) m_hitReaction(0, impulse, nullptr, nullptr);   // computer cars (flag 2) back up when slow
        if (std::getenv("L4S_WALL_TRACE")) std::printf("OBJHIT %d object %d type %d radius %.2f at %.2f %.2f %.2f impulse %.3f\n", m_ticks, o.id, int(o.type), double(o.radius), double(o.pos.x), double(o.pos.y), double(o.pos.z), double(impulse));
    }
}

bool Nfs3Vehicle::wallContact(glm::vec3& originG)
{
    if (!m_quads || m_quads->empty())
        return false;
    m_quads->follow(m_quadCursor, originG);
    // the pose of the next tick: the axes turned by w / 32 (no re-orthonormalisation here)
    float predicted[9];
    {
        const float ang[3] = {m_state.angularVelocity[0] * kDt, m_state.angularVelocity[1] * kDt, m_state.angularVelocity[2] * kDt};
        float r[9];
        if (rotation(ang, r)) physics::matMul(m_axes, r, predicted);
        else std::copy(m_axes, m_axes + 9, predicted);
    }
    const float X = m_half[0], Y = m_half[1], Z = m_half[2];
    // the box corners: four at the height of the origin on the ground, the eight box corners in the air
    static const float g4[4][3] = {{-1, 0, 1}, {1, 0, 1}, {1, 0, -1}, {-1, 0, -1}};
    static const float a8[8][3] = {{-1, 1, 1}, {1, 1, 1}, {1, 1, -1}, {-1, 1, -1}, {-1, -1, 1}, {1, -1, 1}, {1, -1, -1}, {-1, -1, -1}};
    const bool air = m_airCounter != 0;
    const int count = air ? 8 : 4;
    physics::ContactBody body;
    body.inertiaScale = std::sqrt(m_half[0] * m_half[0] + m_half[1] * m_half[1] + m_half[2] * m_half[2]);   // car+0x120: radius of the body box
    body.pos = originG;
    body.vel = glm::vec3(m_state.velocity[0], m_state.velocity[1], m_state.velocity[2]);
    body.angVel = glm::vec3(m_state.angularVelocity[0], m_state.angularVelocity[1], m_state.angularVelocity[2]);
    body.mass = m_params.massA; body.invMass = m_params.massA > 0.f ? 1.f / m_params.massA : 0.f;
    body.right = glm::vec3(m_axes[0], m_axes[1], m_axes[2]); body.up = glm::vec3(m_axes[3], m_axes[4], m_axes[5]); body.fwd = glm::vec3(m_axes[6], m_axes[7], m_axes[8]);
    const glm::vec3 step = body.vel * kDt;   // only for the query: looks up the polygon at corner + v / 32 but hands the unshifted corner to
    const glm::vec3 base = originG;   // the corners are built once, before the loop
    for (int i = 0; i < count; ++i)
    {
        const float* c = air ? a8[i] : g4[i];
        const float local[3] = {c[0] * X, c[1] * Y, c[2] * Z};
        float turned[3];
        physics::rowTimes(local, predicted, turned);
        const glm::vec3 world = glm::vec3(turned[0], turned[1], turned[2]) + base;
        TrackQuads::Wall wall;
        if (!m_quads->wall(m_quadCursor, originG, air, world + step, wall)) continue;
        const bool hit = physics::cornerContact(body, world, wall.normal, wall.point);
        originG = body.pos;   // a corner behind the wall pushes the car out even when it already moves away (no impulse):, then the next corner
        if (hit)
        {
            if (std::getenv("L4S_WALL_TRACE")) std::printf("WALLHIT %d corner %d air %d slice %d quad %d at %.3f %.3f %.3f n %.3f %.3f %.3f point %.3f %.3f %.3f v %.3f %.3f %.3f -> %.3f %.3f %.3f imp %.3f\n", m_ticks, i, int(air), m_quadCursor.slice, m_quadCursor.index,
                double(world.x), double(world.y), double(world.z), double(wall.normal.x), double(wall.normal.y), double(wall.normal.z), double(wall.point.x), double(wall.point.y), double(wall.point.z),
                double(m_state.velocity[0]), double(m_state.velocity[1]), double(m_state.velocity[2]), double(body.vel.x), double(body.vel.y), double(body.vel.z), double(body.impulse));
            for (int k = 0; k < 3; ++k) { m_state.velocity[k] = body.vel[k]; m_state.angularVelocity[k] = body.angVel[k]; }
            m_impact = std::max(m_impact, std::fabs(body.impulse));
            m_lastImpulse = body.impulse;
            noteHit(std::fabs(body.impulse), world, wall.normal, 0x30000u | uint32_t(m_roadKind));   // kind 0x3xxxx, contact corner car+0x1bc, wall normal car+0x1b0
            if (!m_human && m_hitReaction) m_hitReaction(1, body.impulse, nullptr, &wall.normal.x);   // computer cars back up from a wall ahead
            return true;
        }
    }
    return false;
}

void Nfs3Vehicle::roadLimit(glm::vec3& originG) const
{
    if (!m_quads || m_quads->empty())
        return;
    static const float box[8][3] = {{-1, 1, 1}, {1, 1, 1}, {1, 1, -1}, {-1, 1, -1}, {-1, -1, 1}, {1, -1, 1}, {1, -1, -1}, {-1, -1, -1}};
    glm::vec3 corners[8];
    for (int i = 0; i < 8; ++i)   // the box corners at the current pose
    {
        const float local[3] = {box[i][0] * m_half[0], box[i][1] * m_half[1], box[i][2] * m_half[2]};
        float turned[3];
        physics::rowTimes(local, m_axes, turned);
        corners[i] = glm::vec3(turned[0], turned[1], turned[2]) + originG;
    }
    const glm::vec3 shift = m_quads->limitShift(m_quadCursor, corners, 8);
    if (shift != glm::vec3(0.f) && std::getenv("L4S_WALL_TRACE"))
        std::printf("LIMIT %d slice %d quad %d pos %.3f %.3f %.3f shift %.4f %.4f %.4f\n", m_ticks, m_quadCursor.slice, m_quadCursor.index, double(originG.x), double(originG.y), double(originG.z), double(shift.x), double(shift.y), double(shift.z));
    originG += shift;
}

/* after a wall hit and on the ground contacts of a flight the local velocity is taken again from the world velocity and the clutch and slide values are cleared (the engine speed part of the function is dead code) */
void Nfs3Vehicle::settleDrive(const glm::vec3& vel)
{
    const float* M = m_state.matrix;
    m_state.localVelocity[0] = M[0] * vel.x + M[1] * vel.y + M[2] * vel.z;
    m_state.localVelocity[2] = M[6] * vel.x + M[7] * vel.y + M[8] * vel.z;
    m_state.engine.clutchSlip = 0;
    m_state.slipRatio = m_state.slideFront = m_state.slideRear = 0.f;
}

void Nfs3Vehicle::landing(glm::vec3& originG, glm::vec3& vel, const glm::vec3& n, float nDotUp)
{
    m_quads->follow(m_quadCursor, originG);
    const float approach = glm::dot(vel, n);
    bool hit = false;
    float largest = 0.f;
    if (approach < 0.f)
    {   // four bottom corners and four points of the roof; every one that is behind the plane of the polygon under it gets its own impulse
        static const double pts[8][3] = {{-1, -1, 1}, {1, -1, 1}, {1, -1, -1}, {-1, -1, -1}, {-.75, .5, .8}, {.75, .5, .8}, {1, 1, -.8}, {-1, 1, -.8}};   // factors: doubles
        const glm::vec3 R0(m_axes[0], m_axes[1], m_axes[2]), R1(m_axes[3], m_axes[4], m_axes[5]), R2(m_axes[6], m_axes[7], m_axes[8]);
        physics::ContactBody body;
        body.inertiaScale = std::sqrt(m_half[0] * m_half[0] + m_half[1] * m_half[1] + m_half[2] * m_half[2]);   // car+0x120: radius of the body box
        body.pos = originG; body.vel = vel;
        body.angVel = glm::vec3(m_state.angularVelocity[0], m_state.angularVelocity[1], m_state.angularVelocity[2]);
        body.mass = m_params.massA; body.invMass = m_params.massA > 0.f ? 1.f / m_params.massA : 0.f;
        body.right = R0; body.up = R1; body.fwd = R2;
        for (const auto& c : pts)
        {
            const float local[3] = {physics::mulK(m_half[0], c[0]), physics::mulK(m_half[1], c[1]), physics::mulK(m_half[2], c[2])};
            float turned[3];
            physics::rowTimes(local, m_axes, turned);   // turned by the axes, then moved to the origin
            const glm::vec3 p = glm::vec3(turned[0], turned[1], turned[2]) + body.pos;
            const TrackQuads::Query at = m_quads->query(m_quadCursor, p);   // the same query as for the walls, from a fresh copy of the car's; a clamped point is skipped
            const TrackQuad* q = at.found && !at.clamped ? &m_quads->quad(at.at) : nullptr;
            if (!q || (q->flags & 0x3f) == 0 || (q->flags & 0x3f) == 14 || !(glm::dot(p - q->v[0], q->normal) < 0.f))
                continue;
            if (physics::cornerContact(body, p, q->normal, q->v[0])) { hit = true; largest = std::max(largest, body.impulse); }
            if (std::getenv("L4S_WALL_TRACE")) std::printf("LANDHIT %d point %.3f %.3f %.3f n %.4f %.4f %.4f v %.3f %.3f %.3f\n", m_ticks, double(p.x), double(p.y), double(p.z), double(q->normal.x), double(q->normal.y), double(q->normal.z), double(body.vel.x), double(body.vel.y), double(body.vel.z));
        }
        originG = body.pos;   // pushes the car out even when it applies no impulse
        vel = body.vel;
        for (int k = 0; k < 3; ++k) m_state.angularVelocity[k] = body.angVel[k];
    }
    if (hit)
    {
        m_groundGap = 0.f;
        m_impact = std::max(m_impact, std::fabs(largest));
        if (double(nDotUp) > 0.9)
        {   // an upright car: the velocity goes into the basis of the polygon (car+0x124), its up component is scaled, and comes back through the same (quantised) rows; the rotation is scaled too
            const float f = 0.6f;   // 0.5 + clamp(0.1 * perf+0x2e0 (carp item 64 by layout, 1.0 in all 16 cars) * driver+0x50, 0, 0.2): fixed here, wrong for tuned data
            float transposed[9], local[3];
            for (int r = 0; r < 3; ++r)
                for (int k = 0; k < 3; ++k) transposed[3 * r + k] = m_planeBasis[3 * k + r];
            physics::rowTimes(&vel.x, transposed, local);
            local[1] *= f;
            physics::rowTimes(local, m_planeBasis, &vel.x);
            for (int k = 0; k < 3; ++k) m_state.angularVelocity[k] *= f;
        }
    }
    // the flight ends when the car is calm, upright (|n.up| > 0.9) and does not leave the plane any more; until then there is no push-out and no pitch/roll servo
    const glm::vec3 w(m_state.angularVelocity[0], m_state.angularVelocity[1], m_state.angularVelocity[2]);
    if (!(glm::dot(vel, n) < 0.5f))
        return;
    if (std::fabs(w.x) < 0.6f && std::fabs(w.y) < 0.6f && std::fabs(w.z) < 0.6f && std::fabs(nDotUp) > 0.9f && m_groundGap <= 0.f)
        m_airCounter = 0;
    else if (nDotUp > 0.9f)
        m_state.slideFront = m_state.slideRear = 5.f * w.y;   // car+0x5c0 / 0x5c4: still unsettled
}

void Nfs3Vehicle::resetCheck(glm::vec3& originG, float nDotUp)
{
    if (!m_quads || m_quads->empty() || !m_quadCursor.valid())
        return;
    const int surface = m_quads->quad(m_quadCursor).flags & 0x3f;       // car+0x18c
    const bool offRoad = surface == 0 || surface == 14;
    if (m_resetTimer <= 0)
    {
        // arming looks at the plane of THIS tick (a fresh dot product), the counting below at car+0x10c
        if (physics::dotX(m_planeNormal, m_axes + 3) < 0.75f || offRoad)
            m_resetTimer = 700;                                         // human car
        return;
    }
    if (nDotUp < 0.1f || !m_human) --m_resetTimer;   // a computer car counts down on every tick
    if (offRoad) m_resetTimer -= 2;
    if (m_groundGap < 5.f && m_airCounter == 0 && nDotUp < 0.5f)
        for (int k = 0; k < 3; ++k) m_state.angularVelocity[k] -= m_state.angularVelocity[k] * 0.015625f;
    if (std::fabs(m_state.velocity[1]) + m_speedB8 < 1.f && m_airCounter == 0) m_resetTimer -= 8;
    if (m_human && m_state.pedalGear.controls.throttleTarget > 200 && nDotUp < 0.1f) --m_resetTimer;
    if (m_resetTimer > 0)
        return;
    m_resetTimer = 0;
    // an upright, calm car on the road stays where it is; the others go five slices ahead, 1.5 m above the road point, aligned with the road and at rest
    if (nDotUp > 0.75f && m_state.angularVelocity[0] < 1.f && m_state.angularVelocity[2] < 1.f && !offRoad && m_airCounter <= 5 && m_groundGap < 0.6f)
        return;
    placeOnRoad(originG);
}

void Nfs3Vehicle::placeOnRoad(glm::vec3& originG)
{
    const int count = m_quads->sliceCount();
    const int target = (m_quadCursor.slice + 5) % count;
    placeOnSlice(originG, target, glm::vec3(0.f), false);
    originG.y += m_quads->roofed(target, originG) ? 0.75f : 1.5f;   // lifts it by 1.5, halved under a roof
    m_airCounter = 1;
}

void Nfs3Vehicle::placeAt(int slice, const glm::vec3& offset, bool backwards)
{
    if (!m_quads || m_quads->empty()) return;
    glm::vec3 originG = m_originG;
    placeOnSlice(originG, slice % m_quads->sliceCount(), offset, backwards);
    viewFromAxes();
    m_originG = originG;
    m_pos = toGame(originG) - m_up * m_half[1];
}

void Nfs3Vehicle::placeOnSlice(glm::vec3& originG, int target, const glm::vec3& offset, bool backwards)
{
    m_underFlags = 1;   // a car put back on the road tests neither walls nor objects until its next road query
    const TrackSlice& sl = m_quads->slice(target);
    {   // the offset is given in the slice's frame (its three vectors normalised)
        auto unit = [](const glm::vec3& v) { const float l = glm::length(v); return l > 0.f ? v / l : v; };
        originG = sl.centre + unit(sl.right) * offset.x + unit(sl.up) * offset.y + unit(sl.forward) * offset.z;
    }
    {   // the query record is initialised for the slice with no quad index (+0x70 = -1), the search starts at the middle lane
        const TrackQuads::Query at = m_quads->query({target, -1}, originG);
        m_quadCursor = at.found ? at.at : TrackQuads::Cursor{target, 0};
        if (!at.found) m_quads->follow(m_quadCursor, originG);
    }
    const TrackQuad& q = m_quads->quad(m_quadCursor);
    physics::polygonBasis(&q.normal.x, &q.forward.x, m_axes);           // aligned with the polygon under the car
    if (backwards)   // the right and forward rows turned round
        for (int i : {0, 1, 2, 6, 7, 8}) m_axes[i] = -m_axes[i];
    {   // the car is set onto the polygon's plane (the height of the road point minus the box gap there)
        m_originG = originG;
        m_cursorValid = false;
        bool have = false;
        physics::GroundPlane plane;
        const float gap = boxGapAt(have, plane);
        if (have)
        {
            originG.y -= gap;
            for (int i = 0; i < 3; ++i) { m_planeNormal[i] = plane.normal[i]; m_planePoint[i] = plane.point[i]; }
            for (int i = 0; i < 9; ++i) m_planeBasis[i] = plane.basis[i];
            m_planeQuad = plane.quad;
        }
        m_havePlane = have;
        m_groundGap = 0.f;
    }
    // + car_reset_drivetrain: the motion and a part of the drivetrain state are cleared; pedals, engine speed and tyre state stay
    for (int k = 0; k < 3; ++k)
        m_state.velocity[k] = m_state.angularVelocity[k] = m_state.localVelocity[k] = m_state.localAngular[k] = m_state.force[k] = m_state.acceleration[k] = m_state.angularAcceleration[k] = 0.f;
    m_state.slipRatio = m_state.slideFront = m_state.slideRear = 0.f;
    m_state.engine.clutchSlip = 0;
    m_state.carState = 0;
    m_state.pedalGear.selector.state = m_state.pedalGear.selector.requested = physics::GearNeutral + 1;   // first gear
    m_state.pedalGear.selector.pending = 0;
    setRows(m_state, glm::vec3(m_axes[0], m_axes[1], m_axes[2]), glm::vec3(m_axes[3], m_axes[4], m_axes[5]), glm::vec3(m_axes[6], m_axes[7], m_axes[8]));
    m_airCounter = 0;
}

bool Nfs3Vehicle::userReset()
{
    if (m_cooldown != 0 || !m_quads || m_quads->empty() || !m_quadCursor.valid())
        return false;
    glm::vec3 originG = m_originG;
    placeOnRoad(originG);
    viewFromAxes();
    m_originG = originG;
    m_pos = toGame(originG) - m_up * m_half[1];
    m_cooldown = 32;
    return true;
}

void Nfs3Vehicle::tumble(const glm::vec3& n, float nDotUp)
{
    // no pedals, gears or tyres: the engine runs down towards idle and, close to the ground, the car slides on its body
    m_state.engine.rpm = std::max(m_params.pedalGear.selector.idleRpm, m_state.engine.rpm - 500);
    m_state.engine.clutchSlip = 0; m_state.slipRatio = m_state.slideFront = m_state.slideRear = 0.f;
    if (!(m_groundGap <= 0.2f) || !(n.y >= 0.5f))
        return;
    const float u = std::fabs(nDotUp), r = std::fabs(glm::dot(n, glm::vec3(m_axes[0], m_axes[1], m_axes[2]))), f = std::fabs(glm::dot(n, glm::vec3(m_axes[6], m_axes[7], m_axes[8])));
    float slide = 0.94f, spin = 0.98f;
    if (m_airCounter != 0)
    {
        if (!(u + r > 0.9f || u + f > 0.9f || r + f > 0.9f))
            return;
        slide = 0.98f; spin = 0.998f;
    }
    glm::vec3 v(m_state.velocity[0], m_state.velocity[1], m_state.velocity[2]), w(m_state.angularVelocity[0], m_state.angularVelocity[1], m_state.angularVelocity[2]);
    const glm::vec3 vn = n * glm::dot(n, v), wn = n * glm::dot(n, w);
    v = (v - vn) * slide + vn;     // the velocity in the plane is reduced
    w = (w - wn) + wn * spin;      // and the rotation about the plane normal
    for (int i = 0; i < 3; ++i) { m_state.velocity[i] = v[i]; m_state.angularVelocity[i] = w[i]; }
}

/* the road polygon under each wheel, one tick ahead: the car position + v / 32 + 0.75 of the half width, the bottom of the box and 0.5 of the half length along the body axes.
 * Wheel order as in the original: front left, front right, rear right, rear left (axis 0 points right). */
void Nfs3Vehicle::wheelQueries(const glm::vec3& originG)
{
    static const float at[4][2] = {{-.75f, .5f}, {.75f, .5f}, {.75f, -.5f}, {-.75f, -.5f}};
    const glm::vec3 R0(m_axes[0], m_axes[1], m_axes[2]), R1(m_axes[3], m_axes[4], m_axes[5]), R2(m_axes[6], m_axes[7], m_axes[8]);
    const glm::vec3 base = originG + glm::vec3(m_state.velocity[0], m_state.velocity[1], m_state.velocity[2]) * kDt - R1 * m_half[1];
    for (int i = 0; i < 4; ++i)
    {
        m_wheelType[i] = -1;
        const glm::vec3 p = base + R0 * (at[i][0] * m_half[0]) + R2 * (at[i][1] * m_half[2]);
        if (m_surf4 && m_ground)
        {   // NFS4: the road kind of the polygon under the wheel
            const glm::vec3 pv = toGame(p);
            const int k = m_ground->roadKind(pv.x, pv.z, pv.y, 0.9f);
            m_wheelKind[i] = k >= 0 ? (k & 0x1f) : 1;
        }
        if (!m_quads || !m_quadCursor.valid())
            continue;
        const TrackQuads::Query q = m_quads->query(m_quadCursor, p);
        if (q.found)
            m_wheelType[i] = m_quads->quad(q.at).flags & 0x3f;
        if (std::getenv("L4S_WHEEL_TRACE"))
            std::printf("WHEEL %d w %d point %.5f %.5f %.5f slice %d quad %d type %d\n", m_ticks, i, double(p.x), double(p.y), double(p.z), q.at.slice, q.at.index, m_wheelType[i]);
    }
}

void Nfs3Vehicle::tick(const VehicleInput& in)
{
    if (m_beforeTick) m_beforeTick();
    if (!m_active) return;   // hidden (car+0x89 == 0): the car's tasks do nothing
    bool resetNow = false;
    using namespace physics;
    m_prevPos = m_pos; m_prevForward = m_forward; m_prevUp = m_up;
    PedalGearState& pg = m_state.pedalGear;
    // the input task: the gear request from the buttons (automatic, manual), then the user reset
    {
        const int state = pg.selector.state;
        int request = state;
        if (m_manual)
        {
            if (m_gearUp) { if (state < m_params.pedalGear.gearCount - 1) request = state + 1; }
            else if (m_gearDown && state > 0) request = state - 1;
        }
        else if (m_gearUp) { if (state == 0) request = 1; else if (state == 1) request = 2; }
        else if (m_gearDown) { if (state == 1) request = 0; else if (state > 1) request = 1; }
        pg.selector.requested = uint8_t(request);
        if (m_userReset) resetNow = userReset();
        m_gearUp = m_gearDown = m_userReset = false;
    }
    pg.controls.throttleTarget = uint8_t(std::lround(255.f * std::min(1.f, std::max(0.f, in.throttle))));
    pg.controls.brakeTarget = uint8_t(std::lround(255.f * std::min(1.f, std::max(0.f, in.brake))));
    pg.controls.steerTarget = int(std::lround(-127.f * std::min(128.f / 127.f, std::max(-1.f, in.steer))));   // the original's positive steering turns right; its range is -128..127
    pg.overRev = in.handbrake > 0.5f ? 1 : 0;   // car+0x50d, the handbrake flag: the input task writes it every tick from button bit 4; engine and gear code may set it again within the tick
    m_params.tick = m_tickBase + m_tickStep * m_ticks;
    m_params.pedalGear.tick = m_params.tick;
    m_params.pedalGear.wrecked = m_finished;   // car state 3 (the original uses it for the finished car): neutral, full brake, damped motion
    // the frame car+0x190 is built at the END of the original's tick, before the next tick looks up its polygon: it uses the plane of the previous tick
    const bool framePlaneOld = m_havePlane;
    const glm::vec3 frameNormalOld(m_planeNormal[0], m_planeNormal[1], m_planeNormal[2]);
    queryGround(m_world);
    const bool frameHasPlane = framePlaneOld ? true : m_havePlane;
    const glm::vec3 frameNormal = framePlaneOld ? frameNormalOld : glm::vec3(m_planeNormal[0], m_planeNormal[1], m_planeNormal[2]);
    // the physics frame car+0x190 (the branch for the human car, flag 4): the up row is the ground normal car+0x130, always; forward = right x n, right = n x forward. When the body is
    // turned far from the plane (n.up < 0.5 and |n.right| > 0.5) it starts from the body's forward row instead.
    // a reset by key comes after that: its frame is the copy of the new axes, not rebuilt from the plane in this tick
    const float frameUpDot = frameHasPlane ? physics::dotX(&frameNormal.x, m_axes + 3) : 0.f;
    if (frameHasPlane && !resetNow && !m_human && frameUpDot > 0.9f)
    {   // a computer car that stands upright: the body axes with the ground normal as the up row
        for (int i = 0; i < 9; ++i) m_state.matrix[i] = m_axes[i];
        for (int i = 0; i < 3; ++i) m_state.matrix[3 + i] = (&frameNormal.x)[i];
    }
    else if (frameHasPlane && !resetNow)
    {
        const float n[3] = {frameNormal.x, frameNormal.y, frameNormal.z};
        const float upDot = frameUpDot;
        float right[3], fwd[3];
        if (upDot < 0.5f && std::fabs(physics::dotX(m_axes, n)) > 0.5f)
        {
            physics::crossX(n, m_axes + 6, right); physics::normaliseX(right);
            physics::crossX(right, n, fwd); physics::normaliseX(fwd);
        }
        else
        {
            physics::crossX(m_axes, n, fwd); physics::normaliseX(fwd);
            physics::crossX(n, fwd, right); physics::normaliseX(right);
        }
        for (int i = 0; i < 3; ++i) { m_state.matrix[i] = right[i]; m_state.matrix[3 + i] = n[i]; m_state.matrix[6 + i] = fwd[i]; }
    }
    else
        for (int i = 0; i < 9; ++i) m_state.matrix[i] = m_axes[i];
    const glm::vec3 before = velocity();
    if (const char* dumpTick = std::getenv("L4S_STATE_TICK"); dumpTick && m_ticks == std::atoi(dumpTick))
    {
        const CarState& cc = m_state;
        std::printf("STATE matrix"); for (float v : cc.matrix) std::printf(" %.5f", double(v));
        std::printf("\nvel %.5f %.5f %.5f angvel %.5f %.5f %.5f\nlocalVel %.5f %.5f %.5f localAng %.5f %.5f %.5f\nforce %.4f %.4f %.4f acc %.4f %.4f %.4f angacc %.4f %.4f %.4f\n", double(cc.velocity[0]), double(cc.velocity[1]), double(cc.velocity[2]), double(cc.angularVelocity[0]), double(cc.angularVelocity[1]), double(cc.angularVelocity[2]),
                    double(cc.localVelocity[0]), double(cc.localVelocity[1]), double(cc.localVelocity[2]), double(cc.localAngular[0]), double(cc.localAngular[1]), double(cc.localAngular[2]), double(cc.force[0]), double(cc.force[1]), double(cc.force[2]), double(cc.acceleration[0]), double(cc.acceleration[1]), double(cc.acceleration[2]), double(cc.angularAcceleration[0]), double(cc.angularAcceleration[1]), double(cc.angularAcceleration[2]));
        std::printf("planar %.4f slip %.4f pr %.4f slideF %.3f slideR %.3f grip %.4f %.4f %.4f %.4f load %.3f %.3f %.3f %.3f events %d clutch %d carState %d\nthrT %d brkT %d thr %d brk %d steer %d state %d req %d prev %d rpm %d slipC %d cut %d contact %.4f air %d\n", double(cc.planarSpeed), double(cc.slipRatio), double(cc.pitchRoll), double(cc.slideFront), double(cc.slideRear),
                    double(cc.wheelGrip[0]), double(cc.wheelGrip[1]), double(cc.wheelGrip[2]), double(cc.wheelGrip[3]), double(cc.wheelLoad[0]), double(cc.wheelLoad[1]), double(cc.wheelLoad[2]), double(cc.wheelLoad[3]), cc.slideEvents, cc.clutchCounter, cc.carState,
                    int(cc.pedalGear.controls.throttleTarget), int(cc.pedalGear.controls.brakeTarget), int(cc.pedalGear.controls.throttle), int(cc.pedalGear.controls.brake), cc.pedalGear.controls.steer, int(cc.pedalGear.selector.state), int(cc.pedalGear.selector.requested), int(cc.pedalGear.previousGear), cc.engine.rpm, cc.engine.clutchSlip, cc.engine.rpmCut, double(m_world.contact), int(m_world.airborne));
    }
    // ---- the original's move task before the force tick ----
    const float kGravity = 0.3065625f;                                       // 9.81 / 32 (F32)
    const glm::vec3 nGame(m_planeNormal[0], m_planeNormal[1], m_planeNormal[2]);   // car+0x130, raw (not normalised)
    glm::vec3 vg(m_state.velocity[0], m_state.velocity[1], m_state.velocity[2]);
    const glm::vec3 bodyUp(m_axes[3], m_axes[4], m_axes[5]);
    const float nDotUp = m_havePlane ? physics::dotX(&frameNormal.x, m_axes + 3) : 1.f;   // car+0x10c: written at the END of a tick, so it still sees the plane of the previous tick
    // (aerodynamics, runs right before the ground handler): (1) down force: while the car is mostly upright on the plane (car+0x10c > 0.75), not flagged 0x10 and the wheel speed car+0xb8 is above 10 m/s
    // the velocity along the body's up axis is reduced by k * forward speed (k = perf+0x24c, doubled without the flag 0x4 of car+0x200, which sets for human players: not doubled here);
    // (2) in the air (counter != 0) a quadratic drag on the WORLD x and z velocity: D * v^2 / 32 against the motion, D = 0.006 |up row| + 0.004 |right row| + 0.002 |forward row| of the same component (0.004 for the forward row with flag 0x10).
    // car+0xb8 is a rough horizontal speed, larger + 1/4 smaller of |vx|, |vz|; the aerodynamics still see the value of the previous tick (checked against the original on drive3).
    const glm::vec3 vStage0 = vg;
    if (m_havePlane || m_airCounter != 0)
    {
        if (nDotUp > 0.75f && m_speedB8 > 10.f)
        {   // literal: into the body frame and back through the axes (they are not exactly orthonormal: the round trip itself shrinks the velocity), the up component reduced in between
            const float v[3] = {vg.x, vg.y, vg.z};
            const float fs = physics::dotX(v, m_axes + 6);
            const float transposed[9] = {m_axes[0], m_axes[3], m_axes[6], m_axes[1], m_axes[4], m_axes[7], m_axes[2], m_axes[5], m_axes[8]};
            float vb[3], back[3];
            physics::rowTimes(v, transposed, vb);
            const float k = m_human ? m_params.stiffness : float(double(m_params.stiffness) * 2.0);   // doubled for computer cars
            if (fs > 0.f) vb[1] = vb[1] - k * fs;
            physics::rowTimes(vb, m_axes, back);
            vg = glm::vec3(back[0], back[1], back[2]);
        }
        if (m_airCounter != 0)
        {
            const float* a = m_axes;
            const float dx = (0.006f * std::fabs(a[3]) + 0.004f * std::fabs(a[0])) + 0.002f * std::fabs(a[6]), dz = (0.006f * std::fabs(a[5]) + 0.004f * std::fabs(a[2])) + 0.002f * std::fabs(a[8]);
            const float ax = (dx * (vg.x * vg.x)) * 0.03125f, az = (dz * (vg.z * vg.z)) * 0.03125f;
            vg.x += vg.x <= 0.f ? ax : -ax;
            vg.z += vg.z <= 0.f ? az : -az;
        }
    }
    glm::vec3 originG = m_originG;
    ceilingContact(originG, vg);   // after the aerodynamics, before the air counter and the gravity
    // airborne counter car+0x164: set to 1 when the car is not upright on the plane (|n.up| > 0.9) or the slope is steeper than ny < 0.6
    if (!(m_havePlane && std::fabs(nDotUp) > 0.9f && nGame.y >= 0.6f) && m_airCounter == 0) m_airCounter = 1;
    const glm::vec3 vAeroOut = vg;
    m_speedB8 = std::max(std::fabs(vAeroOut.x), std::fabs(vAeroOut.z)) + 0.25f * std::min(std::fabs(vAeroOut.x), std::fabs(vAeroOut.z));   // after the aerodynamics
    // gravity: in the air straight down, on the ground along the frame's rows (up row only on flat ground, all three rows on slopes steeper than ny < 0.87)
    if (m_airCounter != 0)
        vg.y = float(double(vg.y) - 0.3065625);   // F64
    else
    {
        const glm::vec3 rows[3] = {glm::vec3(m_state.matrix[0], m_state.matrix[1], m_state.matrix[2]), glm::vec3(m_state.matrix[3], m_state.matrix[4], m_state.matrix[5]), glm::vec3(m_state.matrix[6], m_state.matrix[7], m_state.matrix[8])};
        const glm::vec3 g0 = rows[0] * (rows[0].y * -kGravity), g1 = rows[1] * (rows[1].y * -kGravity), g2 = rows[2] * (rows[2].y * -kGravity);
        vg += g1;
        if (nGame.y < 0.87f) vg += g0 + g2;
        else if (nDotUp > 0.9f) vg += g2;
    }
    const glm::vec3 vStage1 = vg;
    if (std::getenv("L4S_FORCE_TRACE")) std::printf("FG %d grav %.6f %.6f %.6f up %.6f %.6f %.6f fwd %.6f %.6f %.6f\n", m_ticks, double(vg.x - vAeroOut.x), double(vg.y - vAeroOut.y), double(vg.z - vAeroOut.z), double(m_state.matrix[3]), double(m_state.matrix[4]), double(m_state.matrix[5]), double(m_state.matrix[6]), double(m_state.matrix[7]), double(m_state.matrix[8]));
    physics::GroundPlane nextPlane, mixPlane; bool nextValid = false, mixValid = false;
    glm::vec3 aheadG = originG;   // the leading bottom point one tick ahead
    {   // the cursor update: the polygon under the predicted position (origin + v / 32) becomes the plane of the next tick
        physics::GroundPlane& next = nextPlane;
        // the lookup point: the leading bottom point of the box in the direction of travel: pos + v / 32 + ext0 (v^.axis0) axis0 - ext1 axis1 + ext2 (v^.axis2) axis2
        glm::vec3 lead(0.f);
        const float speed = glm::length(vg);
        if (speed > 0.f)
        {
            const glm::vec3 vh = vg / speed;
            const glm::vec3 a0(m_axes[0], m_axes[1], m_axes[2]), a1(m_axes[3], m_axes[4], m_axes[5]), a2(m_axes[6], m_axes[7], m_axes[8]);
            lead = a0 * (m_half[0] * glm::dot(vh, a0)) - a1 * m_half[1] + a2 * (m_half[2] * glm::dot(vh, a2));
        }
        static const bool leadOn = std::getenv("L4S_LEAD") != nullptr;   // experiment: the leading-edge offset is NOT what the original does (plane changes 3-5 ticks too early)
        static const float cursorK = std::getenv("L4S_CURSOR_K") ? float(std::atof(std::getenv("L4S_CURSOR_K"))) : 0.5f;   // fitted: the original's plane changes at Hometown ticks 100-222 are matched 14 of 17 times with 0.5 (11/17 with 1.0, 6/17 with 0)
        const glm::vec3 predicted = toGame(originG + vg * (kDt * cursorK) + (leadOn ? lead : glm::vec3(0.f)));
        nextValid = groundPlane(predicted, next);
        // the polygon whose basis is mixed into the correction: looked up at the car origin + the leading edge of the box + v / 32 (full step, not the 0.5 of the distance cursor above)
        static const float mixK = std::getenv("L4S_MIX_K") ? float(std::atof(std::getenv("L4S_MIX_K"))) : 1.0f;
        aheadG = originG + vg * (kDt * mixK) + lead;
        mixValid = groundPlane(toGame(aheadG), mixPlane);
    }
    const bool touching = m_havePlane && m_groundGap < physics::kTouchDistance;
    m_tookOff = !touching && m_airCounter == 0;   // car+0x8b: set on the first tick without ground contact, cleared at the start of every other tick
    if (!touching)
        ++m_airCounter;   // the car is in the air (gap >= 0.6)
    else if (m_airCounter != 0 && m_quads && !m_quads->empty())
    {
        if (m_human) settleDrive(vg);   // calls it for the player (flag 4) on a touching tick of the flight, before the landing handler
        landing(originG, vg, nGame, nDotUp);
    }
    else
    {   // ground handler (the part that runs when no wall polygon is hit)
        m_airCounter = 0;
        glm::vec3 servoN = nGame;   // the normal the servo below turns the body to: the plane's, or the mixed up row on a tick that pushes the box out
        // the polygon at the leading point only counts when it is another one, solid and not a clamped answer; one that is much steeper than the current plane and that the car moves into is
        // an obstacle (its normal laid flat, the corner within one tick of travel of that point goes into the contact) instead of a surface to blend into
        if (mixValid && m_quads && m_quadCursor.valid())
        {
            const TrackQuads::Query at = m_quads->query(m_quadCursor, aheadG);
            if (at.found && (at.at.slice != m_quadCursor.slice || at.at.index != m_quadCursor.index))
            {
                const TrackQuad& q = m_quads->quad(at.at);
                const int type = q.flags & 0x3f;
                if (at.clamped || type == 0 || type == 14)
                    mixValid = false;
                else
                {
                    float basis[9];
                    physics::polygonBasis(&q.normal.x, &q.forward.x, basis);
                    glm::vec3 n(basis[3], basis[4], basis[5]);
                    const float here = m_planeNormal[1];
                    if (1.f - std::fabs(here - n.y) < 0.87f && glm::dot(vg, n) < 0.f && here > n.y)
                    {
                        n.y = 0.f;
                        if (glm::length(n) > 1e-6f)
                        {
                            float impulse = 0.f;
                            physics::normaliseX(&n.x);
                            if (contactDeepest(originG, vg, n, aheadG, m_speedB8 * (1.f / 32.f), impulse)) { m_impact = std::max(m_impact, std::fabs(impulse)); m_lastImpulse = impulse; }
                            if (std::getenv("L4S_WALL_TRACE")) std::printf("SLOPEHIT %d ny %.3f -> %.3f impulse %.3f\n", m_ticks, double(here), double(basis[4]), double(impulse));
                            mixValid = false;
                        }
                    }
                }
            }
        }
        if (m_groundGap <= 0.f)
        {   // the box penetrates the plane: push it out along the (raw) normal and drop the velocity along it unless it points away fast (>= 0.5)
            // the basis of the correction is the 0.5 mix of the basis of the current polygon (car+0x124) and of the polygon at the PREDICTED point; its up row pushes the box out, and the
            // velocity goes into that basis, loses its up component unless it points away fast (>= 0.5) and comes back through the same rows. The rows are quantised and not orthonormal: the round trip
            // shrinks the velocity a little and leaves a tiny component along the normal, which decides whether the next tick touches again (the sawtooth of the vertical velocity)
            float mix[9];
            if (mixValid && (mixPlane.quad < 0 || mixPlane.quad != m_planeQuad))   // the query reports no change for the polygon the car is on: its basis is used as it is
                physics::mixBasis(m_planeBasis, mixPlane.basis, 0.5f, mix);
            else
                for (int i = 0; i < 9; ++i) mix[i] = m_planeBasis[i];
            const glm::vec3 br(mix[0], mix[1], mix[2]), bu(mix[3], mix[4], mix[5]), bf(mix[6], mix[7], mix[8]);
            if (std::getenv("L4S_MIX_TRACE")) std::printf("MIX %d gap %.6f up %.6f %.6f %.6f v %.6f %.6f %.6f\n", m_ticks, double(m_groundGap), double(bu.x), double(bu.y), double(bu.z), double(vg.x), double(vg.y), double(vg.z));
            originG += bu * (-m_groundGap);
            m_groundGap = 0.f;   // car+0x15c = 0 after the push
            servoN = bu;
            {
                const float v[3] = {vg.x, vg.y, vg.z}, t[9] = {mix[0], mix[3], mix[6], mix[1], mix[4], mix[7], mix[2], mix[5], mix[8]};
                float local[3], back[3];
                physics::rowTimes(v, t, local);
                if (local[1] < 0.5f) local[1] = 0.f;
                physics::rowTimes(local, mix, back);
                vg = glm::vec3(back[0], back[1], back[2]);
            }
        }
        // the body is turned towards the plane: pitch and roll rates are SET from the misalignment of the body's up axis (clamped to +-0.5 turns/s)
        const float sgn = nDotUp > 0.f ? 1.f : -1.f;
        const float ex = sgn * bodyUp.x - servoN.x, ez = servoN.z - sgn * bodyUp.z;
        if (std::fabs(nDotUp) > 0.9f && std::fabs(ex) <= 0.02f && std::fabs(ez) <= 0.02f)
            m_state.angularVelocity[0] = m_state.angularVelocity[2] = 0.f;
        else
        {
            m_state.angularVelocity[2] = std::min(0.5f, std::max(-0.5f, ex));
            m_state.angularVelocity[0] = std::min(0.5f, std::max(-0.5f, ez));
        }
    }
    m_cursorValid = nextValid;
    if (nextValid) m_cursorPlane = nextPlane;
    m_state.velocity[0] = vg.x; m_state.velocity[1] = vg.y; m_state.velocity[2] = vg.z;
    if (std::getenv("L4S_FORCE_TRACE"))
        std::printf("FS %d v0 %.9g %.9g %.9g aero %.9g %.9g %.9g ground %.9g %.9g %.9g\n", m_ticks, double(vStage0.x), double(vStage0.y), double(vStage0.z), double(vAeroOut.x), double(vAeroOut.y), double(vAeroOut.z), double(vg.x), double(vg.y), double(vg.z));
    m_world.airborne = m_airCounter;
    // runs in the force step, after the move task: a car that landed in this tick already gets the grip under its wheels
    for (int i = 0; i < 4; ++i) m_world.wheelSurfaceGrip[size_t(i)] = physics::surfaceGrip(m_airCounter == 0 && m_wheelType[i] >= 0 ? m_wheelType[i] : m_underType);
    m_world.contact = m_havePlane ? m_planeNormal[1] : 1.f;
    const float vBeforeForce[3] = {m_state.velocity[0], m_state.velocity[1], m_state.velocity[2]};
    const float wBeforeForce[3] = {m_state.angularVelocity[0], m_state.angularVelocity[1], m_state.angularVelocity[2]};
    if (m_forceStep)
    {   // a computer driven car: the AI dynamics (they call the tumble step themselves)
        m_tickNormal = nGame; m_tickNDotUp = nDotUp;
        m_forceStep();
    }
    else if (m_havePlane && !(nDotUp >= 0.9f))
    {
        tumble(nGame, nDotUp);
        m_world.gripTick = m_gripTick;   // car+0x20c is only refreshed by the force step
    }
    else
    {
        if (m_beforeForce) m_beforeForce(m_params, m_world, m_state);
        stepCar(m_params, m_world, m_state);
        m_gripTick = m_world.gripTick;
    }
    if (std::getenv("L4S_FORCE_TRACE"))   // dv of the force step only (the original: VPROBE velocity between the entries)
        std::printf("FT %d v %.4f %.4f %.4f dv %.4f %.4f %.4f rpm %d\n", m_ticks, double(vBeforeForce[0]), double(vBeforeForce[1]), double(vBeforeForce[2]), double(m_state.velocity[0] - vBeforeForce[0]), double(m_state.velocity[1] - vBeforeForce[1]), double(m_state.velocity[2] - vBeforeForce[2]), m_state.engine.rpm);
    if (std::getenv("L4S_FORCE_TRACE"))
        std::printf("FAX %d axes %.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g\n", m_ticks, double(m_axes[0]), double(m_axes[1]), double(m_axes[2]), double(m_axes[3]), double(m_axes[4]), double(m_axes[5]), double(m_axes[6]), double(m_axes[7]), double(m_axes[8]));
    if (std::getenv("L4S_FORCE_TRACE"))
        std::printf("FW %d w %.9g %.9g %.9g dw %.5f %.5f %.5f steer %d\n", m_ticks, double(wBeforeForce[0]), double(wBeforeForce[1]), double(wBeforeForce[2]), double(m_state.angularVelocity[0] - wBeforeForce[0]), double(m_state.angularVelocity[1] - wBeforeForce[1]), double(m_state.angularVelocity[2] - wBeforeForce[2]), m_state.pedalGear.controls.steer);
    // the collision task runs after the force step and before the positions are integrated
    static const bool oldWalls = std::getenv("L4S_OLD_WALLS") != nullptr;
    const float impulseBefore = m_lastImpulse;
    m_lastImpulse = 0.f;
    if (!oldWalls)
    {
        if (m_underFlags & 0x40)
            objectContact(originG);
        if ((m_underFlags & 0x80) && wallContact(originG) && m_human)   // the human car (flag 4) only
            settleDrive(glm::vec3(m_state.velocity[0], m_state.velocity[1], m_state.velocity[2]));
        roadLimit(originG);
        carContacts(originG);   // the cars processed after this one
    }   // the order of the collision task:, then
    applyDamage(originG);   // NFS4 car_damage_update, after the collisions of the tick
    // (runs in the task right after the collision task): on the take-off tick, without an impulse this tick and moving away from the plane (v.n > 0), the angular velocity goes into the body frame,
    // the pitch rate is scaled by 0.15 (the roll/yaw part by 1) and, for the human car (flag 4), coupled to the local forces (z += 0.04 f.x, x -= 0.00354 f.z); then back to the world frame
    (void)impulseBefore;
    if (m_tookOff && m_lastImpulse == 0.f && glm::dot(glm::vec3(m_state.velocity[0], m_state.velocity[1], m_state.velocity[2]), nGame) > 0.f)
    {
        const glm::vec3 R0(m_axes[0], m_axes[1], m_axes[2]), R1(m_axes[3], m_axes[4], m_axes[5]), R2(m_axes[6], m_axes[7], m_axes[8]);
        const glm::vec3 w(m_state.angularVelocity[0], m_state.angularVelocity[1], m_state.angularVelocity[2]);
        float lx = glm::dot(w, R0) * 0.15f, ly = glm::dot(w, R1), lz = glm::dot(w, R2) * 1.f;
        if (m_human)
        {
            lz = lz + 0.04f * m_state.force[0];
            lx = lx - 0.00354f * m_state.force[2];
        }
        m_state.localAngular[0] = lx; m_state.localAngular[1] = ly; m_state.localAngular[2] = lz;
        const glm::vec3 wn = R0 * lx + R1 * ly + R2 * lz;
        for (int k = 0; k < 3; ++k) m_state.angularVelocity[k] = wn[k];
    }
    if (m_cooldown > 0) --m_cooldown;   // after the collision task
    wheelQueries(originG);              // same task
    if (m_lastImpulse != 0.f && m_lastHitCar && m_hitReaction) m_hitReaction(2, m_lastImpulse, m_lastHitCar, nullptr);   // for every car (no effect on a human one)
    m_lastHitCar = nullptr;
    resetCheck(originG, glm::dot(glm::vec3(m_axes[3], m_axes[4], m_axes[5]), frameNormal));   // car+0x10c (previous plane)
    // position: the two 64 Hz steps (v / 64 each); the car origin is the state, m_pos the ground point under it
    for (int half = 0; half < 2; ++half)   // single precision: two additions of v / 64, not one of v / 32
        originG += glm::vec3(m_state.velocity[0], m_state.velocity[1], m_state.velocity[2]) * (1.f / 64.f);
    // orientation: the body axes (car+0xc0) turn by the angular velocity in two 64 Hz steps; angles are in turns
    {
        if (m_forceStep)
            rotateAxes(1.f / 32.f);   // the AI cars' orientation task runs at 32 Hz
        else
        {
            rotateAxes(1.f / 64.f);
            rotateAxes(1.f / 64.f);
        }
        const bool inAir = m_airCounter != 0;
        if (inAir && m_airModel == AirModel::Realistic)
        {   // weathervane: the nose is pulled towards the direction of flight (the faster, the stronger)
            const glm::vec3 vel(m_state.velocity[0], m_state.velocity[1], m_state.velocity[2]);
            const float sp = glm::length(vel);
            glm::vec3 fg(m_axes[6], m_axes[7], m_axes[8]);
            if (sp > 5.f)
            {
                const glm::vec3 dwe = glm::cross(fg, vel / sp) * (std::min(1.f, sp / 60.f) * 1.2f * kDt);
                for (int r = 0; r < 3; ++r)
                {
                    const glm::vec3 row(m_axes[3 * r], m_axes[3 * r + 1], m_axes[3 * r + 2]);
                    const glm::vec3 nr = row + glm::cross(dwe, row);
                    m_axes[3 * r] = nr.x; m_axes[3 * r + 1] = nr.y; m_axes[3 * r + 2] = nr.z;
                }
            }
        }
        viewFromAxes();
        m_originG = originG;
        m_pos = toGame(originG) - m_up * m_half[1];
    }
    if (oldWalls || !m_quads || m_quads->empty()) collideWalls();   // NFS4 tracks: no road quads yet (the HS FRD has no posData), the walls of the virtual road
    ++m_ticks;
    countLaps();
    if (std::getenv("L4S_PHYS_TRACE"))
        std::printf("tick %4d px %.3f pz %.3f vx %+7.3f vz %+7.3f yaw %+7.4f up.y %.4f pos.y %.3f gap %.3f contact %.0f air %d steer %d fx %+6.3f fz %+6.3f brk %d gear %d grip %.4f %.4f %.4f %.4f load %.3f slide %.2f %.2f slip %.3f thr %d rpm %d pr %.3f\n", m_ticks, double(m_pos.x), double(m_pos.z), double(m_state.localVelocity[0]), double(m_state.localVelocity[2]), double(m_state.localAngular[1]),
                    double(m_up.y), double(m_pos.y), double(m_groundGap), double(m_world.contact), int(m_world.airborne), m_state.pedalGear.controls.steer, double(m_state.force[0]), double(m_state.force[2]), int(m_state.pedalGear.controls.brake), int(m_state.pedalGear.previousGear), double(m_state.wheelGrip[0]), double(m_state.wheelGrip[1]), double(m_state.wheelGrip[2]), double(m_state.wheelGrip[3]), double(m_state.wheelLoad[0]), double(m_state.slideFront), double(m_state.slideRear), double(m_state.slipRatio), int(m_state.pedalGear.controls.throttle), m_state.engine.rpm, double(m_state.pitchRoll));
    const glm::vec3 after = velocity();
    const glm::vec3 acc = (after - before) / kDt;
    m_axVis += (glm::dot(acc, m_forward) - m_axVis) * 0.2f;
    m_ayVis += (glm::dot(acc, left()) - m_ayVis) * 0.2f;
    m_lastVelocity = after;
}

void Nfs3Vehicle::countLaps()
{
    if (!m_quadCursor.valid())
        return;
    const int slice = m_quadCursor.slice;
    if (m_prevSlice >= 0 && slice != m_prevSlice)
    {
        if (slice > 500 && m_prevSlice == 0)
            ++m_lapBack;                              // backwards over the line
        else if (slice <= 50 && m_prevSlice > 500)
        {
            if (m_lapBack > 0) --m_lapBack;
            else ++m_lap;
        }
    }
    m_prevSlice = slice;
    if (m_raceLaps > 0 && m_lap == m_raceLaps)
        m_finished = true;
}

void Nfs3Vehicle::parityInit(const ParityRecord& r)
{
    m_quadCursor = {};
    respawn();
    const glm::vec3 up = toGame(glm::vec3(r.matrix[3], r.matrix[4], r.matrix[5])), fwd = toGame(glm::vec3(r.matrix[6], r.matrix[7], r.matrix[8]));
    m_up = glm::normalize(up);
    m_forward = glm::normalize(fwd);
    for (int i = 0; i < 9; ++i) m_axes[i] = r.hasAxes ? r.axes[i] : r.matrix[i];   // the body axes of the original when the trace has them (they are slightly non-orthonormal), else the frame
    m_rotAccum = r.hasAxes ? r.rotAccum : 0.f; m_rotCounter = r.hasAxes ? r.rotCounter : 64;
    m_originG = glm::vec3(r.pos[0], r.pos[1], r.pos[2]);
    m_pos = toGame(m_originG) - m_up * m_half[1];
    m_prevPos = m_renderPos = m_pos; m_prevForward = m_renderForward = m_forward; m_prevUp = m_renderUp = m_up;
    for (int i = 0; i < 9; ++i) m_state.matrix[i] = r.matrix[i];
    for (int i = 0; i < 3; ++i) { m_state.velocity[i] = r.vel[i]; m_state.angularVelocity[i] = r.angVel[i]; }
    m_state.engine.rpm = r.rpm;
    m_state.pedalGear.selector.state = m_state.pedalGear.selector.requested = uint8_t(r.gear);
    m_tickBase = r.tick - 2 * r.n; m_tickStep = 2;
    m_ticks = r.n;
    if (r.n > 0)
    {   // a start in the middle of a run: the followed pedals and the airborne counter
        m_state.pedalGear.controls.throttle = decltype(m_state.pedalGear.controls.throttle)(r.thr);
        m_state.pedalGear.controls.brake = decltype(m_state.pedalGear.controls.brake)(r.brk);
        m_state.pedalGear.controls.steer = decltype(m_state.pedalGear.controls.steer)(r.steer);
        m_airCounter = uint16_t(r.air); m_world.airborne = m_airCounter;
        m_speedB8 = std::max(std::fabs(r.vel[0]), std::fabs(r.vel[2])) + 0.25f * std::min(std::fabs(r.vel[0]), std::fabs(r.vel[2]));
    }
}

void Nfs3Vehicle::parityTick(int steer, int thr, int brk, int btn)
{
    VehicleInput in;
    in.handbrake = (btn & 4) != 0 ? 1.f : 0.f;
    in.throttle = float(thr) / 255.f;
    in.brake = float(brk) / 255.f;
    in.steer = -float(steer) / 127.f;
    m_gearUp = (btn & 0x10) != 0; m_gearDown = (btn & 0x20) != 0; m_userReset = (btn & 2) != 0;
    tick(in);
    tyreSoundTick();
    if (std::getenv("L4S_TYRE_TRACE"))
        std::printf("TYRE %d front %d %.4f rear %d %.4f\n", m_ticks, m_tyreSound[0].sound, double(m_tyreSound[0].strength), m_tyreSound[1].sound, double(m_tyreSound[1].strength));
}

ParityRecord Nfs3Vehicle::parityRecord() const
{
    ParityRecord r;
    r.n = m_ticks; r.tick = m_tickBase + m_tickStep * m_ticks;
    for (int i = 0; i < 9; ++i) r.matrix[i] = m_state.matrix[i];   // the frame car+0x190 of the last tick
    const glm::vec3 p = m_originG;
    for (int i = 0; i < 3; ++i) { r.pos[i] = p[i]; r.vel[i] = m_state.velocity[i]; r.angVel[i] = m_state.angularVelocity[i]; }
    r.rpm = m_state.engine.rpm; r.gear = int(m_state.pedalGear.selector.state);
    r.air = int(m_world.airborne); r.contact = m_world.contact;
    r.thr = int(m_state.pedalGear.controls.throttle); r.brk = int(m_state.pedalGear.controls.brake); r.steer = m_state.pedalGear.controls.steer;
    return r;
}

void Nfs3Vehicle::tyreSoundTick()
{
    float strength[4] = {};   // car+0x94c..
    int sound[4] = {};        // car+0x990..
    const float tilt = m_havePlane ? physics::dotX(m_planeNormal, m_axes + 3) : 1.f;   // car+0x10c
    const int row = std::min(std::max(m_weather, 0), 2);
    for (int w = 0; w < 4; ++w)
    {
        if (m_airCounter != 0 || !(tilt >= 0.9f)) continue;   // in the air or tipped: silent
        // the slide of the axle: the front one x 7.5, each 0..10
        const double slide = w < 2 ? double(m_state.slideFront) * 7.5 : double(m_state.slideRear);
        strength[w] = float(std::min(std::max(slide, 0.0), 10.0));
        const int surface = m_surf4 ? m_wheelKind[w] : m_wheelType[w] >= 0 ? m_wheelType[w] : m_underType;   // NFS4: the wheel's road kind
        if (surface < 0) continue;
        auto record = [&](int s) -> const physics::OriginalData::TyreSound& {
            return m_surf4 ? m_surf4[row * 24 + std::min(s, 23)] : physics::originalData().tyreSound[row][std::min(s, 15)];
        };
        const physics::OriginalData::TyreSound& marksRow = m_surf4 ? record(surface) : physics::originalData().tyreSound[row][surface & 0xf];
        // a skid on a surface that takes marks (only with the wheel on the road), a rear wheel above 5 smokes (particle type 6)
        if (strength[w] != 0.f && marksRow.marks)
        {
            if (m_wheelType[w] >= 0 || m_surf4) sound[w] = record(surface).skidSound;
            if (w >= 2 && strength[w] > 5.f && m_emits.size() < 256) m_emits.push_back({w, 6, m_ticks, m_speedB8});
        }
        // surfaces with their own sound
        const physics::OriginalData::TyreSound& t = record(surface);
        if (!t.rolling) continue;
        // (the same field is the surface's particle type: dust, gravel, spray)
        if (strength[w] > t.slideMin)
        {
            if (m_emits.size() < 256) m_emits.push_back({w, t.rolling, m_ticks, m_speedB8});
            if (!t.marks) sound[w] = t.skidSound;
        }
        else if (t.speedMin != 0.f && t.speedRange != 0.f && m_speedB8 > t.speedMin)
        {   // rolling over it: the rear wheels sound, all get a strength 0..5
            if (m_emits.size() < 256) m_emits.push_back({w, t.rolling, m_ticks, m_speedB8});
            if (w >= 2) sound[w] = t.rollSound;
            strength[w] = float(std::min(std::max(double((m_speedB8 - t.speedMin) / t.speedRange * 5.f), 0.0), 5.0));
        }
    }
    // one event per axle; both wheels: the mean strength (the sound of the left front, the right rear wheel)
    for (int a = 0; a < 2; ++a)
    {
        const int l = 2 * a, r = 2 * a + 1;
        TyreSound& o = m_tyreSound[a];
        if (sound[l] && sound[r]) o = {a == 0 ? sound[l] : sound[r], (strength[l] + strength[r]) * 0.5f};
        else if (sound[l]) o = {sound[l], strength[l]};
        else if (sound[r]) o = {sound[r], strength[r]};
        else o = {};
    }
}

void Nfs3Vehicle::updateRenderState()
{
    const float a = std::min(1.f, std::max(0.f, m_accumulator / kDt));
    m_renderPos = glm::mix(m_prevPos, m_pos, a);
    m_renderForward = glm::normalize(glm::mix(m_prevForward, m_forward, a));
    m_renderUp = glm::normalize(glm::mix(m_prevUp, m_up, a));
}

void Nfs3Vehicle::step(float dt, const VehicleInput& input)
{
    m_gearUp |= input.gearUp; m_gearDown |= input.gearDown; m_userReset |= input.reset;
    m_accumulator += std::min(dt, 0.1f);
    while (m_accumulator >= kDt)
    {
        tick(input);
        tyreSoundTick();
        flatTyreTick();
        m_accumulator -= kDt;
    }
    updateRenderState();
    if (std::getenv("L4S_RENDER_TRACE"))
        std::printf("frame pos %.4f %.4f %.4f fwd %.4f %.4f %.4f\n", double(m_renderPos.x), double(m_renderPos.y), double(m_renderPos.z), double(m_renderForward.x), double(m_renderForward.y), double(m_renderForward.z));
}

glm::mat4 Nfs3Vehicle::matrix() const
{
    const glm::vec3 up = m_renderUp;
    const glm::vec3 f = glm::normalize(m_renderForward - up * glm::dot(m_renderForward, up));
    const glm::vec3 l = glm::normalize(glm::cross(up, f));
    const glm::vec3 origin = m_renderPos + up * m_half[1];
    return glm::mat4(glm::vec4(l, 0.f), glm::vec4(up, 0.f), glm::vec4(f, 0.f), glm::vec4(origin, 1.f));
}

std::string Nfs3Vehicle::debug() const
{
    char b[300];
    std::snprintf(b, sizeof(b), "vlocal %.2f %.2f %.2f rpm %d gear %d pos %.1f %.1f %.1f", double(m_state.localVelocity[0]), double(m_state.localVelocity[1]), double(m_state.localVelocity[2]), m_state.engine.rpm,
                  int(m_state.pedalGear.selector.state), double(m_pos.x), double(m_pos.y), double(m_pos.z));
    return b;
}

std::vector<std::string> Nfs3Vehicle::overlayLines(const VehicleInput& input) const
{
    std::vector<std::string> l;
    char b[220];
    auto add = [&](const char* fmt, auto... v) { std::snprintf(b, sizeof(b), fmt, v...); l.emplace_back(b); };
    const physics::CarState& c = m_state;
    const char* gearName[] = {"R", "N", "1", "2", "3", "4", "5", "6", "7", "8"};
    add("air model: %s (F6)", m_airModel == AirModel::Original ? "original (angular velocity kept from take-off)" : "realistic (plus weathervane torque)");
    add("model: NFS3 physics (ported, 32 Hz) tick %d  ground gap %.2f  contact %.0f airborne %d", m_ticks, double(m_groundGap), double(m_world.contact), int(m_world.airborne));
    add("speed %6.1f km/h  vlocal x %+6.2f y %+5.2f z %+6.2f m/s   planar %+6.2f  slip ratio %+5.2f", double(speedKmh()), double(c.localVelocity[0]), double(c.localVelocity[1]), double(c.localVelocity[2]), double(c.planarSpeed), double(c.slipRatio));
    add("rpm %5d  gear %s (state %d prev %d, requested %d, shift timer %d up %d)  clutch slip %d rpm cut %d counter %d over-rev %d", c.engine.rpm, gearName[std::min(9, int(c.pedalGear.selector.state))], int(c.pedalGear.selector.state),
        int(c.pedalGear.previousGear), int(c.pedalGear.selector.requested), int(c.pedalGear.shiftTimer), int(c.pedalGear.shiftUp), c.engine.clutchSlip, c.engine.rpmCut, c.clutchCounter, int(c.pedalGear.overRev));
    add("input thr %.2f brk %.2f steer %+.2f hbrk %.2f | targets thr %d brk %d steer %d | followed thr %d brk %d steer %d", double(input.throttle), double(input.brake), double(input.steer), double(input.handbrake),
        int(c.pedalGear.controls.throttleTarget), int(c.pedalGear.controls.brakeTarget), c.pedalGear.controls.steerTarget, int(c.pedalGear.controls.throttle), int(c.pedalGear.controls.brake), c.pedalGear.controls.steer);
    add("force x %+7.3f z %+7.3f  accel long %+5.2f g lat %+5.2f g  yaw rate %+6.3f rad/s  pitch/roll term %+6.3f", double(c.force[0]), double(c.force[2]), double(m_axVis / 9.81f), double(m_ayVis / 9.81f), double(c.localAngular[1]), double(c.pitchRoll));
    add("wheel grip %5.2f %5.2f %5.2f %5.2f  load %5.2f %5.2f %5.2f %5.2f  slide front %.2f rear %.2f events %d", double(c.wheelGrip[0]), double(c.wheelGrip[1]), double(c.wheelGrip[2]), double(c.wheelGrip[3]),
        double(c.wheelLoad[0]), double(c.wheelLoad[1]), double(c.wheelLoad[2]), double(c.wheelLoad[3]), double(c.slideFront), double(c.slideRear), c.slideEvents);
    add("pos %9.2f %7.2f %9.2f   heading %6.1f   road point %d  lateral %+6.2f m  walls L %.1f R %.1f  ground %s", double(m_pos.x), double(m_pos.y), double(m_pos.z), double(std::atan2(m_forward.x, m_forward.z) * 57.2958f),
        m_sample.index, double(m_sample.lateral), double(m_sample.distLeft), double(m_sample.distRight), m_ground ? "terrain" : "road plane");
    add("brake: abs %d max %.3f bias %.3f", int(m_params.absOn), double(m_params.maxBrake), double(m_params.brakeBias));
    add("car: mass %.0f kg  top speed %.1f m/s  redline %d  gears %d  drag %.3g  engine brake %.2f", double(m_params.massA), double(m_params.engine.maxSpeed), m_params.engine.redlineRpm, m_params.engine.gearCount, double(m_params.engine.dragCoefficient),
        double(m_params.engine.engineBrake));
    return l;
}

void Nfs3Vehicle::writeAiRecord(uint8_t* rec) const
{
    auto f = [rec](uint32_t o, float v) { std::memcpy(rec + o, &v, 4); };
    auto i = [rec](uint32_t o, int32_t v) { std::memcpy(rec + o, &v, 4); };
    if (m_quadCursor.slice >= 0)   // off every polygon: the record keeps the last slice
    {
        i(0x1c, m_quadCursor.slice);
        i(0x7c, m_quadCursor.index);
    }
    rec[0x89] = m_active ? 1 : 0;
    rec[0x8a] = 0;
    rec[0x8b] = m_tookOff ? 1 : 0;
    for (int k = 0; k < 3; ++k)
    {
        f(0x98 + 4 * uint32_t(k), m_originG[k]);
        f(0xa4 + 4 * uint32_t(k), m_state.velocity[k]);
        f(0xe4 + 4 * uint32_t(k), m_state.angularVelocity[k]);
        f(0x114 + 4 * uint32_t(k), m_half[k]);
        f(0x148 + 4 * uint32_t(k), m_planePoint[k]);
    }
    f(0xb8, m_speedB8);
    for (int k = 0; k < 9; ++k)
    {
        f(0xc0 + 4 * uint32_t(k), m_axes[k]);
        f(0x124 + 4 * uint32_t(k), m_planeBasis[k]);
        f(0x190 + 4 * uint32_t(k), m_state.matrix[k]);
    }
    f(0x10c, m_havePlane ? physics::dotX(m_planeNormal, m_axes + 3) : 1.f);
    f(0x15c, m_groundGap);
    i(0x160, m_weather);
    const uint16_t air = m_airCounter;
    std::memcpy(rec + 0x164, &air, 2);
    f(0x168, m_lastImpulse);
    i(0x16c, m_lastImpulse != 0.f ? 1 : 0);
    i(0x18c, m_underType);
    i(0x204, m_lap);
    i(0x208, m_lapBack);   // car+0x2c4 (finished) belongs to the race statistics task (physics::raceStats)
}

void Nfs3Vehicle::readAiMotion(const uint8_t* rec)
{
    for (int k = 0; k < 3; ++k)
    {
        std::memcpy(&m_state.velocity[k], rec + 0xa4 + 4 * k, 4);
        std::memcpy(&m_state.angularVelocity[k], rec + 0xe4 + 4 * k, 4);
    }
}

void Nfs3Vehicle::readAiResult(const uint8_t* rec)
{
    auto f = [rec](uint32_t o) { float v; std::memcpy(&v, rec + o, 4); return v; };
    for (int k = 0; k < 3; ++k)
    {
        m_state.velocity[k] = f(0xa4 + 4 * uint32_t(k));
        m_state.angularVelocity[k] = f(0xe4 + 4 * uint32_t(k));
        m_state.localVelocity[k] = f(0x4ec + 4 * uint32_t(k));
        m_state.localAngular[k] = f(0x4f8 + 4 * uint32_t(k));
    }
    int32_t rpm; std::memcpy(&rpm, rec + 0x590, 4);
    m_state.engine.rpm = rpm;
    m_state.slideFront = f(0x5c0); m_state.slideRear = f(0x5c4);
}

} // namespace lib4speed
