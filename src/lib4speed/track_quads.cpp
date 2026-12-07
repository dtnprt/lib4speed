#include "track_quads.h"
#include "physics/x87.h"

#include <algorithm>
#include <cmath>

namespace lib4speed {
namespace {

// the edges by the original's direction bit: 1 / 2 = towards the lower / higher quad index of the slice, 4 / 8 = towards the next / previous slice. {start, end} of the edge (the wall normal is built from end - start)
struct Edge { int bit, a, b; float outside; };   // outside: the corner is behind the edge when cross(a' - b', p - b') >= outside (sub_41fd60)
constexpr Edge kEdges[4] = {{4, 0, 1, 0.f}, {8, 2, 3, 0.f}, {1, 1, 2, -1.5f}, {2, 3, 0, -1.5f}};   // in the order of the original's loop (table 0x42dd48)

// as the original computes it: the point and the corners in 16.16 fixed point, each product rounded (sub_41e420, sub_41fd60)
inline int32_t fixed16(float v) { return int32_t(std::lrint(double(v) * 65536.0)); }
inline int32_t mulFixed(int32_t a, int32_t b) { return int32_t((int64_t(a) * b + 0x8000) >> 16); }
inline float edgeSide(const TrackQuad& q, const Edge& e, const glm::vec3& p)
{
    const glm::vec3 &a = q.v[e.a], &b = q.v[e.b];
    const int32_t side = mulFixed(fixed16(a.x) - fixed16(b.x), fixed16(p.z) - fixed16(b.z)) - mulFixed(fixed16(a.z) - fixed16(b.z), fixed16(p.x) - fixed16(b.x));
    return float(side) * (1.f / 65536.f);
}

// the strip walk (sub_41e990) tests in single precision instead: the point back from 16.16, the two products of an edge compared
inline bool outsideFloat(const TrackQuad& q, const Edge& e, const glm::vec3& p)
{
    const glm::vec3 &a = q.v[e.a], &b = q.v[e.b];
    const float px = float(fixed16(p.x)) * (1.f / 65536.f), pz = float(fixed16(p.z)) * (1.f / 65536.f);
    const float first = (a.x - b.x) * (pz - b.z), second = (a.z - b.z) * (px - b.x);
    return second < first;
}

inline bool contains(const TrackQuad& q, const glm::vec3& p)
{
    for (const Edge& e : kEdges)
        if (edgeSide(q, e, p) > 1e-3f)
            return false;
    return true;
}

} // namespace

void TrackQuads::set(std::vector<TrackQuad> quads, std::vector<TrackSlice> slices)
{
    m_quads = std::move(quads);
    m_slices = std::move(slices);
    for (TrackSlice& s : m_slices)
        if (size_t(s.first) + s.count > m_quads.size())
            s.count = 0;
}

bool TrackQuads::find(const Cursor& near, const glm::vec3& p, Cursor& out) const
{
    const int n = int(m_slices.size());
    float best = 1e30f;
    const auto look = [&](int s) {
        const TrackSlice& sl = m_slices[size_t(s)];
        for (uint32_t i = 0; i < sl.count; ++i)
        {
            const TrackQuad& q = m_quads[sl.first + i];
            if ((q.flags & 0xf) == 0xe || !contains(q, p))   // sub_41e990 never returns such a quad
                continue;
            const float d = std::fabs(0.25f * (q.v[0].y + q.v[1].y + q.v[2].y + q.v[3].y) - p.y);   // several levels (bridges): the closest in height
            if (d < best) { best = d; out.slice = s; out.index = int(i); }
        }
    };
    if (near.valid())
        for (int k = -3; k <= 3; ++k)
            look(((near.slice + k) % n + n) % n);
    else
        for (int s = 0; s < n; ++s)
            look(s);
    return best < 1e30f;
}

void TrackQuads::follow(Cursor& c, const glm::vec3& p) const
{
    if (m_slices.empty())
        return;
    if (c.valid())
    {   // the car's own query (sub_41f6e0): stays on its quad while the point is inside, a point past the end of a strip is clamped onto it
        const Query q = query(c, p);
        if (q.found) { c = q.at; return; }
    }
    Cursor f;
    if (find(c, p, f) || (c.valid() && find(Cursor{}, p, f) && std::fabs(quad(f).v[0].y - p.y) < 10.f))
        c = f;
}

bool TrackQuads::step(const Cursor& from, int edge, Cursor& out) const
{
    const int n = int(m_slices.size());
    if (edge == 1 || edge == 2)
    {
        const int i = from.index + (edge == 2 ? 1 : -1);
        const TrackSlice& sl = m_slices[size_t(from.slice)];
        if (i < 0 || i >= int(sl.count) || (m_quads[sl.first + uint32_t(i)].flags & 0xf) == 0xe)
            return false;
        out.slice = from.slice; out.index = i;
        return true;
    }
    const int s = ((from.slice + (edge == 4 ? 1 : -1)) % n + n) % n;
    const TrackSlice& sl = m_slices[size_t(s)];
    const TrackQuad& a = quad(from);
    for (uint32_t i = 0; i < sl.count; ++i)
    {
        const TrackQuad& b = m_quads[sl.first + i];
        if ((b.flags & 0xf) == 0xe)
            continue;
        int shared = 0;   // at least two of the sixteen vertex pairs coincide (0.2 per axis, 0x536dcc)
        for (const glm::vec3& u : a.v)
            for (const glm::vec3& w : b.v)
                if (std::fabs(u.x - w.x) < 0.2f && std::fabs(u.y - w.y) < 0.2f && std::fabs(u.z - w.z) < 0.2f)
                    ++shared;
        if (shared >= 2) { out.slice = s; out.index = int(i); return true; }
    }
    return false;
}

bool TrackQuads::drivable(const TrackQuad& q, float carY, bool airborne) const
{
    const int surface = q.flags & 0x3f;
    if (surface == 0 || surface == 14)
        return false;
    const float low = std::min({q.v[0].y, q.v[1].y, q.v[2].y, q.v[3].y});
    return carY >= low - (airborne ? 2.f : 0.6f);   // polygons that lie completely above the car (bridges, ceilings) are no ground
}

int TrackQuads::nearestSlice(int from, const glm::vec3& p) const
{   // sub_41e470: from the previous slice walk towards the closer centre (ground plane)
    const int n = int(m_slices.size());
    const auto dist = [&](int s) {   // whole numbers: the 16.16 differences shifted right by 9, squared
        const glm::vec3& c = m_slices[size_t(s)].centre;
        const int64_t dx = (fixed16(p.x) - fixed16(c.x)) >> 9, dz = (fixed16(p.z) - fixed16(c.z)) >> 9;
        return dx * dx + dz * dz;
    };
    int s = from;
    for (int guard = 0; guard < n; ++guard)
    {
        const int64_t here = dist(s);
        if (dist((s + 1) % n) < here) s = (s + 1) % n;
        else if (dist((s + n - 1) % n) < here) s = (s + n - 1) % n;
        else break;
    }
    return s;
}

TrackQuads::Query TrackQuads::query(const Cursor& car, const glm::vec3& p) const
{
    Query r;
    if (!car.valid())
        return r;
    const auto inside = [&](const TrackQuad& q) {   // exact: every edge cross <= 0
        for (const Edge& e : kEdges)
            if (edgeSide(q, e, p) > 0.f)
                return false;
        return true;
    };
    if (car.index >= 0 && inside(quad(car))) { r.found = true; r.at = car; return r; }   // sub_41f6e0: still on the quad of the car
    const int n = int(m_slices.size());
    const auto wrap = [n](int s) { return ((s % n) + n) % n; };
    const auto manhattan = [&](const TrackQuad& q) { return int(std::fabs(p.x - q.v[0].x) + std::fabs(p.z - q.v[0].z) + std::fabs(p.x - q.v[2].x) + std::fabs(p.z - q.v[2].z)); };
    const auto insideStrip = [&](const TrackQuad& q) {
        for (const Edge& e : kEdges)
            if (outsideFloat(q, e, p))
                return false;
        return true;
    };
    // sub_41e990: up to 11 slices (home, +1, -1, +2, -2 ...); in each walk the quads upwards, then downwards, from the previous index while the distance shrinks (quads of type 0xe are always walked through)
    int slice = 0, flag = 0;   // the flag is NOT cleared between the slices: the first end of a strip that is passed stays
    const auto search = [&](int home) {
        slice = home;
        for (int it = 0; it < 11; ++it)
        {
            const TrackSlice& sl = m_slices[size_t(slice)];
            const int count = int(sl.count);
            if (count > 0)
            {
                int start = car.index;
                if (start < 0 || start >= count - 1) start = (count - 1) / 2;
                for (int dir : {1, -1})
                {
                    int best = 0x7fffffff;
                    for (int i = dir > 0 ? start : start - 1; i >= 0 && i < count; i += dir)
                    {
                        const TrackQuad& q = m_quads[sl.first + uint32_t(i)];
                        const bool hole = (q.flags & 0xf) == 0xe;
                        if (insideStrip(q) && !hole) { r.found = true; r.at = {slice, i}; return true; }
                        const int end = dir > 0 ? count - 1 : 0;
                        if (i == end)
                        {   // at the end of the strip: flagged when the point is not on the side the walk came from
                            if (flag == 0 && !outsideFloat(q, kEdges[dir > 0 ? 2 : 3], p)) flag = dir > 0 ? 2 : 1;
                            break;
                        }
                        const int d = manhattan(q);
                        if (best >= d || hole) best = d;
                        else break;
                    }
                }
            }
            const int move = it % 2 == 0 ? it + 1 : -(it + 1);
            slice = wrap(slice + move);
        }
        return false;
    };
    if (search(nearestSlice(car.slice, p)))
        return r;
    // sub_41f330: search along the forks: at the car's slice, the next and the previous one (table 0x552ea8 = 0, +1, -2) take the closer of the two linked slices and search from there
    for (int offset : {0, 1, -1})
    {
        const TrackSlice& sl = m_slices[size_t(wrap(car.slice + offset))];
        if (sl.link[0] < 0 && sl.link[1] < 0)
            continue;
        const auto dist = [&](int s) { if (s < 0 || s >= n) return 1e30f; const glm::vec3 d = p - m_slices[size_t(s)].centre; return d.x * d.x + d.z * d.z; };
        const float d0 = dist(sl.link[0]), d1 = dist(sl.link[1]);
        const int to = d0 < d1 ? sl.link[0] : sl.link[1];
        if (to < 0 || to >= n)
            continue;
        const int before = flag;
        if (search(nearestSlice(to, p)))
            return r;
        flag = before;
    }
    slice = wrap(car.slice - 1);   // where sub_41f330 leaves the query's slice, one behind the car's
    // sub_41f500: a flagged point is clamped onto the end quad of the strip and stays flagged
    if (flag != 0)
    {
        const TrackSlice& sl = m_slices[size_t(slice)];
        if (sl.count) { r.found = true; r.clamped = flag; r.at = {slice, flag == 1 ? 0 : int(sl.count) - 1}; }
        return r;
    }
    // otherwise pull the point 1/32 towards the centre of the slice and search 7 slices, all quads upwards (sub_41f090)
    const glm::vec3 pulled = p + (m_slices[size_t(slice)].centre - p) * (1.f / 32.f);
    for (int it = 0; it < 7; ++it)
    {
        const TrackSlice& sl = m_slices[size_t(slice)];
        for (uint32_t i = 0; i < sl.count; ++i)
        {
            const TrackQuad& q = m_quads[sl.first + i];
            bool in = (q.flags & 0xf) != 0xe;
            for (const Edge& e : kEdges)
                in = in && edgeSide(q, e, pulled) <= 0.f;
            if (in) { r.found = true; r.at = {slice, int(i)}; return r; }
        }
        const int move = it % 2 == 0 ? it + 1 : -(it + 1);
        slice = wrap(slice + move);
    }
    return r;
}

bool TrackQuads::roofed(int slice, const glm::vec3& p) const
{
    if (slice < 0 || slice >= int(m_slices.size()))
        return false;
    const TrackSlice& s = m_slices[size_t(slice)];
    // the nibble of the side of the road the point is on (the other side's when it is empty): 2 = covered
    const bool rightSide = glm::dot(p - s.centre, s.right) > 0.f;
    int nibble = rightSide ? s.limitFlags & 0x0f : (s.limitFlags >> 4) & 0x0f;
    if (!nibble) nibble = rightSide ? (s.limitFlags >> 4) & 0x0f : s.limitFlags & 0x0f;
    return nibble == 2;
}

bool TrackQuads::wall(const Cursor& c, const glm::vec3& carPos, bool airborne, const glm::vec3& corner, Wall& out) const
{
    if (!c.valid())
        return false;
    const Query at = query(c, corner);   // sub_41f6e0 + sub_430350: a clamped point or a failed search counts as off the road
    if (at.found && !at.clamped && drivable(quad(at.at), carPos.y, airborne))
        return false;
    const TrackQuad& q = quad(c);
    // sub_41fd60: the clamp flag of the corner query counts as that side's edge (1 / 2); the edges of the car's quad are only tested when the corner is on another quad
    int mask = at.clamped;
    if (!(at.found && at.at.slice == c.slice && at.at.index == c.index))
        for (const Edge& e : kEdges)
            if (edgeSide(q, e, corner) >= e.outside)
                mask |= e.bit;
    if (!mask)
        return false;
    glm::vec3 sum(0.f);
    int walls = 0, wallMask = 0;
    for (const Edge& e : kEdges)
    {
        if (!(mask & e.bit))
            continue;
        Cursor nb;
        if (step(c, e.bit, nb) && drivable(quad(nb), carPos.y, airborne))
            continue;
        // sub_430210: the edge direction (horizontal part) normalised in 16.16 fixed point, crossed with up
        const auto fx = [](float v) { return int32_t(std::lround(double(v) * 65536.0)); };
        int32_t d[3] = {fx(q.v[e.b].x) - fx(q.v[e.a].x), 0, fx(q.v[e.b].z) - fx(q.v[e.a].z)};
        physics::normaliseFixed(d);
        sum += glm::vec3(float(-d[2]) * (1.f / 65536.f), 0.f, float(d[0]) * (1.f / 65536.f));
        ++walls; wallMask |= e.bit;
    }
    if (!walls)
    {   // every crossed edge has a drivable neighbour but the corner is not on it: push towards the car
        sum = carPos - corner;
        wallMask = mask;
    }
    else
    {   // the average of the edge normals
        const float k = 1.f / float(walls);
        sum *= k;
        sum.y = 0.f;
    }
    if (sum == glm::vec3(0.f))
        return false;
    out.normal = sum;
    physics::normaliseX(&out.normal.x);
    const int p = (wallMask & 4) ? ((wallMask & 1) ? 1 : 0) : (wallMask & 8) ? ((wallMask & 1) ? 2 : 3) : (wallMask & 1) ? 1 : 0;
    out.point = q.v[p];
    return true;
}

glm::vec3 TrackQuads::limitShift(const Cursor& c, const glm::vec3* corners, int count) const
{
    if (!c.valid())
        return glm::vec3(0.f);
    const TrackSlice& s = m_slices[size_t(c.slice)];
    float worst = 0.f;
    for (int i = 0; i < count; ++i)
    {
        const float d = glm::dot(corners[i] - s.centre, s.right);
        float excess = 0.f;
        if (d > s.limitRight && (s.limitFlags & 0x0f))
            excess = s.limitRight - d;
        else if (d < -s.limitLeft && (s.limitFlags & 0xf0))
            excess = -s.limitLeft - d;
        if (std::fabs(excess) > std::fabs(worst))
            worst = excess;
    }
    return s.right * worst;
}

} // namespace lib4speed
