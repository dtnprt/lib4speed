#include "car_collision.h"
#include "x87.h"

#include <cmath>

namespace lib4speed::physics {

namespace {

struct Frames {
    float ab[3][3];   // [i][j] = (a.axis i . b.axis j) * b.half j : the corners of b in the frame of a (0x5efee0..0x5eff00)
    float ba[3][3];   // [i][j] = (a.axis i . b.axis j) * a.half i : the corners of a in the frame of b (0x5efe90..0x5efeb0)
    float da[3], db[3];   // b.pos - a.pos in the frames of a and b (0x5efe60 / 0x5efe6c)
    float local[3];       // the last point tested (0x5eff04, 0x5efeb4, 0x5efeb8)
};

const glm::vec3& axis(const CarBody& c, int i) { return i == 0 ? c.right : i == 1 ? c.up : c.fwd; }
float dot3(const glm::vec3& a, const glm::vec3& b) { return dotX(&a.x, &b.x); }

bool inside(const float* p, const glm::vec3& half) { return !(p[2] > half.z || -half.z > p[2] || p[0] > half.x || -half.x > p[0] || p[1] > half.y || -half.y > p[1]); }

glm::vec3 corner(const CarBody& c, const float* s)
{
    glm::vec3 r;
    for (int k = 0; k < 3; ++k) r[k] = (((c.right[k] * c.half.x) * s[0] + c.pos[k]) + (c.up[k] * c.half.y) * s[1]) + (c.fwd[k] * c.half.z) * s[2];
    return r;
}

/* the point s (signs of the half sizes) of b tested against the box of a */
bool pointOfBInA(Frames& f, const CarBody& a, const float* s)
{
    for (int i = 0; i < 3; ++i) f.local[i] = ((s[0] * f.ab[i][0] + s[1] * f.ab[i][1]) + s[2] * f.ab[i][2]) + f.da[i];
    return inside(f.local, a.half);
}
bool pointOfAInB(Frames& f, const CarBody& b, const float* s)
{
    for (int j = 0; j < 3; ++j) f.local[j] = ((s[0] * f.ba[0][j] + s[1] * f.ba[1][j]) + s[2] * f.ba[2][j]) - f.db[j];
    return inside(f.local, b.half);
}

int detect(Frames& f, const CarBody& a, const CarBody& b, PairContact& out)   // sub_42f550
{
    static const float faces[6][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}, {-1, 0, 0}, {0, -1, 0}, {0, 0, -1}};
    static const float corners[8][3] = {{1, 1, 1}, {1, 1, -1}, {1, -1, 1}, {1, -1, -1}, {-1, 1, 1}, {-1, 1, -1}, {-1, -1, 1}, {-1, -1, -1}};
    for (const auto& s : faces)
        if (pointOfBInA(f, a, s))
        {
            out.normal = (b.right * s[0] + b.up * s[1]) + b.fwd * s[2];
            out.point = corner(b, s);
            return 1;
        }
    for (const auto& s : faces)
        if (pointOfAInB(f, b, s))
        {
            out.normal = -((a.right * s[0] + a.up * s[1]) + a.fwd * s[2]);
            out.point = corner(a, s);
            return 2;
        }
    for (const auto& s : corners)
        if (pointOfBInA(f, a, s)) { out.point = corner(b, s); return 3; }
    for (const auto& s : corners)
        if (pointOfAInB(f, b, s)) { out.point = corner(a, s); return 4; }
    return 0;
}

/* sub_42f8c0: the normal of a corner case. p owns the box the corner is in, q the corner */
glm::vec3 cornerNormal(const Frames& f, const CarBody& p, const CarBody& q, bool cornerOfA)
{
    const float dx = std::fabs(q.vel.x - p.vel.x), dy = std::fabs(q.vel.y - p.vel.y), dz = std::fabs(q.vel.z - p.vel.z);
    float m = dx;
    if (dy > m) m = dy;
    if (dz > m) m = dz;
    auto flip = [cornerOfA](float v) { return cornerOfA ? v > 0.f : v < 0.f; };
    glm::vec3 ax[3] = {p.right, p.up, p.fwd};
    if (double(m) > 15.0)                                   // [0x5373fc]: fast: the face the corner is moving along
    {
        for (int i = 0; i < 3; ++i) if (flip(f.local[i])) ax[i] = -ax[i];
        const float u = std::fabs(dot3(ax[0], q.vel)), v = std::fabs(dot3(ax[1], q.vel)), w = std::fabs(dot3(ax[2], q.vel));
        if (u > v && u > w) return ax[0];
        return v > w ? ax[1] : ax[2];
    }
    float t[3];                                             // slow: the nearest face
    for (int i = 0; i < 3; ++i) t[i] = f.local[i] < 0.f ? p.half[i] + f.local[i] : p.half[i] - f.local[i];
    const int k = (t[0] < t[1] && t[0] < t[2]) ? 0 : (t[1] < t[2] ? 1 : 2);
    return flip(f.local[k]) ? -ax[k] : ax[k];
}

void separate(CarBody& a, CarBody& b, glm::vec3 d)   // sub_42fe10: both cars a quarter of a metre apart along the line of centres, shared by the masses
{
    normaliseX(&d.x);
    const float inv = 1.f / (a.mass + b.mass);
    const float ka = float(-double(inv * b.mass) * 0.25);   // [0x537404]
    const float kb = float(0.25 * double(inv * a.mass));
    a.pos += d * ka;
    b.pos += d * kb;
}

bool detectAndSeparate(CarBody& a, CarBody& b, PairContact& out)   // sub_42fee0
{
    Frames f;
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
        {
            const float c = dot3(axis(a, i), axis(b, j));
            f.ab[i][j] = c * b.half[j];
            f.ba[i][j] = c * a.half[i];
        }
    bool any = false;
    for (int n = 0; n < 4; ++n)
    {
        const glm::vec3 d = b.pos - a.pos;
        for (int i = 0; i < 3; ++i) { f.da[i] = dot3(axis(a, i), d); f.db[i] = dot3(axis(b, i), d); }
        const int kind = detect(f, a, b, out);
        if (!kind) break;
        out.kind = kind;
        if (kind == 3) out.normal = cornerNormal(f, a, b, false);
        if (kind == 4) out.normal = cornerNormal(f, b, a, true);
        separate(a, b, d);
        any = true;
    }
    return any;
}

void respond(CarBody& a, CarBody& b, const glm::vec3& point, PairResult& r)   // sub_42f280
{
    const glm::vec3 ra = point - a.pos, rb = point - b.pos;
    const glm::vec3 va = glm::cross(a.angVel * 6.28318453f, ra) + a.vel;
    const glm::vec3 vb = glm::cross(b.angVel * 6.28318453f, rb) + b.vel;
    const glm::vec3 pa = (va - vb) * a.mass, pb = (vb - va) * b.mass;
    const glm::vec3 d = b.pos - a.pos;
    const float inv = 1.f / (a.mass + b.mass);
    auto push = [inv](CarBody& c, const glm::vec3& J, const glm::vec3& lever, PairHit& h)
    {
        c.impulse = applyImpulse(c, J, lever, inv * c.mass);
        h.tried = true;
        h.hit = c.impulse != 0.f;
        h.strong = h.hit && double(c.impulse) > 5.0;   // [0x5373f4]
    };
    if (dot3(d, pb) < 0.f) push(a, pb, ra, r.a);
    if (dot3(d, pa) > 0.f) push(b, pa, rb, r.b);
}

} // namespace

bool carsNear(const CarBody& a, const CarBody& b)
{
    const float reach = a.inertiaScale + b.inertiaScale;
    for (int i : {2, 0, 1})
        if (!(std::fabs(a.pos[i] - b.pos[i]) < reach)) return false;
    return true;
}

PairResult collideCars(CarBody& a, CarBody& b)
{
    PairResult r;
    for (int n = 32; n >= 0; --n)                       // sub_430c80
    {
        if (!detectAndSeparate(a, b, r.contact)) break;
        r.touched = true;
    }
    if (r.touched) respond(a, b, r.contact.point, r);
    return r;
}

} // namespace lib4speed::physics
