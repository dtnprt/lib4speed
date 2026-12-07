/* lib4speed physics: the car's contact with the ground plane, ported from the original (sub_4a0440 car_wheel_load_sign, sub_4968a0 + sub_4a00d0 ground height).
 * The original keeps ONE plane per polygon under the car (car+0x130 normal, car+0x148 a point on it, car+0x124 a 3x3 basis) and measures the distance of the car's BOX
 * (half sizes car+0x114/0x118/0x11c along the body axes) to that plane; the car touches the ground while the distance is below 0.6 (sub_4a2830), the original's rest value is 0. */
#pragma once

namespace lib4speed::physics {

struct GroundPlane {
    float normal[3] = {0, 1, 0};   // car+0x130 (game coordinates)
    float point[3] = {0, 0, 0};    // car+0x148
    float geo[3] = {0, 1, 0};      // the polygon's geometric normal (the original's collision polygon basis row 1, used by the gap handler of sub_4a1610 in the 0.5 mix with the previous basis)
    int quad = -1;                 // the road polygon the plane belongs to (-1: not a road polygon)
    float basis[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};   // the polygon's collision basis (rows right, up, forward): quantised and not exactly orthonormal, which matters (see polygonBasis)
};

/* sub_420230: the basis of a road polygon from its stored normal and forward vector (multiples of 1/32768): right = up x forward in 16.16 fixed point, nothing is normalised */
void polygonBasis(const float up[3], const float forward[3], float out[9]);
/* sub_4b7680: both bases as quaternions (sub_4b73c0), interpolated (sub_4b71e0), back to a matrix (sub_4b7590) */
void mixBasis(const float a[9], const float b[9], float t, float out[9]);

constexpr float kTouchDistance = 0.6f;   // sub_4a2830: distance >= 0.6 means the car is in the air

/* the original's surface grip table (0x55ed30, indexed by the polygon's surface type = FRD polyData.flags & 0x3f; verified with NFS3_SURF_PROBE on 128 Hometown polygons: types 1, 2, 3, 4, 10, 11 give 1.0, .75, .8, .98, .98, .95).
 * Types 0 and 14 are skipped by the ground handler (sub_4a1610): the polygon is not solid. */
inline float surfaceGrip(int type)
{
    static const float table[16] = {1.0f, 1.0f, 0.75f, 0.8f, 0.98f, 0.8f, 0.65f, 0.95f, 0.75f, 0.6f, 0.98f, 0.95f, 0.95f, 0.8f, 1.0f, 0.6f};
    return type < 0 ? 1.0f : table[type & 15];
}

/* sub_4a0440: n . (pos - point) - sum |n . axis_i| * half_i, axes = the body axes (rows right, up, forward), 100 when `frozen` (car+0x184) */
float boxGap(const GroundPlane& plane, const float pos[3], const float axes[9], const float half[3], bool frozen = false);

/* sub_4968a0 (via sub_4a00d0): world y of the car position projected onto the plane (along the plane normal) */
float planeHeight(const GroundPlane& plane, const float pos[3]);

} // namespace lib4speed::physics
