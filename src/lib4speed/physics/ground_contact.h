/* lib4speed physics: the car's contact with the ground plane, ported from the original (car_wheel_load_sign, ground height).
 * The original keeps ONE plane per polygon under the car (car+0x130 normal, car+0x148 a point on it, car+0x124 a 3x3 basis) and measures the distance of the car's BOX
 * (half sizes car+0x114/0x118/0x11c along the body axes) to that plane; the car touches the ground while the distance is below 0.6, the original's rest value is 0. */
#pragma once
#include "original_data.h"

namespace lib4speed::physics {

struct GroundPlane {
    float normal[3] = {0, 1, 0};   // car+0x130 (game coordinates)
    float point[3] = {0, 0, 0};    // car+0x148
    float geo[3] = {0, 1, 0};      // the polygon's geometric normal (the original's collision polygon basis row 1, used by the gap handler in the 0.5 mix with the previous basis)
    int quad = -1;                 // the road polygon the plane belongs to (-1: not a road polygon)
    float basis[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};   // the polygon's collision basis (rows right, up, forward): quantised and not exactly orthonormal, which matters (see polygonBasis)
};

/* the basis of a road polygon from its stored normal and forward vector (multiples of 1/32768): right = up x forward in 16.16 fixed point, nothing is normalised */
void polygonBasis(const float up[3], const float forward[3], float out[9]);
/* both bases as quaternions, interpolated, back to a matrix */
void mixBasis(const float a[9], const float b[9], float t, float out[9]);

constexpr float kTouchDistance = 0.6f;   // distance >= 0.6 means the car is in the air

/* the grip factor of a road surface type (FRD polyData.flags & 0x3f; checked against the original on 128 Hometown polygons). Types 0 and 14 are skipped by the
 * ground handler: the polygon is not solid. The values come from the player's nfs3.exe (original_data.h). */
inline float surfaceGrip(int type)
{
    return type < 0 ? 1.0f : originalData().surfaceGrip[type & 15];
}

/* n . (pos - point) - sum |n . axis_i| * half_i, axes = the body axes (rows right, up, forward), 100 when `frozen` (car+0x184) */
float boxGap(const GroundPlane& plane, const float pos[3], const float axes[9], const float half[3], bool frozen = false);

/* (via): world y of the car position projected onto the plane (along the plane normal) */
float planeHeight(const GroundPlane& plane, const float pos[3]);

} // namespace lib4speed::physics
