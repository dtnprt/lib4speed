/* lib4speed: the road polygons of a NFS III track in the structure the original's collision query walks: slices (8 per FRD block, posData) of quads. Game coordinates.
 * The walls of the original are quad EDGES: an edge of the quad under the car that has no drivable neighbour (sub_4304b0 with sub_41fd60 / sub_41f870 / sub_430350 / sub_430210). */
#pragma once
#include <glm/glm.hpp>
#include <cstdint>
#include <vector>

namespace lib4speed {

struct TrackQuad {
    glm::vec3 v[4];        // the polygon's vertices in file order (game coordinates)
    glm::vec3 normal{0.f, 1.f, 0.f};   // the polygon's stored plane normal (FRD vroadData, not normalised)
    glm::vec3 forward{0.f, 0.f, 1.f};  // the second vector of the same record; with the normal it spans the polygon's collision basis (sub_420230)
    uint8_t flags = 0;     // FRD polyData.flags: & 0x3f surface type, low nibble 0xe = never a neighbour
};
struct TrackSlice {
    uint32_t first = 0, count = 0;   // FRD posData: the quads of one road slice, in lateral order
    int link[2] = {-1, -1};          // FRD posData extraNeighbor1 / 2: other slices where the road forks or joins
    // the virtual road record of the slice (COL file, the original's table 0x5dd948), game coordinates
    glm::vec3 centre{0.f}, right{0.f};   // right: the signed bytes / 128 (length slightly below 1)
    glm::vec3 up{0.f, 1.f, 0.f}, forward{0.f, 0.f, 1.f};   // the record's other two vectors: the orientation of a car put back on the road
    float limitLeft = 0.f, limitRight = 0.f;   // distances along `right`
    float ceiling = 1000.f;                    // simhts.dat: height of the roof above the ground where the slice is covered
    uint8_t limitFlags = 0;                    // record byte 0x0e: low nibble != 0 = the right limit is active, high nibble the left one
};

/* a fixed object beside or on the road (FRD RefExtraObject of a track block), game coordinates */
struct TrackObject {
    glm::vec3 pos{0.f};
    float radius = 0.f;
    uint8_t type = 0;   // record byte 0x13: 2 knocked over by the first hit, 3 only a noise, else solid
    int block = 0, id = 0;   // the track block listing it, its number among the track's objects
};

class TrackQuads {
public:
    struct Cursor { int slice = -1, index = 0; bool valid() const { return slice >= 0; } };   // the quad under the car (the original's query record car+0xc)
    struct Wall { glm::vec3 normal{0.f}, point{0.f}; };

    void set(std::vector<TrackQuad> quads, std::vector<TrackSlice> slices);
    void setObjects(std::vector<TrackObject> objects) { m_objects = std::move(objects); }
    const std::vector<TrackObject>& objects() const { return m_objects; }
    bool empty() const { return m_slices.empty(); }
    int sliceCount() const { return int(m_slices.size()); }
    const TrackSlice& slice(int i) const { return m_slices[size_t(i)]; }
    /* moves the cursor to the quad under `p`; keeps it when no quad contains p */
    void follow(Cursor& c, const glm::vec3& p) const;
    /* the wall the box corner `corner` of a car at `carPos` (standing on the quad `c`) has crossed; false when the corner is on drivable ground or behind no wall edge */
    struct Query { bool found = false; int clamped = 0; Cursor at; };   // clamped: 1 / 2 = beyond the lower / upper end of the strip of quads
    // the quad under a point near the car, searched like the original (sub_41f6e0, 41e990, 41f500)
    Query query(const Cursor& car, const glm::vec3& p) const;
    int nearestSlice(int from, const glm::vec3& p) const;
    bool roofed(int slice, const glm::vec3& p) const;   // under a roof or in a tunnel (no rain on the road), sub_420bf0
    bool wall(const Cursor& c, const glm::vec3& carPos, bool airborne, const glm::vec3& corner, Wall& out) const;
    /* sub_4a0140: the hard road limit of the slice; returns the shift that brings the box corner farthest outside back (zero when all are inside) */
    glm::vec3 limitShift(const Cursor& c, const glm::vec3* corners, int count) const;
    const TrackQuad& quad(const Cursor& c) const { return m_quads[m_slices[size_t(c.slice)].first + uint32_t(c.index)]; }

private:
    bool find(const Cursor& near, const glm::vec3& p, Cursor& out) const;
    bool step(const Cursor& from, int edge, Cursor& out) const;   // sub_41f870
    bool drivable(const TrackQuad& q, float carY, bool airborne) const;   // !sub_430350

    std::vector<TrackQuad> m_quads;
    std::vector<TrackSlice> m_slices;
    std::vector<TrackObject> m_objects;
};

} // namespace lib4speed
