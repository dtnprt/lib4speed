/* nfs2se-trackinfo: loads an NFS II SE track with LibOpenNFS and prints what it contains.
 * Feasibility check for rendering the world from the original track files.
 *
 * Usage: nfs2se-trackinfo <track base path without extension>, e.g. .../tracks/se/tr00
 * (LibOpenNFS opens <base>.trk, <base>.col and <base>0m.qfs with lowercase names). */

#include <NFS2/NFS2Loader.h>
#include <Common/Logging.h>

#include <cstdio>
#include <string>
#include <limits>

int main(int argc, char* argv[])
{
    if (argc < 2)
    {
        std::fprintf(stderr, "usage: %s <track base path>\n", argv[0]);
        return 1;
    }
    using namespace LibOpenNFS;
    const Track track = NFS2::Loader<NFS2::PC>::LoadTrack(NFSVersion::NFS_2_SE, argv[1]);

    size_t trackVertices = 0, objectVertices = 0, trackEntities = 0, objectEntities = 0, neighbours = 0;
    glm::vec3 lo(std::numeric_limits<float>::max()), hi(-std::numeric_limits<float>::max());
    for (const TrackBlock& block : track.trackBlocks)
    {
        neighbours += block.neighbourIds.size();
        for (const TrackEntity& e : block.track)
        {
            ++trackEntities;
            trackVertices += e.geometry.m_vertices.size();
            for (const glm::vec3& v : e.geometry.m_vertices)
            {
                lo = glm::min(lo, v);
                hi = glm::max(hi, v);
            }
        }
        for (const TrackEntity& e : block.objects)
        {
            ++objectEntities;
            objectVertices += e.geometry.m_vertices.size();
        }
    }
    if (argc >= 4 && std::string(argv[2]) == "--dump-vertices")
    {
        /* raw TRK coordinates (16.16 fixed point, as the game uses them), one "x y z" per line */
        FILE* f = std::fopen(argv[3], "w");
        const glm::vec3 scale = NFS2::TRACK_SCALE_FACTOR;
        for (const TrackBlock& block : track.trackBlocks)
            for (const TrackEntity& e : block.track)
                for (const glm::vec3& v : e.geometry.m_vertices)
                    std::fprintf(f, "%.0f %.0f %.0f\n", double(v.x / scale.x), double(v.y / scale.y), double(v.z / scale.z));
        std::fclose(f);
    }
    if (argc >= 4 && std::string(argv[2]) == "--dump-uvdata")
    {
        /* per vertex: raw TRK x y z, alignment flags, quad corner, texture, kind (0 track, 1 object) */
        FILE* f = std::fopen(argv[3], "w");
        const glm::vec3 scale = NFS2::TRACK_SCALE_FACTOR;
        auto dump = [&](const TrackEntity& e, int kind) {
            const auto& g = e.geometry;
            for (size_t i = 0; i < g.m_vertices.size(); ++i)
            {
                const glm::vec3 v = (g.m_vertices[i] + g.position) / scale;
                const uint32_t dbg = i < g.m_debugData.size() ? g.m_debugData[i] : 0;
                const uint32_t tex = i < g.m_textureIndices.size() ? g.m_textureIndices[i] : 0;
                std::fprintf(f, "%.0f %.0f %.0f %u %u %u %d\n", double(v.x), double(v.y), double(v.z),
                             unsigned(dbg >> 8), unsigned(dbg & 0xff), unsigned(tex), kind);
            }
        };
        for (const TrackBlock& block : track.trackBlocks)
        {
            for (const TrackEntity& e : block.track) dump(e, 0);
            for (const TrackEntity& e : block.objects) dump(e, 1);
        }
        std::fclose(f);
    }
    if (argc >= 4 && std::string(argv[2]) == "--dump-tris")
    {
        /* per triangle: block, x y z for 3 vertices in game units (raw/65536), texture, alignment>>8 */
        FILE* f = std::fopen(argv[3], "w");
        const glm::vec3 scale = NFS2::TRACK_SCALE_FACTOR;
        for (const TrackBlock& block : track.trackBlocks)
            for (const TrackEntity& e : block.track)
            {
                const auto& g = e.geometry;
                for (size_t i = 0; i + 2 < g.m_vertices.size(); i += 3)
                {
                    std::fprintf(f, "%u", unsigned(block.id));
                    for (int k = 0; k < 3; ++k)
                    {
                        const glm::vec3 v = g.m_vertices[i + k] / scale / 65536.f;
                        std::fprintf(f, " %.3f %.3f %.3f", double(v.x), double(v.y), double(v.z));
                    }
                    std::fprintf(f, " %u\n", i < g.m_textureIndices.size() ? unsigned(g.m_textureIndices[i]) : 0u);
                }
            }
        std::fclose(f);
    }
    if (argc >= 4 && std::string(argv[2]) == "--dump-vroad")
    {
        /* per virtual road point: index, game units (raw / 65536) of position, forward, right, leftWall, rightWall */
        FILE* f = std::fopen(argv[3], "w");
        const glm::vec3 scale = NFS2::TRACK_SCALE_FACTOR;
        auto u = [&](const glm::vec3& v) { return glm::vec3(v.x / scale.x, v.y / scale.y, v.z / scale.z) / 65536.f; };
        for (size_t i = 0; i < track.virtualRoad.size(); ++i)
        {
            const auto& r = track.virtualRoad[i];
            const glm::vec3 p = u(r.position), l = u(r.leftWall), rw = u(r.rightWall);
            std::fprintf(f, "%zu pos %.2f %.2f %.2f fwd %.3f %.3f %.3f right %.3f %.3f %.3f left %.2f %.2f %.2f rightwall %.2f %.2f %.2f\n", i, double(p.x), double(p.y),
                         double(p.z), double(r.forward.x), double(r.forward.y), double(r.forward.z), double(r.right.x), double(r.right.y), double(r.right.z),
                         double(l.x), double(l.y), double(l.z), double(rw.x), double(rw.y), double(rw.z));
        }
        std::fclose(f);
    }
    std::printf("track %s: %u blocks (%zu loaded), %zu textures, %zu global objects, %zu virtual road points\n",
                track.name.c_str(), track.nBlocks, track.trackBlocks.size(), track.trackTextureAssets.size(),
                track.globalObjects.size(), track.virtualRoad.size());
    std::printf("track geometry: %zu entities, %zu vertices; objects: %zu entities, %zu vertices\n",
                trackEntities, trackVertices, objectEntities, objectVertices);
    std::printf("neighbour ids per block (average): %.1f\n",
                track.trackBlocks.empty() ? 0.0 : double(neighbours) / double(track.trackBlocks.size()));
    std::printf("bounds: (%g, %g, %g) .. (%g, %g, %g)\n", lo.x, lo.y, lo.z, hi.x, hi.y, hi.z);
    if (!track.trackBlocks.empty())
    {
        const TrackBlock& b = track.trackBlocks.front();
        std::printf("block 0: position (%g, %g, %g), %zu neighbours, first:", b.position.x, b.position.y, b.position.z,
                    b.neighbourIds.size());
        for (size_t i = 0; i < b.neighbourIds.size() && i < 12; ++i)
            std::printf(" %u", b.neighbourIds[i]);
        std::printf("\n");
    }
    return 0;
}
