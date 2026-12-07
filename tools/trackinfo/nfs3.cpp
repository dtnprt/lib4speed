/* nfs3-trackinfo: loads an NFS III track with LibOpenNFS and prints what it contains (milestone-1 groundwork for lib4speed).
 * Usage: nfs3-trackinfo <track directory>, e.g. ".../gamedata/tracks/trk000"   (contains tr00.frd, tr00.col, tr000.qfs ...)
 * Optional: --dump-vertices <file>   one "x y z" (block position + local, loader units: raw FRD with x negated) per line for the static track geometry */

#include <NFS3/NFS3Loader.h>
#include <Common/Logging.h>

#include <cstdio>
#include <limits>
#include <string>

int main(int argc, char* argv[])
{
    if (argc < 2)
    {
        std::fprintf(stderr, "usage: %s <track directory> [--dump-vertices <file>]\n", argv[0]);
        return 1;
    }
    using namespace LibOpenNFS;
    const Track track = NFS3::Loader::LoadTrack(argv[1]);

    size_t trackVertices = 0, objectVertices = 0, trackEntities = 0, objectEntities = 0, neighbours = 0, lanes = 0;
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
    std::printf("blocks %zu, neighbour links %zu\n", track.trackBlocks.size(), neighbours);
    std::printf("track entities %zu (%zu vertices), object entities %zu (%zu vertices)\n", trackEntities, trackVertices, objectEntities, objectVertices);
    std::printf("bounds x %.1f..%.1f y %.1f..%.1f z %.1f..%.1f\n", double(lo.x), double(hi.x), double(lo.y), double(hi.y), double(lo.z), double(hi.z));
    std::printf("textures %zu\n", track.trackTextureAssets.size());
    std::printf("virtual road points %zu, global objects %zu, camera anim points %zu\n", track.virtualRoad.size(), track.globalObjects.size(), track.cameraAnimation.size());
    (void)lanes;
    if (argc >= 4 && std::string(argv[2]) == "--dump-vertices")
    {
        FILE* f = std::fopen(argv[3], "w");
        for (const TrackBlock& block : track.trackBlocks)
            for (const TrackEntity& e : block.track)
                for (const glm::vec3& v : e.geometry.m_vertices)
                {
                    /* vertices are block-local (raw - block centre); world = block position + local, in the loader's units (x negated) */
                    const glm::vec3 w = v + block.position;
                    std::fprintf(f, "%.4f %.4f %.4f\n", double(w.x), double(w.y), double(w.z));
                }
        std::fclose(f);
    }
    if (argc >= 4 && std::string(argv[2]) == "--dump-vroad")
    {
        /* virtual road: position (loader units, x negated), forward, right, left/right wall offsets per point */
        FILE* f = std::fopen(argv[3], "w");
        for (const TrackVRoad& r : track.virtualRoad)
            std::fprintf(f, "%.4f %.4f %.4f  %.4f %.4f %.4f  %.4f %.4f %.4f\n", double(r.position.x), double(r.position.y), double(r.position.z),
                         double(r.forward.x), double(r.forward.y), double(r.forward.z), double(r.right.x), double(r.right.y), double(r.right.z));
        std::fclose(f);
    }
    return 0;
}
