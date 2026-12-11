#include "scene.h"

#include <NFS3/NFS3Loader.h>
#include <NFS4/PC/NFS4Loader.h>
#include <NFS4/PC/FRD/FrdFile.h>
#include <NFS4/PC/FCE/FceFile.h>
#include <NFS2/GEO/GeoFile.h>
#include <NFS3/FRD/FrdFile.h>
#include <Shared/FSH/FshArchive.h>

#include <filesystem>

#include <algorithm>
#include <cctype>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/type_ptr.hpp>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <fstream>
#include <iterator>
#include <map>
#include <string>
#include <set>

namespace lib4speed {

namespace {

// the HRZ file is text: C-style comments followed by comma separated numbers; comments may also sit inside a value list
struct HrzToken { bool comment; std::string text; std::vector<float> numbers; };

std::vector<HrzToken> tokenizeHrz(const std::string& text)
{
    std::vector<HrzToken> tokens;
    size_t i = 0;
    while (i < text.size())
    {
        if (text.compare(i, 2, "/*") == 0)
        {
            const size_t end = text.find("*/", i + 2);
            tokens.push_back({true, text.substr(i + 2, end == std::string::npos ? std::string::npos : end - i - 2), {}});
            i = end == std::string::npos ? text.size() : end + 2;
        }
        else if ((text[i] >= '0' && text[i] <= '9') || text[i] == '-' || text[i] == '.')
        {
            char* endp = nullptr;
            const float v = std::strtof(text.c_str() + i, &endp);
            if (tokens.empty() || tokens.back().comment)
                tokens.push_back({false, {}, {}});
            tokens.back().numbers.push_back(v);
            i = size_t(endp - text.c_str());
        }
        else
            ++i;
    }
    return tokens;
}

// the first `count` numbers after the comment that contains `key`, skipping inline comments
bool hrzNumbers(const std::vector<HrzToken>& tokens, const char* key, size_t count, std::vector<float>& out)
{
    for (size_t t = 0; t < tokens.size(); ++t)
    {
        if (!tokens[t].comment || tokens[t].text.find(key) == std::string::npos)
            continue;
        out.clear();
        for (size_t u = t + 1; u < tokens.size() && out.size() < count; ++u)
            if (!tokens[u].comment)
                out.insert(out.end(), tokens[u].numbers.begin(), tokens[u].numbers.end());
        return out.size() >= count;
    }
    return false;
}

void loadSky(const std::string& trackDirectory, SkyParams& sky)
{
    namespace fs = std::filesystem;
    std::string base;
    for (const auto& e : fs::directory_iterator(trackDirectory))
    {
        const std::string n = e.path().filename().string();
        if (n.size() == 9 && n[0] == '3' && n.substr(5) == ".hrz" && n.compare(1, 2, "tr") == 0)   // 3trNN.hrz (clear day); 3trNNn/w variants are longer
            base = e.path().string();
    }
    if (base.empty())
        return;
    std::ifstream in(base, std::ios::binary);
    const std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    const auto tokens = tokenizeHrz(text);
    std::vector<float> v;
    if (hrzNumbers(tokens, "r,g,b value at top of Gourad shaded SKY", 3, v))
        for (int i = 0; i < 3; ++i) sky.top[i] = v[size_t(i)] / 255.f;
    if (hrzNumbers(tokens, "r,g,b values for base of Gourad shaded SKY", 6, v))
        for (int i = 0; i < 3; ++i) { sky.baseSun[i] = v[size_t(i)] / 255.f; sky.baseOpposite[i] = v[size_t(i) + 3] / 255.f; }
    if (hrzNumbers(tokens, "Fog Color", 5, v))
    {
        for (int i = 0; i < 3; ++i) sky.fog[i] = v[size_t(i)] / 255.f;
        sky.fogDensity = v[3] / 100.f;
        // original fog table (captured with nfs3hp): table(w) = hometown(w / s), 50 % point at about 346.4 - 3.45 * density(%) game units
        sky.fogScale = (346.4f - 3.45f * v[3]) / (346.4f - 3.45f * 5.f);
    }
    sky.valid = true;
}

std::set<uint32_t> g_additiveLayers;   // texture layers drawn additively (flag 0x8000 in Vertex::layer>>16)

void addEntity(Scene& scene, const LibOpenNFS::TrackEntity& e, const glm::vec3& origin, const std::map<uint32_t, uint32_t>& layerOf,
               glm::vec3& lo, glm::vec3& hi, glm::vec3& sum, size_t& n)
{
    const LibOpenNFS::TrackGeometry& g = e.geometry;
    if (getenv("L4S_FLAG_STATS"))   // debug: histogram of (entity type, flags) with a sample layer and brightness
    {
        static std::map<std::pair<int, uint32_t>, int> stats;
        const int count = ++stats[{int(e.type), e.flags}];
        if (count <= 2)
            fprintf(stderr, "flagstat type %d flags 0x%x: first layer %u origin %.1f %.1f %.1f verts %zu\n", int(e.type), e.flags,
                    g.m_textureIndices.empty() ? 0u : g.m_textureIndices[0], double(origin.x), double(origin.y), double(origin.z), g.m_vertices.size());
    }
    if (const char* dbg = getenv("L4S_DEBUG_LAYER"))   // debug: which entity kind uses a texture
        for (size_t i = 0; i < g.m_textureIndices.size(); i += 6)
        {
            const auto it = layerOf.find(g.m_textureIndices[i]);
            if (it != layerOf.end() && it->second == uint32_t(atoi(dbg)))
            {
                fprintf(stderr, "layer %s: entity type %d id %u flags 0x%x origin %.1f %.1f %.1f anim %zu\n", dbg, int(e.type), e.entityID, e.flags, double(origin.x), double(origin.y), double(origin.z), e.animKeyframes.size());
                break;
            }
        }
    const size_t count = g.m_vertices.size() / 3 * 3;
    static const char* hide = getenv("L4S_HIDE_LAYER");   // debug: leave out triangles of one texture layer
    for (size_t i = 0; i < count; ++i)
    {
        if (hide && i < g.m_textureIndices.size())
        {
            const auto h = layerOf.find(g.m_textureIndices[i]);
            if (h != layerOf.end() && h->second == uint32_t(atoi(hide)))
                continue;   // whole triangles: i advances in steps of 3 below only if all three share a layer (true for our quads)
        }
        Vertex v{};
        const glm::vec3 p = g.m_vertices[i] + origin;
        v.pos[0] = p.x; v.pos[1] = p.y; v.pos[2] = p.z;
        if (i < g.m_uvs.size()) { v.uv[0] = g.m_uvs[i].x; v.uv[1] = g.m_uvs[i].y; }
        if (i < g.m_shadingData.size())
            for (int c = 0; c < 4; ++c) v.shade[c] = g.m_shadingData[i][c];
        else
            v.shade[0] = v.shade[1] = v.shade[2] = v.shade[3] = 1.f;
        if (i < g.m_normals.size()) { v.normal[0] = g.m_normals[i].x; v.normal[1] = g.m_normals[i].y; v.normal[2] = g.m_normals[i].z; }
        const auto it = i < g.m_textureIndices.size() ? layerOf.find(g.m_textureIndices[i]) : layerOf.end();
        const uint32_t texLayer = it == layerOf.end() ? 0u : it->second;
        v.layer = texLayer | (((i < g.m_debugData.size() ? g.m_debugData[i] & 0x7fffu : 0u) | (g_additiveLayers.count(texLayer) ? 0x8000u : 0u)) << 16);   // layer | polygon flags << 16
        scene.vertices.push_back(v);
        lo = glm::min(lo, p); hi = glm::max(hi, p); sum += p; ++n;
    }
}

} // namespace

namespace {

bool loadScene(const std::string& trackDirectory, Scene& scene, std::string& error, bool nfs4)
{
    try
    {
        const LibOpenNFS::Track track = nfs4 ? LibOpenNFS::NFS4::Loader::LoadTrack(trackDirectory) : LibOpenNFS::NFS3::Loader::LoadTrack(trackDirectory);
        scene = Scene{};
        scene.models.push_back({1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1});   // model 0 = identity
        scene.name = track.name;
        loadSky(trackDirectory, scene.sky);
        {   // chrome reflection map of the track for the cars
            LibOpenNFS::Shared::FshArchive skyFsh;
            std::filesystem::path skyPath = std::filesystem::path(trackDirectory) / "sky.fsh";   // NFS III; NFS4: sky.qfs (QFS compressed)
            for (const char* n : {"sky.qfs", "SKY.QFS"})
                if (!std::filesystem::exists(skyPath)) skyPath = std::filesystem::path(trackDirectory) / n;
            if (std::filesystem::exists(skyPath) && skyFsh.Load(skyPath.string()))
                if (const auto* chrd = skyFsh.GetTexture(std::string("CHRD")))
                {
                    scene.carEnv.width = chrd->Width();
                    scene.carEnv.height = chrd->Height();
                    scene.carEnv.texels = chrd->ToRGBA();
                    std::fprintf(stderr, "car reflection map: %s (%ux%u)", skyPath.filename().string().c_str(), scene.carEnv.width, scene.carEnv.height); std::fputc(10, stderr);
                }
            if (std::filesystem::exists(skyPath) && skyFsh.TextureCount())
            {
                if (const auto* cld = skyFsh.GetTexture(std::string("CLDD")))
                {
                    scene.cloud.width = cld->Width(); scene.cloud.height = cld->Height(); scene.cloud.texels = cld->ToRGBA();
                }
                if (const auto* sun = skyFsh.GetTexture(std::string("SUND")))
                {
                    scene.sun.width = sun->Width(); scene.sun.height = sun->Height(); scene.sun.texels = sun->ToRGBA();
                }
            }
        }

        if (getenv("L4S_FSH_INFO"))
        {
            LibOpenNFS::Shared::FshArchive a;
            if (a.Load(track.texturePath))
                for (size_t i = 0; i < a.TextureCount(); ++i)
                    fprintf(stderr, "fsh %zu name '%s' %ux%u format %d alpha %d\n", i, a.GetTexture(i).Name().c_str(), unsigned(a.GetTexture(i).Width()), unsigned(a.GetTexture(i).Height()), int(a.GetTexture(i).Format()), int(a.GetTexture(i).HasAlpha()));
        }
        /* texture array: every asset padded to the largest one (the loader scaled the UVs for exactly this layout) */
        uint32_t maxW = 1, maxH = 1;
        for (const auto& [id, t] : track.trackTextureAssets)
            { maxW = std::max(maxW, t.width); maxH = std::max(maxH, t.height); }
        /* lane textures (road markings) are not in the track QFS: they come from gamedata/render/pc/sfx.fsh, index = qfsIndex + 9 */
        /* NFS4: the particle sprites are in DATA/GAMEART/SFX.FSH (SP01..SP15, SN01..SN15; loaded by name "%ssfx.fsh") */
        LibOpenNFS::Shared::FshArchive sfx;
        std::filesystem::path sfxPath = std::filesystem::path(trackDirectory) / ".." / ".." / "render" / "pc" / "sfx.fsh";
        if (nfs4)
        {
            sfxPath.clear();
            std::error_code ec;
            // trackDirectory is the folder of lower case links (loadNfs4Scene): the real folder is where tr.frd points to
            const std::filesystem::path real = std::filesystem::canonical(std::filesystem::path(trackDirectory) / "tr.frd", ec).parent_path();
            for (const auto& e : std::filesystem::directory_iterator(real.parent_path().parent_path() / "GAMEART", ec))
            {
                std::string n = e.path().filename().string();
                for (char& ch : n) ch = char(std::tolower(static_cast<unsigned char>(ch)));
                if (n == "sfx.fsh") sfxPath = e.path();
            }
        }
        const bool haveSfx = !sfxPath.empty() && std::filesystem::exists(sfxPath) && sfx.Load(sfxPath.string());
        std::map<uint32_t, std::vector<uint8_t>> laneData;
        for (const auto& [id, t] : track.trackTextureAssets)
            if (!nfs4 && !t.HasPixelData() && haveSfx && id + 9 < sfx.TextureCount())
                laneData[id] = sfx.GetTexture(id + 9).ToRGBA();
        std::map<uint32_t, uint32_t> layerOf;
        uint32_t layers = 1;   // layer 0 = white
        for (const auto& [id, t] : track.trackTextureAssets)
            if (t.HasPixelData() || laneData.count(id))
                { layerOf[id] = layers++; if (getenv("L4S_FSH_INFO")) fprintf(stderr, "layer %u = qfs %u (frd %ux%u)\n", layers - 1, id, t.width, t.height); }
        /* the particle sprites (sfx.fsh SP01..SP13, at night SN01..SN13; NFS4 up to 15) get layers of their own */
        std::vector<std::pair<uint32_t, const LibOpenNFS::Shared::FshTexture*>> sprites;
        if (haveSfx)
            for (int night = 0; night < 2; ++night)
                for (int t = 1; t < kParticleTypes; ++t)
                {
                    char name[8];
                    std::snprintf(name, sizeof(name), night ? "SN%02d" : "SP%02d", t);
                    if (const auto* tex = sfx.GetTexture(std::string(name)))
                    {
                        scene.particleLayer[night][t] = layers;
                        scene.particleUv[night][t][0] = float(std::min<uint32_t>(tex->Width(), maxW)) / float(maxW);
                        scene.particleUv[night][t][1] = float(std::min<uint32_t>(tex->Height(), maxH)) / float(maxH);
                        sprites.push_back({layers++, tex});
                    }
                }
        if (haveSfx && nfs4)
            if (const auto* tex = sfx.GetTexture(std::string("shad")))
            {   // the cars' shadow (with the texture)
                scene.shadowLayer = layers;
                scene.shadowUv[0] = float(std::min<uint32_t>(tex->Width(), maxW)) / float(maxW);
                scene.shadowUv[1] = float(std::min<uint32_t>(tex->Height(), maxH)) / float(maxH);
                sprites.push_back({layers++, tex});
            }
        if (haveSfx && nfs4)
            if (const auto* tex = sfx.GetTexture(std::string("spkb")))
            {   // the spike strips (with the texture; "spk8" at low detail)
                scene.spikeLayer = layers;
                scene.spikeUv[0] = float(std::min<uint32_t>(tex->Width(), maxW)) / float(maxW);
                scene.spikeUv[1] = float(std::min<uint32_t>(tex->Height(), maxH)) / float(maxH);
                sprites.push_back({layers++, tex});
            }
        scene.texWidth = maxW; scene.texHeight = maxH; scene.texLayers = layers;
        scene.texels.assign(size_t(maxW) * maxH * 4 * layers, 255);
        /* the FRD texture blocks sometimes disagree with the FSH about the size (7x7 against 8x8): the pixel data has the FSH size */
        LibOpenNFS::Shared::FshArchive trackFsh;
        const bool haveTrackFsh = trackFsh.Load(track.texturePath, nfs4);   // NFS4: without the mirrored doubles, as the loader counts the ids
        g_additiveLayers.clear();
        for (const auto& [id, t] : track.trackTextureAssets)
        {
            const std::vector<uint8_t>& src_data = t.HasPixelData() ? t.data : laneData[id];
            if (src_data.empty() || !layerOf.count(id))
                continue;
            uint32_t sw = t.width, sh = t.height;
            if (t.HasPixelData() && haveTrackFsh && id < trackFsh.TextureCount())
            {
                sw = trackFsh.GetTexture(id).Width();
                sh = trackFsh.GetTexture(id).Height();
            }
            else if (!nfs4 && !t.HasPixelData() && haveSfx && id + 9 < sfx.TextureCount())
            {
                sw = sfx.GetTexture(id + 9).Width();
                sh = sfx.GetTexture(id + 9).Height();
            }
            /* HEURISTIC (no blend flag found in the data): the light shafts through the covered-bridge windows of Hometown use a plain grey ramp (hometown qfs 21: 16x16, 2..88 left to
             * right, identical rows). Textures of that kind (grey, every row the same, steadily rising or falling) are drawn additively. */
            if (t.HasPixelData() && sw >= 8 && sh >= 4 && !getenv("L4S_NO_GODRAYS") && src_data.size() >= size_t(sw) * sh * 4)
            {
                bool ramp = true;
                std::vector<float> column(sw, 0.f);
                for (uint32_t x = 0; x < sw; ++x)
                {
                    for (uint32_t y = 0; y < sh; ++y)
                    {
                        const uint8_t* q = &src_data[(size_t(y) * sw + x) * 4];
                        if (std::abs(int(q[0]) - int(q[1])) > 6 || std::abs(int(q[1]) - int(q[2])) > 6)
                            ramp = false;
                        column[x] += float(q[0]) / float(sh);
                    }
                }
                int rising = 0, falling = 0;
                for (uint32_t x = 1; x < sw; ++x)
                {
                    rising += column[x] > column[x - 1] + 0.5f;
                    falling += column[x] < column[x - 1] - 0.5f;
                }
                for (uint32_t y = 0; y < sh && ramp; ++y)
                    for (uint32_t x = 0; x < sw; ++x)
                        if (std::fabs(float(src_data[(size_t(y) * sw + x) * 4]) - column[x]) > 14.f)
                            ramp = false;
                const float range = std::fabs(column[sw - 1] - column[0]);
                if (getenv("L4S_FSH_INFO") && (ramp || id == 21))
                    fprintf(stderr, "ramp test qfs %u %ux%u ramp %d rising %d falling %d range %.0f\n", id, sw, sh, int(ramp), rising, falling, double(range));
                if (ramp && range >= 40.f && ((rising >= int(sw) - 3 && falling <= 1) || (falling >= int(sw) - 3 && rising <= 1)))
                    g_additiveLayers.insert(layerOf[id]);
            }
            uint8_t* layer = scene.texels.data() + size_t(layerOf[id]) * maxW * maxH * 4;
            std::fill(layer, layer + size_t(maxW) * maxH * 4, uint8_t(0));
            const uint32_t cw = std::min(sw, maxW), ch = std::min(sh, maxH);
            for (uint32_t y = 0; y < ch; ++y)
                for (uint32_t x = 0; x < cw; ++x)
                {
                    const size_t src = (size_t(y) * sw + x) * 4;
                    if (src + 3 < src_data.size())
                        std::copy_n(src_data.data() + src, 4, layer + (size_t(y) * maxW + x) * 4);
                }
            /* the texture sits in the top-left corner of a larger layer: replicate its edge pixels into the padding so bilinear/mip filtering at the
             * texture border does not blend in transparent black (dark seams and holes between neighbouring quads) */
            if (cw && ch && !getenv("L4S_NO_EDGEFILL"))
            {
                for (uint32_t y = 0; y < ch; ++y)
                    for (uint32_t x = cw; x < maxW; ++x)
                        std::copy_n(layer + (size_t(y) * maxW + (cw - 1)) * 4, 4, layer + (size_t(y) * maxW + x) * 4);
                for (uint32_t y = ch; y < maxH; ++y)
                    std::copy_n(layer + size_t(ch - 1) * maxW * 4, size_t(maxW) * 4, layer + size_t(y) * maxW * 4);
            }
        }

        for (const auto& [layerIndex, tex] : sprites)
        {
            const std::vector<uint8_t> rgba = tex->ToRGBA();
            const uint32_t sw = tex->Width(), sh = tex->Height();
            uint8_t* layer = scene.texels.data() + size_t(layerIndex) * maxW * maxH * 4;
            std::fill(layer, layer + size_t(maxW) * maxH * 4, uint8_t(0));
            for (uint32_t y = 0; y < std::min(sh, maxH); ++y)
                for (uint32_t x = 0; x < std::min(sw, maxW); ++x)
                    if ((size_t(y) * sw + x) * 4 + 3 < rgba.size())
                        std::copy_n(rgba.data() + (size_t(y) * sw + x) * 4, 4, layer + (size_t(y) * maxW + x) * 4);
        }
        for (const LibOpenNFS::TrackVRoad& r : track.virtualRoad)   // the virtual road as ground and boundary for the cars
        {
            RoadPointData d;
            for (int k = 0; k < 3; ++k) { d.position[k] = r.position[k]; d.forward[k] = r.forward[k]; d.up[k] = r.normal[k]; }
            d.distLeft = glm::length(r.leftWall);
            d.distRight = glm::length(r.rightWall);
            for (int k = 0; k < 3; ++k) d.right[k] = r.right[k];
            d.limitFlags = uint8_t(r.unknown >> 16);
            scene.road.push_back(d);
        }
        if (getenv("L4S_DEBUG_ROAD"))   // debug: the virtual road
            for (size_t i = 0; i < track.virtualRoad.size() && i < 12; ++i)
            {
                const auto& r = track.virtualRoad[i];
                const glm::vec3 nxt = i + 1 < track.virtualRoad.size() ? track.virtualRoad[i + 1].position : r.position;
                fprintf(stderr, "vroad %zu pos %.2f %.2f %.2f fwd %.3f %.3f %.3f up %.3f %.3f %.3f right %.3f %.3f %.3f leftWall %.2f %.2f %.2f (len %.2f) rightWall %.2f %.2f %.2f (len %.2f) step %.2f\n", i, double(r.position.x), double(r.position.y), double(r.position.z),
                        double(r.forward.x), double(r.forward.y), double(r.forward.z), double(r.normal.x), double(r.normal.y), double(r.normal.z), double(r.right.x), double(r.right.y), double(r.right.z),
                        double(r.leftWall.x), double(r.leftWall.y), double(r.leftWall.z), double(glm::length(r.leftWall)), double(r.rightWall.x), double(r.rightWall.y), double(r.rightWall.z), double(glm::length(r.rightWall)), double(glm::length(nxt - r.position)));
            }
        if (getenv("L4S_DEBUG_INVENTORY"))   // debug: how much of the track data the viewer does not use yet
        {
            size_t anim = 0, lights = 0, sounds = 0, lanes = 0, lightEntities = 0, dynamicObj = 0;
            for (const LibOpenNFS::TrackBlock& b : track.trackBlocks)
            {
                lights += b.lights.size(); sounds += b.sounds.size(); lanes += b.lanes.size();
                for (const auto& e : b.objects) { anim += e.animKeyframes.empty() ? 0 : 1; dynamicObj += e.dynamic ? 1 : 0; }
            }
            size_t gAnim = 0;
            for (const auto& e : track.globalObjects) gAnim += e.animKeyframes.empty() ? 0 : 1;
            fprintf(stderr, "inventory: blocks %zu, lights %zu, sounds %zu, animated block objects %zu (dynamic %zu), global objects %zu (animated %zu), vroad %zu, camera anim points %zu, lane entities %zu\n",
                    track.trackBlocks.size(), lights, sounds, anim, dynamicObj, track.globalObjects.size(), gAnim, track.virtualRoad.size(), track.cameraAnimation.size(), lanes);
            (void)lightEntities;
        }
        // the FRD's per polygon vroad vectors (the original's ground plane normals): LibOpenNFS parses them but does not pass them on
        LibOpenNFS::NFS3::FrdFile frd;
        bool frdLoaded = false;
        size_t blockIndex = 0;
        std::vector<char> ceilings;   // simhts.dat: one float per road slice
        {
            std::ifstream hf(trackDirectory + "/simhts.dat", std::ios::binary);
            if (hf) ceilings.assign(std::istreambuf_iterator<char>(hf), std::istreambuf_iterator<char>());
        }
        std::FILE* polyDump = getenv("L4S_POLY_DUMP") ? std::fopen(getenv("L4S_POLY_DUMP"), "w") : nullptr;
        if (!nfs4)   // (NFS4's FRD has another layout: no quads, slices or objects from it yet)
        {
            std::error_code ec;
            for (const auto& entry : std::filesystem::directory_iterator(trackDirectory, ec))
            {
                std::string name = entry.path().filename().string();
                std::transform(name.begin(), name.end(), name.begin(), [](unsigned char c) { return char(std::tolower(c)); });
                if (name.size() > 4 && name.compare(name.size() - 4, 4, ".frd") == 0 && name.find("_") == std::string::npos)
                { frdLoaded = LibOpenNFS::NFS3::FrdFile::Load(entry.path().string(), frd); break; }
            }
        }
        LibOpenNFS::NFS4::FrdFile frd4;
        bool frd4Loaded = false;
        if (nfs4)   // NFS4: the fixed objects of the blocks (the RefExtraObject layout of NFS III; its type byte is LibOpenNFS's 'collision')
        {
            if ((frd4Loaded = LibOpenNFS::NFS4::FrdFile::Load(trackDirectory + "/tr.frd", frd4)))
            {
                if (getenv("L4S_DEBUG_OBJECTS"))
                    for (size_t b = 0; b < frd4.trackBlocks.size(); ++b)
                        for (size_t c = 0; c < frd4.trackBlocks[b].extraObjects.size(); ++c)
                            for (const auto& h : frd4.trackBlocks[b].extraObjects[c].objectHeaders)
                                if (h.type == 4 && h.index < frd4.trackBlocks[b].xobj.size())
                                {
                                    const auto& r = frd4.trackBlocks[b].xobj[h.index];
                                    fprintf(stderr, "nfs4 xobjhdr block %zu chunk %zu type %u index %u pt %.2f %.2f %.2f ref %d %.2f %.2f %.2f coll 0x%x\n", b, c, h.type, h.index, double(h.pt.x), double(h.pt.y), double(h.pt.z),
                                            int(r.globalno), r.pt.x / 65536.0, r.pt.y / 65536.0, r.pt.z / 65536.0, unsigned(r.collision));
                                }
                if (getenv("L4S_DEBUG_OBJECTS"))
                    for (size_t v = 0; v < frd4.vroadBlocks.size(); ++v)
                        fprintf(stderr, "nfs4 vroad %zu %.2f %.2f %.2f walls %.2f %.2f\n", v, double(frd4.vroadBlocks[v].refPt.x), double(frd4.vroadBlocks[v].refPt.y), double(frd4.vroadBlocks[v].refPt.z),
                                double(frd4.vroadBlocks[v].leftWall), double(frd4.vroadBlocks[v].rightWall));
                for (size_t b = 0; b < frd4.trackBlocks.size(); ++b)
                    for (const auto& x : frd4.trackBlocks[b].xobj)
                    {
                        // the original (car_collide_track_objects, object_hit_kind) tests only the objects
                        // (byte 0x13 & 3) != 0: 1 solid (radius word halved), 2 knocked over by a fast hit (radius doubled), 3 the second
                        // kind of hit; given here as the NFS III types of the driving model (2 knocked over, 3 noise, else solid)
                        const int kind = x.collision & 3;
                        if (kind == 0) continue;
                        TrackObject o;
                        o.pos = glm::vec3(float(x.pt.x), float(x.pt.y), float(x.pt.z)) * (1.f / 65536.f);
                        int word = int16_t(x.unknown1);
                        if (kind == 1) word >>= 1; else if (kind == 2) word *= 2;
                        o.radius = float(int16_t(word)) / 256.f;
                        o.type = uint8_t(kind == 1 ? 1 : kind == 2 ? 2 : 3);
                        o.block = int(b); o.id = int(x.globalno);
                        scene.trackObjects.push_back(o);
                        if (getenv("L4S_DEBUG_ROAD") && (scene.trackObjects.size() <= 12 || getenv("L4S_DEBUG_OBJECTS")))
                            fprintf(stderr, "nfs4 object block %zu id %d type 0x%x radius %.2f at %.2f %.2f %.2f (vroad 8*block %.2f %.2f %.2f)\n", b, o.id, unsigned(o.type), double(o.radius), double(o.pos.x), double(o.pos.y), double(o.pos.z),
                                    8 * b < frd4.vroadBlocks.size() ? double(frd4.vroadBlocks[8 * b].refPt.x) : 0.0, 8 * b < frd4.vroadBlocks.size() ? double(frd4.vroadBlocks[8 * b].refPt.y) : 0.0,
                                    8 * b < frd4.vroadBlocks.size() ? double(frd4.vroadBlocks[8 * b].refPt.z) : 0.0);
                    }
            }
        }
        glm::vec3 lo(1e30f), hi(-1e30f), sum(0);
        size_t n = 0;
        for (const LibOpenNFS::TrackBlock& block : track.trackBlocks)
        {
            DrawRange r;
            r.first = uint32_t(scene.vertices.size());
            glm::vec3 blo(1e30f), bhi(-1e30f), bsum(0);
            size_t bn = 0;
            for (const auto& e : block.track)   addEntity(scene, e, e.geometry.position, layerOf, blo, bhi, bsum, bn);
            size_t entityIndex = 0;
            if (frdLoaded && blockIndex < frd.trackBlocks.size() && !block.track.empty())
            {   // the quads of the first chunk (6 vertices per quad) and the slices of the block (posData)
                const auto& tb = frd.trackBlocks[blockIndex];
                const auto& g = block.track.front().geometry;
                const uint32_t base = uint32_t(scene.trackQuads.size());
                for (size_t i = 0; i + 5 < g.m_vertices.size(); i += 6)
                {
                    TrackQuad q;
                    static const int corner[4] = {1, 0, 5, 2};   // the file order of the quad (checked against the original's query record at Hometown tick 188)
                    // the vertices straight from the file (game coordinates): the mesh stores them relative to the block centre, and adding it back rounds them
                    const auto& chunk = frd.polygonBlocks.at(blockIndex).poly[4];
                    for (int k = 0; k < 4; ++k)
                    {
                        if (i / 6 < chunk.size()) q.v[k] = tb.vert.at(size_t(chunk[i / 6].vertex[quadToTriVertNumbers[size_t(corner[k])]]));
                        const glm::vec3 w = g.m_vertices[i + size_t(corner[k])] + block.track.front().geometry.position;
                        if (i / 6 >= chunk.size() || glm::length(q.v[k] - glm::vec3(-w.x, w.y, w.z)) > 0.01f) q.v[k] = glm::vec3(-w.x, w.y, w.z);
                        // the original works with the corners in 16.16 fixed point (rounded to nearest): checked against its plane point car+0x148
                        for (int c = 0; c < 3; ++c) q.v[k][c] = float(std::nearbyint(double(q.v[k][c]) * 65536.0) / 65536.0);
                    }
                    q.flags = i / 6 < tb.polyData.size() ? tb.polyData[i / 6].flags : uint8_t(0);
                    if (i / 6 < tb.polyData.size() && size_t(tb.polyData[i / 6].vroadEntry) < tb.vroadData.size())
                    {
                        const auto& vr = tb.vroadData[tb.polyData[i / 6].vroadEntry];   // file order (x, up, z), see below
                        q.normal = glm::vec3(float(int16_t(vr.xNorm)), float(int16_t(vr.zNorm)), float(int16_t(vr.yNorm))) * (1.f / 32768.f);
                        q.forward = glm::vec3(float(int16_t(vr.xForw)), float(int16_t(vr.zForw)), float(int16_t(vr.yForw))) * (1.f / 32768.f);
                    }
                    scene.trackQuads.push_back(q);
                }
                for (const auto& x : tb.xobj)
                {
                    TrackObject o;
                    o.pos = glm::vec3(float(x.pt.x), float(x.pt.y), float(x.pt.z)) * (1.f / 65536.f);   // file order = game coordinates
                    int word = int16_t(x.unknown1);
                    const int low = uint8_t(x.unknown3) & 0x0f;
                    if (low == 1) word >>= 1; else if (low == 2) word *= 2;
                    o.radius = float(int16_t(word)) / 256.f;
                    o.type = uint8_t(x.unknown3);
                    o.block = int(blockIndex); o.id = int(x.globalno);
                    scene.trackObjects.push_back(o);
                }
                for (const auto& ps : tb.posData)
                {
                    TrackSlice sl{base + ps.polygon, ps.nPolygons};
                    sl.link[0] = ps.extraNeighbor1; sl.link[1] = ps.extraNeighbor2;
                    const size_t k = scene.trackSlices.size();   // slices and virtual road points have the same index
                    if (k < scene.road.size())
                    {
                        const RoadPointData& rd = scene.road[k];
                        // the original keeps the record in 16.16 fixed point; LibOpenNFS lifts the road points by 0.2
                        const auto q16 = [](float v) { return float(std::nearbyint(double(v) * 65536.0) / 65536.0); };
                        sl.centre = glm::vec3(q16(-rd.position[0]), q16(rd.position[1] - 0.2f), q16(rd.position[2]));
                        sl.up = glm::vec3(-rd.up[0], rd.up[1], rd.up[2]);
                        sl.forward = glm::vec3(-rd.forward[0], rd.forward[1], rd.forward[2]);
                        sl.right = glm::vec3(rd.right[0], rd.right[1], rd.right[2]);   // unlike the positions LibOpenNFS leaves this vector in game coordinates (checked against the table)
                        const float len = glm::length(sl.right);
                        if (len > 0.5f) { sl.limitLeft = q16(rd.distLeft / len); sl.limitRight = q16(rd.distRight / len); sl.limitFlags = rd.limitFlags; }
                    }
                    if (4 * k + 4 <= ceilings.size()) std::memcpy(&sl.ceiling, ceilings.data() + 4 * k, 4);
                    scene.trackSlices.push_back(sl);
                }
            }
            for (const auto& e : block.track)   // the same polygons are the ground for the driving model
            {
                const auto& g = e.geometry;
                for (size_t i = 0; i + 2 < g.m_vertices.size(); i += 3)
                {
                    for (int k = 0; k < 3; ++k)
                    {
                        const glm::vec3 w = g.m_vertices[i + size_t(k)] + e.geometry.position;
                        scene.groundTriangles.push_back(w.x); scene.groundTriangles.push_back(w.y); scene.groundTriangles.push_back(w.z);
                    }
                    // the original's plane of the polygon: the first track polygon chunk (index 0) has one FRD vroad vector per quad (2 triangles per quad, 6 vertices)
                    float nrm[3] = {0.f, 0.f, 0.f};
                    uint8_t surf = 255;
                    if (entityIndex == 0 && frdLoaded && blockIndex < frd.trackBlocks.size())
                    {
                        const auto& tb = frd.trackBlocks[blockIndex];
                        const size_t quad = i / 6;
                        if (quad < tb.polyData.size())
                        {
                            const size_t entry = tb.polyData[quad].vroadEntry;
                            surf = uint8_t(tb.polyData[quad].flags & 0x3f);
                            if (entry < tb.vroadData.size())
                            {
                                const auto& vr = tb.vroadData[entry];
                                nrm[0] = -float(int16_t(vr.xNorm)) / 32768.f; nrm[1] = float(int16_t(vr.zNorm)) / 32768.f; nrm[2] = float(int16_t(vr.yNorm)) / 32768.f;   // game x is mirrored in the viewer; the file stores (x, up, z) although LibOpenNFS names them x, z, y
                            }
                        }
                    }
                    scene.groundNormals.insert(scene.groundNormals.end(), nrm, nrm + 3);
                    scene.groundSurface.push_back(surf);
                    {   // NFS4: the road kind of the polygon (byte 8 of the record under the car & 0x1f = HS polyVroadData flags[4]) and its bit 0x20
                        // (a covered road, the wind + 30); the high-res track chunk has one record per quad
                        uint8_t kind = 255;
                        if (entityIndex == 0 && frd4Loaded && blockIndex < frd4.trackBlocks.size() && i / 6 < frd4.trackBlocks[blockIndex].polyVroadData.size())
                            kind = uint8_t(frd4.trackBlocks[blockIndex].polyVroadData[i / 6].flags[4] & 0x3f);
                        scene.groundRoadKind.push_back(kind);
                    }
                    {   // origin of the polygon's plane: vertex 1 of the quad (the 6 vertices of a quad are v0 v1 v2 v0 v2 v3)
                        const size_t base = i - (i % 6);
                        const glm::vec3 o = g.m_vertices[base + 1] + e.geometry.position;
                        scene.groundOrigins.push_back(o.x); scene.groundOrigins.push_back(o.y); scene.groundOrigins.push_back(o.z);
                    }
                    if (polyDump && entityIndex == 0 && frdLoaded && blockIndex < frd.trackBlocks.size() && (i % 6) == 0)
                    {   // debug: polyData bytes and the polygon centre (game coordinates) of every quad of the first chunk
                        const auto& tb = frd.trackBlocks[blockIndex];
                        const size_t quad = i / 6;
                        if (quad < tb.polyData.size())
                        {
                            glm::vec3 c(0.f);
                            for (int k = 0; k < 6; ++k) c += (g.m_vertices[i + size_t(k)] + e.geometry.position) * (1.f / 6.f);
                            const auto& pd = tb.polyData[quad]; std::fflush(polyDump);
                            std::fprintf(polyDump, "%zu %zu %.3f %.3f %.3f %u %u %u %u %u %u %u %u\n", blockIndex, quad, double(-c.x), double(c.y), double(c.z), unsigned(pd.vroadEntry), unsigned(pd.flags),
                                         unsigned(pd.unknown[0]), unsigned(pd.unknown[1]), unsigned(pd.unknown[2]), unsigned(pd.unknown[3]), unsigned(pd.unknown[4]), unsigned(pd.unknown[5]));
                        }
                    }
                }
                ++entityIndex;
            }
            ++blockIndex;
            // the extra objects, in the loader's order: chunks 4b .. 4b+4 of the FRD (the fifth belongs to the next block and is drawn there)
            std::vector<const LibOpenNFS::TrackEntity*> knockable;
            std::vector<KnockObject> knockInfo;
            {
                size_t l = 4 * (blockIndex - 1), j = 0;
                size_t chunk4 = 0, item4 = 0;   // NFS4: the block's own XObj chunks, in the loader's order
                for (const auto& e : block.objects)
                {
                    bool keep = true;
                    if (frd4Loaded && e.type == LibOpenNFS::EntityType::XOBJ && blockIndex - 1 < frd4.trackBlocks.size())
                    {   // NFS4: header type 4 + index = the block's RefExtraObject (as NFS III's crosstype 4 / crossno); kind 2 is knocked over
                        const auto& tb4 = frd4.trackBlocks[blockIndex - 1];
                        while (chunk4 < tb4.extraObjects.size() && item4 >= tb4.extraObjects[chunk4].objectHeaders.size()) { ++chunk4; item4 = 0; }
                        if (chunk4 < tb4.extraObjects.size())
                        {
                            const auto& h = tb4.extraObjects[chunk4].objectHeaders[item4++];
                            if (h.type == 4 && h.index < tb4.xobj.size() && (tb4.xobj[h.index].collision & 3) == 2)
                            {
                                knockable.push_back(&e);
                                knockInfo.push_back({int(tb4.xobj[h.index].globalno), 0u, {e.geometry.position.x, e.geometry.position.y, e.geometry.position.z}, int(int8_t(h.unknown1 & 0xff))});
                                keep = false;
                            }
                        }
                    }
                    else if (frdLoaded && e.type == LibOpenNFS::EntityType::XOBJ)
                    {
                        while (l < frd.extraObjectBlocks.size() && j >= frd.extraObjectBlocks[l].obj.size()) { ++l; j = 0; }
                        if (l < frd.extraObjectBlocks.size())
                        {
                            const auto& x = frd.extraObjectBlocks[l].obj[j++];
                            const size_t owner = l / 4;
                            if (owner != blockIndex - 1 && owner < frd.trackBlocks.size()) keep = false;
                            else if (x.crosstype == 4 && owner < frd.trackBlocks.size() && x.crossno < frd.trackBlocks[owner].xobj.size())
                            {
                                const auto& ref = frd.trackBlocks[owner].xobj[x.crossno];
                                if (uint8_t(ref.unknown3) == 2)
                                {
                                    knockable.push_back(&e);
                                    knockInfo.push_back({int(ref.globalno), 0u, {e.geometry.position.x, e.geometry.position.y, e.geometry.position.z}, int(int8_t(x.unknown & 0xff))});
                                    if (getenv("L4S_KNOCK_TRACE"))
                                        fprintf(stderr, "knockable %d at %.2f %.2f %.2f (record %.2f %.2f %.2f) orient %d\n", int(ref.globalno), double(-e.geometry.position.x), double(e.geometry.position.y), double(e.geometry.position.z),
                                                double(ref.pt.x) / 65536.0, double(ref.pt.y) / 65536.0, double(ref.pt.z) / 65536.0, knockInfo.back().orient);
                                    keep = false;
                                }
                            }
                        }
                    }
                    if (keep) addEntity(scene, e, e.geometry.position, layerOf, blo, bhi, bsum, bn);
                }
            }
            if (!getenv("L4S_NO_LANES"))
                for (const auto& e : block.lanes) addEntity(scene, e, e.geometry.position, layerOf, blo, bhi, bsum, bn);
            r.count = uint32_t(scene.vertices.size()) - r.first;
            if (bn)
            {
                const glm::vec3 c = (blo + bhi) * 0.5f;
                r.centre[0] = c.x; r.centre[1] = c.y; r.centre[2] = c.z;
                r.radius = glm::length(bhi - blo) * 0.5f;
                lo = glm::min(lo, blo); hi = glm::max(hi, bhi); sum += bsum; n += bn;
            }
            scene.ranges.push_back(r);
            for (size_t k = 0; k < knockable.size(); ++k)
            {
                DrawRange o;
                o.first = uint32_t(scene.vertices.size());
                glm::vec3 olo(1e30f), ohi(-1e30f), osum(0);
                size_t on = 0;
                addEntity(scene, *knockable[k], knockable[k]->geometry.position, layerOf, olo, ohi, osum, on);
                o.count = uint32_t(scene.vertices.size()) - o.first;
                if (!on)
                    continue;
                const glm::vec3 c = (olo + ohi) * 0.5f;
                o.centre[0] = c.x; o.centre[1] = c.y; o.centre[2] = c.z;
                o.radius = glm::length(ohi - olo) + 2.f;   // it moves when it falls
                o.model = uint32_t(scene.models.size());
                scene.models.push_back(scene.models.front());
                knockInfo[k].model = o.model;
                scene.knockObjects.push_back(knockInfo[k]);
                scene.ranges.push_back(o);
            }
        }
        {
            DrawRange r;
            r.first = uint32_t(scene.vertices.size());
            r.always = true;
            glm::vec3 blo(1e30f), bhi(-1e30f), bsum(0);
            size_t bn = 0;
            for (const auto& e : track.globalObjects) addEntity(scene, e, e.geometry.position, layerOf, blo, bhi, bsum, bn);
            r.count = uint32_t(scene.vertices.size()) - r.first;
            if (r.count) scene.ranges.push_back(r);
        }
        if (n)
            for (int i = 0; i < 3; ++i) { scene.boundsMin[i] = lo[i]; scene.boundsMax[i] = hi[i]; }
        if (!track.virtualRoad.empty())
        {
            const auto& r = track.virtualRoad.front();
            scene.startPosition[0] = r.position.x; scene.startPosition[1] = r.position.y + 3.f; scene.startPosition[2] = r.position.z;
            scene.startUp[0] = r.normal.x; scene.startUp[1] = r.normal.y; scene.startUp[2] = r.normal.z;
            scene.startForward[0] = r.forward.x; scene.startForward[1] = r.forward.y; scene.startForward[2] = r.forward.z;
        }
        return true;
    }
    catch (const std::exception& e)
    {
        error = e.what();
        return false;
    }
}

} // namespace

bool loadNfs3Scene(const std::string& trackDirectory, Scene& scene, std::string& error) { return loadScene(trackDirectory, scene, error, false); }

bool isNfs4TrackDirectory(const std::string& trackDirectory)
{
    std::error_code ec;
    for (const auto& entry : std::filesystem::directory_iterator(trackDirectory, ec))
    {
        std::string name = entry.path().filename().string();
        std::transform(name.begin(), name.end(), name.begin(), [](unsigned char c) { return char(std::tolower(c)); });
        if (name == "tr.frd") return true;
    }
    return false;
}

bool loadNfs4Scene(const std::string& trackDirectory, Scene& scene, std::string& error)
{
    /* NFS4 keeps its files in capitals (TR.FRD, TR0.QFS), LibOpenNFS asks for them in lower case: a folder of lower case links */
    std::error_code ec;
    const std::filesystem::path src = std::filesystem::absolute(trackDirectory, ec);
    const std::filesystem::path dst = std::filesystem::temp_directory_path(ec) / "lib4speed-nfs4" / src.filename();
    std::filesystem::create_directories(dst, ec);
    for (const auto& entry : std::filesystem::directory_iterator(src, ec))
    {
        std::string name = entry.path().filename().string();
        std::transform(name.begin(), name.end(), name.begin(), [](unsigned char c) { return char(std::tolower(c)); });
        const std::filesystem::path link = dst / name;
        std::error_code e2;
        if (!std::filesystem::exists(std::filesystem::symlink_status(link, e2))) std::filesystem::create_symlink(entry.path(), link, e2);
    }
    return loadScene(dst.string(), scene, error, true);
}

namespace {

// uncompressed 24/32 bit TGA -> RGBA8 top-down
bool loadTga(const std::string& path, uint32_t& w, uint32_t& h, std::vector<uint8_t>& rgba)
{
    std::ifstream in(path, std::ios::binary);
    const std::vector<uint8_t> d((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    if (d.size() < 18 || (d[2] != 2 && d[2] != 10))
        return false;
    if (d[2] == 10)
        return false;   // RLE not needed for the NFS III cars
    w = d[12] | (d[13] << 8);
    h = d[14] | (d[15] << 8);
    const unsigned bpp = d[16] / 8;
    // the game ignores the origin bit of the descriptor: every car TGA has the same row order (bottom row first), although the low-poly cars (knoc, traffic 0000/2/3/5-9/11/16, pursuit 3) are flagged top-down (0x28)
    const bool topDown = false;
    const size_t start = 18 + d[0];
    if ((bpp != 3 && bpp != 4) || d.size() < start + size_t(w) * h * bpp)
        return false;
    rgba.assign(size_t(w) * h * 4, 255);
    for (uint32_t y = 0; y < h; ++y)
        for (uint32_t x = 0; x < w; ++x)
        {
            const uint8_t* q = &d[start + (size_t(y) * w + x) * bpp];
            uint8_t* o = &rgba[(size_t(topDown ? y : h - 1 - y) * w + x) * 4];
            o[0] = q[2]; o[1] = q[1]; o[2] = q[0]; o[3] = bpp == 4 ? q[3] : 255;
        }
    return true;
}

} // namespace

namespace {

int g_carTextureScale = 2;

// Lanczos-3 resampling of an RGBA8 image by an integer factor (separable; alpha is resampled like the colour: for the cars it is the paint mask)
std::vector<uint8_t> resampleLanczos(const std::vector<uint8_t>& src, uint32_t w, uint32_t h, uint32_t factor)
{
    const auto lanczos = [](float x) {
        if (x == 0.f) return 1.f;
        if (x <= -3.f || x >= 3.f) return 0.f;
        const float px = 3.14159265f * x;
        return 3.f * std::sin(px) * std::sin(px / 3.f) / (px * px);
    };
    const uint32_t nw = w * factor, nh = h * factor;
    // horizontal pass
    std::vector<float> tmp(size_t(nw) * h * 4);
    for (uint32_t y = 0; y < h; ++y)
        for (uint32_t x = 0; x < nw; ++x)
        {
            const float sx = (float(x) + 0.5f) / float(factor) - 0.5f;
            float acc[4] = {0, 0, 0, 0}, wsum = 0;
            for (int k = int(std::floor(sx)) - 2; k <= int(std::floor(sx)) + 3; ++k)
            {
                const float wt = lanczos(sx - float(k));
                const int kk = std::min(std::max(k, 0), int(w) - 1);   // clamp to the edge
                for (int c = 0; c < 4; ++c) acc[c] += wt * float(src[(size_t(y) * w + size_t(kk)) * 4 + size_t(c)]);
                wsum += wt;
            }
            for (int c = 0; c < 4; ++c) tmp[(size_t(y) * nw + x) * 4 + size_t(c)] = acc[c] / wsum;
        }
    std::vector<uint8_t> out(size_t(nw) * nh * 4);
    for (uint32_t y = 0; y < nh; ++y)
        for (uint32_t x = 0; x < nw; ++x)
        {
            const float sy = (float(y) + 0.5f) / float(factor) - 0.5f;
            float acc[4] = {0, 0, 0, 0}, wsum = 0;
            for (int k = int(std::floor(sy)) - 2; k <= int(std::floor(sy)) + 3; ++k)
            {
                const float wt = lanczos(sy - float(k));
                const int kk = std::min(std::max(k, 0), int(h) - 1);
                for (int c = 0; c < 4; ++c) acc[c] += wt * tmp[(size_t(kk) * nw + x) * 4 + size_t(c)];
                wsum += wt;
            }
            for (int c = 0; c < 4; ++c) out[(size_t(y) * nw + x) * 4 + size_t(c)] = uint8_t(std::min(255.f, std::max(0.f, acc[c] / wsum + 0.5f)));
        }
    return out;
}

} // namespace

std::string g_nfs2CarDonor;
void setNfs2CarDonor(const std::string& nfs4CarDirectory) { g_nfs2CarDonor = nfs4CarDirectory; }
void setCarTextureScale(int factor) { g_carTextureScale = factor < 1 ? 1 : (factor > 8 ? 8 : factor); }


namespace {
/* the bytes of `name` (case ignored) inside a BIGF archive, empty if missing */
std::vector<uint8_t> bigfEntryNoCase(const std::filesystem::path& archive, const std::string& name)
{
    std::ifstream in(archive, std::ios::binary);
    const std::vector<uint8_t> b((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    const auto be32 = [&](size_t o) { return uint32_t(b[o]) << 24 | uint32_t(b[o + 1]) << 16 | uint32_t(b[o + 2]) << 8 | b[o + 3]; };
    if (b.size() < 16 || std::string(b.begin(), b.begin() + 4) != "BIGF") return {};
    const auto lowerCase = [](std::string n) { for (char& c : n) c = char(std::tolower((unsigned char)c)); return n; };
    const std::string want = lowerCase(name);
    size_t p = 16;
    for (uint32_t i = 0, n = be32(8); i < n && p + 9 <= b.size(); ++i)
    {
        const uint32_t off = be32(p), size = be32(p + 4);
        p += 8;
        std::string entry;
        while (p < b.size() && b[p]) entry += char(b[p++]);
        ++p;
        if (lowerCase(entry) == want && size_t(off) + size <= b.size()) return std::vector<uint8_t>(b.begin() + off, b.begin() + off + size);
    }
    return {};
}

/* NFS II SE car: the model <name>.geo in GAMEDATA/SIM/CARDATA/CARDATA.VIV (the format of the NFS II .geo files), its textures in
   GAMEDATA/CARMODEL/PC/<name>.QFS; every quad of the model shows one whole texture (named by 4 characters). The textures are packed
   into one atlas of `size` x `size` texels (rows bottom first, like the car TGAs) so the car draws like the other cars. */
LibOpenNFS::Car loadNfs2Car(const std::filesystem::path& game, const std::string& name, const std::filesystem::path& out, uint32_t size, uint32_t& tw, uint32_t& th, std::vector<uint8_t>& tex)
{
    namespace fs = std::filesystem;
    using Geo = LibOpenNFS::NFS2::GeoFile<LibOpenNFS::NFS2::PC>;
    const std::vector<uint8_t> geoBytes = bigfEntryNoCase(game / "GAMEDATA" / "SIM" / "CARDATA" / "CARDATA.VIV", name + ".geo");
    if (geoBytes.empty()) throw std::runtime_error("no " + name + ".geo in CARDATA.VIV");
    fs::create_directories(out);
    const fs::path geoPath = out / (name + ".geo");
    {
        std::ofstream o(geoPath, std::ios::binary);
        o.write(reinterpret_cast<const char*>(geoBytes.data()), std::streamsize(geoBytes.size()));
    }
    Geo geo;
    if (!Geo::Load(geoPath.string(), geo)) throw std::runtime_error("cannot read " + geoPath.string());
    LibOpenNFS::Shared::FshArchive fsh;
    const fs::path qfs = game / "GAMEDATA" / "CARMODEL" / "PC" / (name + ".QFS");
    if (!fsh.Load(qfs.string())) throw std::runtime_error("cannot read " + qfs.string());
    const auto lowerCase = [](std::string n) { for (char& c : n) c = char(std::tolower((unsigned char)c)); return n; };
    std::map<std::string, const LibOpenNFS::Shared::FshTexture*> byName;
    for (const auto& t : fsh.Textures()) byName[lowerCase(t.Name())] = &t;
    // the textures the high detail parts use, packed on shelves (tallest first) with a 2 texel border of repeated edge texels
    const bool debug = getenv("L4S_DEBUG_CAR") != nullptr;
    std::set<std::string> used;
    for (const auto& block : geo.blocks)
        for (const auto& poly : block.polygons) used.insert(lowerCase(std::string(poly.texName, poly.texName + 4)));
    std::vector<const LibOpenNFS::Shared::FshTexture*> order;
    for (const auto& n : used)
        if (byName.count(n)) order.push_back(byName[n]);
        else if (debug) fprintf(stderr, "nfs2 car: texture '%s' missing\n", n.c_str());
    std::sort(order.begin(), order.end(), [](auto* a, auto* b) { return a->Height() > b->Height(); });
    tw = th = size;
    tex.assign(size_t(size) * size * 4, 255);
    std::map<std::string, std::array<float, 4>> rect;   // u0 v0 u1 v1: v0 = the image's top row
    const uint32_t border = 2;
    uint32_t x = 0, y = 0, shelf = 0;
    for (const auto* t : order)
    {
        const uint32_t w = t->Width(), h = t->Height();
        if (x + w + 2 * border > size) { x = 0; y += shelf; shelf = 0; }
        if (y + h + 2 * border > size || w + 2 * border > size) throw std::runtime_error("nfs2 car textures do not fit into the atlas");
        const std::vector<uint8_t> rgba = t->ToRGBA();
        for (uint32_t ty = 0; ty < h + 2 * border; ++ty)
            for (uint32_t tx = 0; tx < w + 2 * border; ++tx)
            {
                const uint32_t sx = uint32_t(std::clamp(int(tx) - int(border), 0, int(w) - 1)), sy = uint32_t(std::clamp(int(ty) - int(border), 0, int(h) - 1));
                const uint32_t ay = size - 1 - (y + ty);   // atlas rows bottom first: the image's top row goes highest
                uint8_t* d = &tex[(size_t(ay) * size + x + tx) * 4];
                std::copy_n(&rgba[(size_t(sy) * w + sx) * 4], 4, d);
                // the paint: the palette's pure greens (the game puts the chosen colour there) become the shader's painted grey (alpha 117)
                if (d[3] == 0) {}   // palette index 255 (alpha 0): transparent (the corners of the rims)
                else if (d[0] == 0 && d[2] == 0 && d[1] > 0) { d[0] = d[2] = d[1]; d[3] = 117; }
                else d[3] = 255;
            }
        rect[lowerCase(t->Name())] = {float(x + border) / float(size), 1.f - float(y + border) / float(size), float(x + border + w) / float(size), 1.f - float(y + border + h) / float(size)};
        x += w + 2 * border;
        shelf = std::max(shelf, h + 2 * border);
    }
    LibOpenNFS::Car::MetaData meta;
    const float unit = getenv("L4S_NFS2_CAR_UNIT") ? float(atof(getenv("L4S_NFS2_CAR_UNIT"))) : 1.f / 256.f * 1.2f;   // model units to the loader's scale (the viewer divides by 1.2)
    std::set<uint32_t> flagsSeen;
    // polygon flags (texMapType): 0x1 triangle (4th vertex repeated), 0x2 quad, 0x4 the mirrored right hand copy (reversed winding),
    // 0x8 0x10 0x40 0x80 the texture's placement. The blocks are the parts (PART_NAMES); a wheel is two blocks ("... Wheel": the rim,
    // "... Wheel Part": the tyre) whose vertices lie away from the block position: merged into one part centred on its vertices
    // the NFS II model's origin is on the ground (the tyres touch y = 0); the NFS III/4 cars' origin is about 0.65 m above it
    const float groundBelowOrigin = getenv("L4S_NFS2_CAR_LIFT") ? float(atof(getenv("L4S_NFS2_CAR_LIFT"))) : 0.65f;
    const auto blockVertex = [&](const auto& block, const auto& v) {
        return glm::vec3(-(float(v.x) + float(block.header.position.x) / 256.f), float(v.y) + float(block.header.position.y) / 256.f, float(v.z) + float(block.header.position.z) / 256.f) * unit
               - glm::vec3(0.f, groundBelowOrigin * 1.2f, 0.f);
    };   // x negated like the NFS III/4 loaders (+x = the car's left)
    for (size_t b = 0; b < geo.blocks.size(); ++b)
    {
        const auto& block0 = geo.blocks[b];
        if (block0.vertices.empty() || block0.polygons.empty()) continue;
        const std::string partName(LibOpenNFS::NFS2::PC::PART_NAMES[block0.partIdx]);
        const bool wheel = partName.size() > 6 && partName.compare(partName.size() - 6, 6, " Wheel") == 0;
        if (partName.find("Wheel Part") != std::string::npos && block0.partIdx >= 12 && block0.partIdx <= 19) continue;   // merged into its wheel
        std::vector<size_t> parts{b};
        if (wheel && b + 1 < geo.blocks.size()) parts.push_back(b + 1);
        glm::vec3 lo(1e9f), hi(-1e9f);
        for (size_t pb : parts)
            for (const auto& v : geo.blocks[pb].vertices) { const glm::vec3 q = blockVertex(geo.blocks[pb], v); lo = glm::min(lo, q); hi = glm::max(hi, q); }
        const glm::vec3 centre = wheel ? (lo + hi) * 0.5f : blockVertex(block0, glm::i16vec3(0));
        std::vector<glm::vec3> verts;
        std::vector<glm::vec2> uvs;
        std::vector<glm::vec3> norms;
        std::vector<uint32_t> indices, texIds;
        for (size_t pb : parts)
        {
        const auto& block = geo.blocks[pb];
        const uint32_t base = uint32_t(verts.size());
        for (const auto& v : block.vertices) verts.push_back(blockVertex(block, v) - centre);
        for (const auto& poly : block.polygons)
        {
            flagsSeen.insert(poly.texMapType);
            const auto it = rect.find(lowerCase(std::string(poly.texName, poly.texName + 4)));
            const std::array<float, 4> r = it != rect.end() ? it->second : std::array<float, 4>{0, 0, 0, 0};
            // corners of the texture for the quad's vertices 0..3 (rotation and mirror by the flags: found by looking)
            glm::vec2 c[4] = {{0, 0}, {1, 0}, {1, 1}, {0, 1}};
            const uint32_t f = poly.texMapType;
            if (f & 0x10) for (auto& q : c) q.x = 1.f - q.x;
            if (f & 0x20) for (auto& q : c) q.y = 1.f - q.y;
            if (f & 0x8) for (auto& q : c) q = glm::vec2(q.y, q.x);
            const auto uvOf = [&](int k) { return glm::vec2(r[0] + (r[2] - r[0]) * c[k].x, r[1] + (r[3] - r[1]) * c[k].y); };
            const uint32_t vi[4] = {base + poly.vertex[0], base + poly.vertex[1], base + poly.vertex[2], base + poly.vertex[3]};
            const bool mirrored = (f & 0x4) != 0;
            glm::vec3 n = LibOpenNFS::Utils::CalculateQuadNormal(verts[vi[0]], verts[vi[1]], verts[vi[2]], verts[vi[3]]);
            if (!mirrored) n = -n;   // with x negated the plain polygons turn clockwise seen from outside, the mirrored ones the other way
            static const int kOrder[2][6] = {{0, 2, 1, 0, 3, 2}, {0, 1, 2, 0, 2, 3}};
            for (int k : kOrder[mirrored ? 1 : 0])
            {
                indices.push_back(vi[k]);
                uvs.push_back(uvOf(k));
                norms.push_back(n);
                texIds.push_back(0);
            }
        }
        }
        meta.meshes.emplace_back(partName, verts, uvs, texIds, norms, indices, centre);
    }
    // colours to choose from (L4S_CAR_COLOUR); the game's colour table is not read yet. The viewer doubles them (FCE brightness)
    for (const auto& [colourName, rgb] : std::vector<std::pair<std::string, glm::vec3>>{{"red", {0.42f, 0.03f, 0.03f}}, {"yellow", {0.45f, 0.38f, 0.04f}}, {"black", {0.05f, 0.05f, 0.05f}},
                                                                                  {"silver", {0.36f, 0.36f, 0.38f}}, {"blue", {0.04f, 0.10f, 0.35f}}, {"green", {0.04f, 0.25f, 0.06f}}})
        meta.colours.emplace_back(colourName, glm::vec4(rgb, 1.f));
    if (debug)
        for (uint32_t f : flagsSeen) fprintf(stderr, "nfs2 car: polygon flags 0x%x\n", f);
    return LibOpenNFS::Car(meta, NFSVersion::NFS_2_SE, name);
}
} // namespace

bool addNfs3Car(Scene& scene, const std::string& carDirectory, const float position[3], const float forward[3], const float up[3], std::string& error)
{
    namespace fs = std::filesystem;
    try
    {
        const fs::path carDir = fs::weakly_canonical(fs::path(carDirectory));
        const std::string name = carDir.filename().string() == "car" ? carDir.parent_path().filename().string() : carDir.filename().string();
        fs::path out;
        const bool nfs4Model = fs::exists(carDir / "CAR.VIV");
        // NFS II SE: <game>/GAMEDATA/CARMODEL/PC/<NAME> (no such folder: the model is <NAME>.QFS plus CARDATA.VIV); physics and sound from
        // an NFS4 car (setNfs2CarDonor)
        const bool nfs2Model = !nfs4Model && !fs::exists(carDir) && fs::exists(carDir.parent_path() / (name + ".QFS"));
        uint32_t tw = 0, th = 0;
        std::vector<uint8_t> tex;
        LibOpenNFS::Car car = [&] {
            if (nfs2Model)
            {
                const fs::path game = carDir.parent_path().parent_path().parent_path().parent_path();
                out = game.parent_path() / "exports" / "cars" / name;
                const int factor = getenv("L4S_CAR_TEX_SCALE") ? atoi(getenv("L4S_CAR_TEX_SCALE")) : g_carTextureScale;
                LibOpenNFS::Car c = loadNfs2Car(game, name, out, 256u * uint32_t(std::max(factor, 1)), tw, th, tex);
                if (!g_nfs2CarDonor.empty())   // the donor's carp.txt (unpacked by loading it) next to the model
                {
                    const fs::path donor(g_nfs2CarDonor);
                    const fs::path links = fs::temp_directory_path() / "lib4speed-nfs4-cars" / donor.filename();
                    fs::create_directories(links);
                    std::error_code ec;
                    if (!fs::exists(fs::symlink_status(links / "car.viv", ec))) fs::create_symlink(donor / "CAR.VIV", links / "car.viv", ec);
                    const fs::path donorOut = donor.parent_path().parent_path().parent_path().parent_path() / "exports" / "cars" / donor.filename();
                    fs::create_directories(donorOut);
                    if (!fs::exists(donorOut / "carp.txt")) LibOpenNFS::NFS4::Loader::LoadCar(links.string(), donorOut.string(), NFSVersion::NFS_4);
                    fs::copy_file(donorOut / "carp.txt", out / "carp.txt", fs::copy_options::overwrite_existing, ec);
                }
                return c;
            }
            if (nfs4Model)
            {   /* NFS4: <game>/DATA/CARS/<NAME>/CAR.VIV; LibOpenNFS asks for car.viv: a lower case link folder; unpacked to <game>/../exports/cars/<NAME> */
                // the link folder carries the folders below CARS (TRAFFIC/SUV and TRAFFIC/PURSUIT/SUV are different cars)
                std::string linkName = name;
                for (fs::path up = carDir.parent_path(); !up.empty() && up.filename() != "CARS" && up != up.root_path(); up = up.parent_path())
                    linkName = up.filename().string() + "_" + linkName;
                const fs::path links = fs::temp_directory_path() / "lib4speed-nfs4-cars" / linkName;
                fs::create_directories(links);
                std::error_code ec;
                if (!fs::exists(fs::symlink_status(links / "car.viv", ec))) fs::create_symlink(carDir / "CAR.VIV", links / "car.viv", ec);
                out = carDir.parent_path().parent_path().parent_path().parent_path() / "exports" / "cars" / name;
                fs::create_directories(out);
                return LibOpenNFS::NFS4::Loader::LoadCar(links.string(), out.string(), NFSVersion::NFS_4);
            }
            // NFS III: <game>/gamedata/carmodel[/traffic[/pursuit]]/<name>; the unpacked files go to <game>/../exports/cars/<path below carmodel>
            fs::path carmodelRoot = carDir.parent_path();
            while (carmodelRoot.has_parent_path() && carmodelRoot.filename() != "carmodel" && carmodelRoot != carmodelRoot.root_path())
                carmodelRoot = carmodelRoot.parent_path();
            out = carmodelRoot.parent_path().parent_path().parent_path() / "exports" / "cars" / fs::relative(carDir, carmodelRoot);
            return LibOpenNFS::NFS3::Loader::LoadCar(carDir.string(), out.string());
        }();

        if (!nfs2Model && !loadTga((out / "car00.tga").string(), tw, th, tex))
        {
            error = "cannot read " + (out / "car00.tga").string();
            return false;
        }
        if (nfs4Model && !getenv("L4S_NFS4_TGA_RAW"))
        {   // NFS4 honours the TGA origin bit (descriptor 0x20 = top row first: the pursuit Caprice and Sedan, several traffic cars);
            // NFS III ignores it (see loadTga)
            std::ifstream tf(out / "car00.tga", std::ios::binary);
            char header[18] = {};
            tf.read(header, 18);
            if (tf && (uint8_t(header[17]) & 0x20))
                for (uint32_t y = 0; y < th / 2; ++y)
                    std::swap_ranges(tex.begin() + size_t(y) * tw * 4, tex.begin() + size_t(y + 1) * tw * 4, tex.begin() + size_t(th - 1 - y) * tw * 4);
        }
        if (nfs4Model)   // NFS4's paint mask: alpha ~223 body (painted), ~164 interior, 255 unpainted; the shader's (NFS III): 117 painted, 255 not
            for (size_t i = 3; i < tex.size(); i += 4)
            {
                if (tex[i] >= 200 && tex[i] < 250) tex[i] = 117;
                else if (tex[i] >= 140 && tex[i] < 200) tex[i] = 255;
            }
        {
            const int factor = getenv("L4S_CAR_TEX_SCALE") ? atoi(getenv("L4S_CAR_TEX_SCALE")) : g_carTextureScale;
            if (factor > 1 && !nfs2Model)   // the NFS II SE atlas is built at the final size
            {
                tex = resampleLanczos(tex, tw, th, uint32_t(factor));
                tw *= uint32_t(factor); th *= uint32_t(factor);
            }
        }
        if (scene.carTex.layers == 0)
        {
            scene.carTex.width = tw; scene.carTex.height = th;
        }
        if (tw != scene.carTex.width || th != scene.carTex.height)
        {
            error = "car texture size differs from the first car";
            return false;
        }
        const uint32_t layer = scene.carTex.layers++;
        scene.carTex.texels.insert(scene.carTex.texels.end(), tex.begin(), tex.end());

        const glm::vec3 f = glm::normalize(glm::vec3(forward[0], forward[1], forward[2]));
        const glm::vec3 u0 = glm::normalize(glm::vec3(up[0], up[1], up[2]));
        const glm::vec3 left = glm::normalize(glm::cross(u0, f));   // car x axis (the loader negates the game's x, so local +x is the car's left)
        const glm::vec3 u = glm::cross(f, left);
        const glm::vec3 pos(position[0], position[1], position[2]);
        const float scale = getenv("L4S_CAR_SCALE") ? float(atoi(getenv("L4S_CAR_SCALE"))) / 100.f : 1.f / 1.2f;   // the loader's CAR_SCALE_FACTOR includes 1.2
        const bool debug = getenv("L4S_DEBUG_CAR") != nullptr;
        if (debug)
            for (const auto& dm : car.metadata.dummies)
                fprintf(stderr, "car dummy '%s' %.2f %.2f %.2f\n", dm.name.c_str(), double(dm.position.x), double(dm.position.y), double(dm.position.z));
        // paint colour: the FCE primary colour (HSB), index L4S_CAR_COLOUR
        glm::vec3 paint(0.6f);
        {
            const size_t idx = getenv("L4S_CAR_COLOUR") ? size_t(atoi(getenv("L4S_CAR_COLOUR"))) : 0;
            if (idx < car.metadata.colours.size())
                paint = glm::clamp(glm::vec3(car.metadata.colours[idx].colour) * 2.f, glm::vec3(0.f), glm::vec3(1.f));   // the loader's HSB->RGB comes out at about half the brightness (white = 0.65)
            if (debug)
                for (size_t c = 0; c < car.metadata.colours.size(); ++c)
                    fprintf(stderr, "car colour %zu '%s' %.2f %.2f %.2f %.2f\n", c, car.metadata.colours[c].colourName.c_str(), double(car.metadata.colours[c].colour.r), double(car.metadata.colours[c].colour.g),
                            double(car.metadata.colours[c].colour.b), double(car.metadata.colours[c].colour.a));
        }
        size_t triangles = 0;
        float minX = 1e9f, maxX = -1e9f, minZ = 1e9f, maxZ = -1e9f, minY = 1e9f, maxY = -1e9f;   // footprint of the drawn parts in car space (for the shadow)
        // The FCE holds every level of detail as groups of a body plus wheel parts ("high body" + 4 wheels, "medium body" + ..., "tiny body"), named differently
        // in every car ("S high aston martin body", "H astinmart body", only "medium body" in the Knockout car): draw the group with the most vertices
        // plus the headlight parts.
        const auto lower = [](std::string n) { for (char& c : n) c = char(std::tolower((unsigned char)c)); return n; };
        const auto& meshes = car.metadata.meshes;
        std::vector<std::vector<size_t>> groups;
        for (size_t m = 0; m < meshes.size(); ++m)
        {
            const bool wheel = lower(meshes[m].name).find("wheel") != std::string::npos;
            if (!wheel || groups.empty())
                groups.emplace_back();
            groups.back().push_back(m);
        }
        size_t bestGroup = 0, bestVertices = 0;
        for (size_t g = 0; g < groups.size(); ++g)
        {
            size_t total = 0;
            for (size_t m : groups[g])
                total += meshes[m].m_vertices.size();
            if (total > bestVertices) { bestVertices = total; bestGroup = g; }
        }
        std::set<size_t> drawn;
        // NFS4 (FCE4): parts named ":HB" (high body), ":HLFW" ":HRFW" ":HLRW" ":HRRW" (high wheels), ":M*" ":L*" ":T*" (lower
        // details), ":O*" extras (chassis, mirrors, driver, top, lights); L4S_NFS4_SKIP=":OT,:OL" leaves extras out (tests)
        const auto isNfs4Wheel = [](const std::string& n) { return n == ":HLFW" || n == ":HRFW" || n == ":HLRW" || n == ":HRRW"; };
        bool fce4 = false;
        for (const auto& mesh : meshes) if (mesh.name == ":HB") fce4 = true;
        if (nfs2Model)   // NFS II SE: the high detail parts ("High ...")
        {
            for (size_t m = 0; m < meshes.size(); ++m)
                if (meshes[m].name.rfind("High", 0) == 0) drawn.insert(m);
        }
        else if (fce4)
        {
            const std::string skip = getenv("L4S_NFS4_SKIP") ? std::string(",") + getenv("L4S_NFS4_SKIP") + "," : std::string();
            for (size_t m = 0; m < meshes.size(); ++m)
            {
                const std::string& n = meshes[m].name;
                if (!skip.empty() && skip.find("," + n + ",") != std::string::npos) continue;
                if (n == ":HB" || isNfs4Wheel(n) || n.rfind(":O", 0) == 0) drawn.insert(m);
            }
        }
        else if (!groups.empty())
            drawn.insert(groups[bestGroup].begin(), groups[bestGroup].end());
        for (size_t m = 0; m < meshes.size(); ++m)
            if (lower(meshes[m].name).find("headlight") != std::string::npos)
                drawn.insert(m);
        if (getenv("L4S_ALL_CAR_PARTS"))
            for (size_t m = 0; m < meshes.size(); ++m) drawn.insert(m);
        // model matrices: the car body (placement) and one per wheel (placement * translation to the wheel centre); the application animates them
        const glm::mat4 placement(glm::vec4(left, 0.f), glm::vec4(u, 0.f), glm::vec4(f, 0.f), glm::vec4(pos, 1.f));
        const auto storeMatrix = [](const glm::mat4& m) { std::array<float, 16> a; std::copy(glm::value_ptr(m), glm::value_ptr(m) + 16, a.begin()); return a; };
        CarInstance inst;
        inst.name = name;
        inst.specPath = (out / "carp.txt").string();
        inst.sourceDir = carDir.string();
        for (size_t c = 0; c < car.metadata.colours.size(); ++c)
        {
            const glm::vec3 p3 = glm::clamp(glm::vec3(car.metadata.colours[c].colour) * 2.f, glm::vec3(0.f), glm::vec3(1.f));
            inst.paints.push_back({p3.r, p3.g, p3.b});
            inst.paintNames.push_back(car.metadata.colours[c].colourName);
        }
        inst.bodyModel = uint32_t(scene.models.size());
        scene.models.push_back(storeMatrix(placement));
        std::copy(glm::value_ptr(placement), glm::value_ptr(placement) + 16, inst.placement);
        glm::vec3 lampFront[2] = {};
        std::set<size_t> wheelParts;
        for (size_t m = 0; m < meshes.size() && wheelParts.size() < 4; ++m)
            if (drawn.count(m) && (lower(meshes[m].name).find("wheel") != std::string::npos || isNfs4Wheel(meshes[m].name)))
                wheelParts.insert(m);
        for (size_t meshIndex = 0; meshIndex < meshes.size(); ++meshIndex)
        {
            const LibOpenNFS::CarGeometry& mesh = meshes[meshIndex];
            if (debug)
                fprintf(stderr, "car part '%s' center %.2f %.2f %.2f verts %zu %s\n", mesh.name.c_str(), double(mesh.position.x), double(mesh.position.y), double(mesh.position.z), mesh.m_vertices.size(), drawn.count(meshIndex) ? "DRAWN" : "");
            if (!drawn.count(meshIndex))
                continue;
            if (getenv("L4S_PART_ONLY") && meshIndex != size_t(atoi(getenv("L4S_PART_ONLY"))))
                continue;   // debug: draw one FCE part only
            if (getenv("L4S_DEBUG_CARFLAGS"))   // debug: polygon flags per triangle with its centroid (car space, loader scale)
                for (size_t t3 = 0; t3 + 2 < mesh.m_vertices.size(); t3 += 3)
                {
                    const glm::vec3 c = (mesh.m_vertices[t3] + mesh.m_vertices[t3 + 1] + mesh.m_vertices[t3 + 2]) / 3.f + mesh.position;
                    fprintf(stderr, "carflag %s flags 0x%x centroid %.2f %.2f %.2f uv %.2f %.2f\n", mesh.name.c_str(), t3 < mesh.m_polygon_flags.size() ? mesh.m_polygon_flags[t3] : 0u, double(c.x), double(c.y), double(c.z),
                            t3 < mesh.m_uvs.size() ? double(mesh.m_uvs[t3].x) : 0.0, t3 < mesh.m_uvs.size() ? double(mesh.m_uvs[t3].y) : 0.0);
                }
            if (debug && lower(mesh.name).find("headlight") != std::string::npos)
                for (int side = -1; side <= 1; side += 2)   // bounding box of each lamp in car space (scaled)
                {
                    glm::vec3 lo(1e9f), hi(-1e9f);
                    int n = 0;
                    for (const glm::vec3& vx : mesh.m_vertices)
                    {
                        const glm::vec3 q = (vx + mesh.position) * scale;
                        if ((q.x > 0.f) != (side > 0)) continue;
                        lo = glm::min(lo, q); hi = glm::max(hi, q); ++n;
                    }
                    if (n) fprintf(stderr, "headlight %s side %+d: %d verts, x %.2f..%.2f y %.2f..%.2f z %.2f..%.2f\n", mesh.name.c_str(), side, n, double(lo.x), double(hi.x), double(lo.y), double(hi.y), double(lo.z), double(hi.z));
                }
            if (lower(mesh.name).find("headlight") != std::string::npos && inst.lamps == 0)
            {
                // pop-up lamps: each side becomes its own range and model so the application can raise and lower it
                for (int side = 1; side >= -1; side -= 2)
                {
                    std::vector<size_t> tris;
                    glm::vec3 lo(1e9f), hi(-1e9f);
                    for (size_t t3 = 0; t3 + 2 < mesh.m_vertices.size(); t3 += 3)
                    {
                        const glm::vec3 c = ((mesh.m_vertices[t3] + mesh.m_vertices[t3 + 1] + mesh.m_vertices[t3 + 2]) / 3.f + mesh.position) * scale;
                        if ((c.x > 0.f) != (side > 0)) continue;
                        tris.push_back(t3);
                        for (size_t k = 0; k < 3; ++k) { const glm::vec3 q = (mesh.m_vertices[t3 + k] + mesh.position) * scale; lo = glm::min(lo, q); hi = glm::max(hi, q); }
                    }
                    if (tris.empty()) continue;
                    const uint32_t lampModelIndex = uint32_t(scene.models.size());
                    scene.models.push_back(storeMatrix(placement));
                    const size_t lampFirst = scene.vertices.size();
                    for (size_t t3 : tris)
                        for (size_t k = 0; k < 3; ++k)
                        {
                            const size_t i = t3 + k;
                            Vertex v{};
                            const glm::vec3 p3 = (mesh.m_vertices[i] + mesh.position) * scale;
                            v.pos[0] = p3.x; v.pos[1] = p3.y; v.pos[2] = p3.z;
                            if (i < mesh.m_uvs.size()) { v.uv[0] = mesh.m_uvs[i].x; v.uv[1] = mesh.m_uvs[i].y; }
                            v.shade[0] = paint.r; v.shade[1] = paint.g; v.shade[2] = paint.b; v.shade[3] = 1.f;
                            if (i < mesh.m_normals.size()) { const glm::vec3 n = glm::normalize(mesh.m_normals[i]); v.normal[0] = n.x; v.normal[1] = n.y; v.normal[2] = n.z; }
                            v.layer = layer | ((0x4000u | 0x0400u) << 16);   // the lamp lens is an ordinary surface (not alpha blended glass) so the lamp glow shines through
                            scene.vertices.push_back(v);
                        }
                    triangles += tris.size();
                    DrawRange lampRange;
                    lampRange.always = true; lampRange.first = uint32_t(lampFirst); lampRange.count = uint32_t(tris.size() * 3); lampRange.model = lampModelIndex;
                    const int li = inst.lamps++;
                    inst.lampRange[li] = uint32_t(scene.ranges.size());
                    scene.ranges.push_back(lampRange);
                    inst.lampModel[li] = lampModelIndex;
                    const int pivotMode = getenv("L4S_LAMP_PIVOT") ? atoi(getenv("L4S_LAMP_PIVOT")) : 1;   // where the hinge is: 1 = front bottom edge hides the pods best (tried 0-3 by eye)
                    const glm::vec3 pv = pivotMode == 1 ? glm::vec3((lo.x + hi.x) * 0.5f, lo.y, hi.z) : pivotMode == 2 ? glm::vec3((lo.x + hi.x) * 0.5f, hi.y, lo.z)
                                       : pivotMode == 3 ? (lo + hi) * 0.5f : glm::vec3((lo.x + hi.x) * 0.5f, lo.y, lo.z);   // 0 = rear bottom edge
                    inst.lampPivot[li][0] = pv.x; inst.lampPivot[li][1] = pv.y; inst.lampPivot[li][2] = pv.z;
                    lampFront[li] = glm::vec3((lo.x + hi.x) * 0.5f, (lo.y + hi.y) * 0.5f, hi.z + 0.03f);   // centre of the lamp face (open pose): the headlight glow sits here
                }
                continue;
            }
            if (getenv("L4S_DEBUG_THIN"))   // debug: very thin / long triangles (possible spikes)
                for (size_t t3 = 0; t3 + 2 < mesh.m_vertices.size(); t3 += 3)
                {
                    const glm::vec3 a = (mesh.m_vertices[t3] + mesh.position) * scale, b = (mesh.m_vertices[t3 + 1] + mesh.position) * scale, c = (mesh.m_vertices[t3 + 2] + mesh.position) * scale;
                    const float area = 0.5f * glm::length(glm::cross(b - a, c - a));
                    const float longest = std::max({glm::length(b - a), glm::length(c - b), glm::length(a - c)});
                    if (longest > 0.15f && area / (longest * longest) < 0.02f)
                        fprintf(stderr, "thin %s tri %zu flags 0x%x area %.4f longest %.2f  a(%.2f %.2f %.2f) b(%.2f %.2f %.2f) c(%.2f %.2f %.2f)\n", mesh.name.c_str(), t3 / 3,
                                t3 < mesh.m_polygon_flags.size() ? mesh.m_polygon_flags[t3] : 0u, double(area), double(longest), double(a.x), double(a.y), double(a.z), double(b.x), double(b.y), double(b.z), double(c.x), double(c.y), double(c.z));
                }
            if (const char* dumpPart = getenv("L4S_DUMP_PART"))   // debug: dump the vertices of the parts whose name contains this text (uv, normal, position in car space)
                if (mesh.name.find(dumpPart) != std::string::npos || (std::string(dumpPart) == "*" ))
                    if (FILE* df = fopen("/tmp/carpart_dump.txt", "a"))
                    {
                        for (size_t i = 0; i < mesh.m_vertices.size(); ++i)
                        {
                            const glm::vec3 pp = (mesh.m_vertices[i] + mesh.position) * scale;
                            const glm::vec3 nn = i < mesh.m_normals.size() ? glm::normalize(mesh.m_normals[i]) : glm::vec3(0);
                            fprintf(df, "%s %.5f %.5f %.4f %.4f %.4f %.4f %.4f %.4f\n", mesh.name.c_str(), i < mesh.m_uvs.size() ? double(mesh.m_uvs[i].x) : 0.0, i < mesh.m_uvs.size() ? double(mesh.m_uvs[i].y) : 0.0,
                                    double(nn.x), double(nn.y), double(nn.z), double(pp.x), double(pp.y), double(pp.z));
                        }
                        fclose(df);
                    }
            const bool isWheel = wheelParts.count(meshIndex) != 0;
            const glm::vec3 centre = mesh.position * scale;
            uint32_t modelIndex = inst.bodyModel;
            float wheelMinY = 1e9f, wheelMaxY = -1e9f;
            if (isWheel)
            {
                modelIndex = uint32_t(scene.models.size());
                scene.models.push_back(storeMatrix(placement * glm::translate(glm::mat4(1.f), centre)));
            }
            const size_t partFirst = scene.vertices.size();
            const size_t count = mesh.m_vertices.size() / 3 * 3;
            static const char* hideFlag = getenv("L4S_HIDE_FLAG");   // debug: leave out triangles whose FCE polygon flags have any of these bits
            for (size_t i = 0; i < count; ++i)
            {
                if (hideFlag && i < mesh.m_polygon_flags.size() && (mesh.m_polygon_flags[i] & uint32_t(strtoul(hideFlag, nullptr, 0))) != 0)
                    continue;
                Vertex v{};
                const glm::vec3 bodyLocal = (mesh.m_vertices[i] + mesh.position) * scale;
                minX = std::min(minX, bodyLocal.x); maxX = std::max(maxX, bodyLocal.x); minZ = std::min(minZ, bodyLocal.z); maxZ = std::max(maxZ, bodyLocal.z);
                if (!isWheel) { minY = std::min(minY, bodyLocal.y); maxY = std::max(maxY, bodyLocal.y); }
                const glm::vec3 p = isWheel ? mesh.m_vertices[i] * scale : bodyLocal;   // car space (wheels: relative to the wheel centre), the model matrix places it
                if (isWheel) { wheelMinY = std::min(wheelMinY, p.y); wheelMaxY = std::max(wheelMaxY, p.y); }
                v.pos[0] = p.x; v.pos[1] = p.y; v.pos[2] = p.z;
                if (i < mesh.m_uvs.size())
                {
                    float uu = mesh.m_uvs[i].x, vv = mesh.m_uvs[i].y;   // the loader already flips v (1 - v_file)
                    switch (getenv("L4S_CAR_UVMODE") ? atoi(getenv("L4S_CAR_UVMODE")) : 0)   // experiments for the low-poly cars
                    {
                    case 1: vv = 1.f - vv; break;
                    case 2: uu = 1.f - uu; break;
                    case 3: std::swap(uu, vv); break;
                    case 4: uu = 1.f - uu; vv = 1.f - vv; break;
                    default: break;
                    }
                    v.uv[0] = uu; v.uv[1] = vv;
                }
                v.shade[0] = paint.r; v.shade[1] = paint.g; v.shade[2] = paint.b; v.shade[3] = 1.f;   // cars carry the paint colour here
                if (i < mesh.m_normals.size())
                {
                    const glm::vec3 n = glm::normalize(mesh.m_normals[i]);   // car space (x negated like the vertices); the model matrix rotates it
                    v.normal[0] = n.x; v.normal[1] = n.y; v.normal[2] = n.z;
                }
                const uint32_t polyFlags = i < mesh.m_polygon_flags.size() ? mesh.m_polygon_flags[i] : 0u;
                v.layer = layer | ((0x4000u | ((polyFlags & 0x2u) ? 0x1000u : 0u) | (isWheel ? 0x0400u : 0u)) << 16);   // glass = FCE triangle flag 0x2; 0x0400 = no chrome reflection (the original's 2nd pass covers only the body)
                scene.vertices.push_back(v);
            }
            const size_t pushed = scene.vertices.size() - partFirst;
            triangles += pushed / 3;
            DrawRange part;
            part.always = true;
            part.first = uint32_t(partFirst);
            part.count = uint32_t(pushed);
            part.model = modelIndex;
            scene.ranges.push_back(part);
            if (isWheel && inst.wheels < 4)
            {
                const int w = inst.wheels++;
                inst.wheelModel[w] = modelIndex;
                inst.wheelCentre[w][0] = centre.x; inst.wheelCentre[w][1] = centre.y; inst.wheelCentre[w][2] = centre.z;
                inst.wheelRadius[w] = std::max(0.2f, (wheelMaxY - wheelMinY) * 0.5f);
                inst.wheelFront[w] = centre.z > 0.f;   // names are unreliable (amd7 calls the front wheels "rear"): front = +z
            }
        }
        // soft blob shadow on the road: a quad under the car (vertex flag 0x2000, drawn in the blended pass, alpha from the uv), in car space
        if (triangles && scene.shadowLayer == 0 && !getenv("L4S_NO_CAR_SHADOW"))   // NFS4 tracks: the original's shadow (Particles::setShadows)
        {
            if (getenv("L4S_CAR_BBOX")) printf("CARBBOX %s half x %.5f y %.5f z %.5f  (y %.4f..%.4f)\n", inst.name.c_str(), double(maxX - minX) * 0.5, double(maxY - minY) * 0.5, double(maxZ - minZ) * 0.5, double(minY), double(maxY));
            const float hx = (maxX - minX) * 0.5f + 0.35f, hz = (maxZ - minZ) * 0.5f + 0.5f, cx = (maxX + minX) * 0.5f, cz = (maxZ + minZ) * 0.5f;
            const float groundY = -0.65f + 0.06f;   // the car origin is ~0.65 above the road
            const size_t shadowFirst = scene.vertices.size();
            const float cu[6][2] = {{-1, -1}, {1, -1}, {1, 1}, {-1, -1}, {1, 1}, {-1, 1}};
            for (const auto& c : cu)
            {
                Vertex v{};
                v.pos[0] = cx + c[0] * hx; v.pos[1] = groundY; v.pos[2] = cz + c[1] * hz;
                v.uv[0] = c[0]; v.uv[1] = c[1];   // -1..1 across the quad
                v.shade[0] = v.shade[1] = v.shade[2] = v.shade[3] = 1.f;
                v.normal[0] = 0.f; v.normal[1] = 1.f; v.normal[2] = 0.f;
                v.layer = 0x2000u << 16;
                scene.vertices.push_back(v);
            }
            DrawRange shadow;
            shadow.always = true;
            shadow.first = uint32_t(shadowFirst);
            shadow.count = 6;
            shadow.model = inst.bodyModel;
            scene.ranges.push_back(shadow);
        }
        // glow billboards at the lamp dummies (HFLO/HFRE headlights, TRLN/TRRN/TRLNN/TRRNN tail lights): drawn additively, switched on and off by the application
        for (const auto& dm : car.metadata.dummies)
        {
            const std::string dn = lower(dm.name);
            // NFS4 (FCE4) light dummies: 7 characters, type (H head, T tail, B brake, R reverse, S siren), colour (W, R, B, O, Y),
            // a flag, the flash phase (N none, O odd, E even) and three digits
            const bool fce4Light = fce4 && dn.size() == 7 && std::isdigit((unsigned char)dn[4]);
            const bool siren = fce4Light && dn[0] == 's';
            const bool head = fce4Light ? dn[0] == 'h' : dn.rfind("hf", 0) == 0;
            const bool tail = fce4Light ? (dn[0] == 't' || dn[0] == 'b') : dn.rfind("tr", 0) == 0;
            if ((!head && !tail && !siren) || (head && inst.lamps > 0))   // pop-up cars: the headlight glow sits on the lamp pods (below)
                continue;
            const glm::vec3 centre = dm.position * scale;
            const float size = siren ? 0.25f : head ? 0.22f : 0.12f;
            glm::vec3 colour = head ? glm::vec3(1.0f, 0.93f, 0.75f) : glm::vec3(1.0f, 0.12f, 0.06f);
            if (siren) colour = dn[1] == 'b' ? glm::vec3(0.15f, 0.35f, 1.0f) : dn[1] == 'r' ? glm::vec3(1.0f, 0.1f, 0.05f) : glm::vec3(1.0f, 0.95f, 0.85f);
            const size_t glowFirst = scene.vertices.size();
            const float cu[6][2] = {{-1, -1}, {1, -1}, {1, 1}, {-1, -1}, {1, 1}, {-1, 1}};
            for (const auto& c : cu)
            {
                Vertex v{};
                v.pos[0] = centre.x; v.pos[1] = centre.y; v.pos[2] = centre.z;
                v.uv[0] = c[0]; v.uv[1] = c[1];
                v.shade[0] = colour.r; v.shade[1] = colour.g; v.shade[2] = colour.b; v.shade[3] = 1.f;
                v.normal[0] = size;
                v.layer = (0x0800u | 0x8000u) << 16;
                scene.vertices.push_back(v);
            }
            DrawRange glow;
            glow.always = true; glow.first = uint32_t(glowFirst); glow.count = 6; glow.model = inst.bodyModel;
            if (siren)
            {   // the light renderer: period 2^digit 5 (default 5), offset 3 * digit 6, O / E opposite phases
                CarInstance::SirenLamp lamp;
                lamp.range = uint32_t(scene.ranges.size()); lamp.firstVertex = uint32_t(glowFirst);
                lamp.colour[0] = colour.r; lamp.colour[1] = colour.g; lamp.colour[2] = colour.b; lamp.size = size;
                lamp.odd = dn[3] != 'e';
                lamp.periodExp = std::isdigit((unsigned char)dn[5]) ? dn[5] - '0' : 5;
                lamp.offset = std::isdigit((unsigned char)dn[6]) ? 3 * (dn[6] - '0') : 0;
                inst.sirenLamps.push_back(lamp);
            }
            else (head ? inst.headGlowRanges : inst.tailGlowRanges).push_back(uint32_t(scene.ranges.size()));
            scene.ranges.push_back(glow);
        }
        for (int l = 0; l < inst.lamps; ++l)
        {
            const size_t glowFirst = scene.vertices.size();
            const float cu[6][2] = {{-1, -1}, {1, -1}, {1, 1}, {-1, -1}, {1, 1}, {-1, 1}};
            for (const auto& c : cu)
            {
                Vertex v{};
                v.pos[0] = lampFront[l].x; v.pos[1] = lampFront[l].y; v.pos[2] = lampFront[l].z;
                v.uv[0] = c[0]; v.uv[1] = c[1];
                v.shade[0] = 1.0f; v.shade[1] = 0.93f; v.shade[2] = 0.75f; v.shade[3] = 1.f;
                v.normal[0] = 0.26f;
                v.layer = (0x0800u | 0x8000u) << 16;
                scene.vertices.push_back(v);
            }
            DrawRange glow;
            glow.always = true; glow.first = uint32_t(glowFirst); glow.count = 6; glow.model = inst.bodyModel;
            inst.headGlowRanges.push_back(uint32_t(scene.ranges.size()));
            scene.ranges.push_back(glow);
        }
        scene.cars.push_back(inst);
        if (debug)
            fprintf(stderr, "car %s: %zu triangles, texture %ux%u, wheels %d (front %d%d%d%d radius %.2f %.2f %.2f %.2f)\n", name.c_str(), triangles, tw, th, inst.wheels, inst.wheelFront[0], inst.wheelFront[1], inst.wheelFront[2], inst.wheelFront[3],
                    double(inst.wheelRadius[0]), double(inst.wheelRadius[1]), double(inst.wheelRadius[2]), double(inst.wheelRadius[3]));
        return true;
    }
    catch (const std::exception& e)
    {
        error = e.what();
        return false;
    }
}

namespace {
std::string findNoCase(const std::string& dir, const std::string& name)
{   // a file of the folder by its name in any case; empty if missing
    namespace fs = std::filesystem;
    std::error_code ec;
    for (const auto& e : fs::directory_iterator(dir, ec))
    {
        auto low = [](std::string t) { for (char& c : t) c = char(std::tolower((unsigned char)c)); return t; };
        if (low(e.path().filename().string()) == low(name)) return e.path().string();
    }
    return {};
}
}

bool addNfs4Props(Scene& scene, const std::string& gameartDirectory, const std::string& barrier, int barriers, int flares, std::string& error)
{
    if (scene.carTex.layers == 0) { error = "props need the car texture layers"; return false; }
    const uint32_t tw = scene.carTex.width, th = scene.carTex.height;
    for (int kind = 0; kind < 2; ++kind)
    {
        const std::string base = kind == 0 ? barrier : "flare";
        const std::string fcePath = findNoCase(gameartDirectory, base + ".fce"), artPath = findNoCase(gameartDirectory, base + ".art");
        LibOpenNFS::NFS4::FceFile fce;
        if (fcePath.empty() || !LibOpenNFS::NFS4::FceFile::Load(fcePath, fce)) { error = "cannot read " + base + ".fce in " + gameartDirectory; return false; }
        // .art: width, height (uint32), then BGRA texels, top row first (stretched over one car texture layer)
        std::vector<uint8_t> tex(size_t(tw) * th * 4, 255);
        {
            std::ifstream f(artPath, std::ios::binary);
            uint32_t aw = 0, ah = 0;
            f.read(reinterpret_cast<char*>(&aw), 4); f.read(reinterpret_cast<char*>(&ah), 4);
            const bool sized = f && aw > 0 && ah > 0 && aw <= 4096 && ah <= 4096;
            std::vector<uint8_t> art(sized ? size_t(aw) * ah * 4 : 0);
            if (sized) f.read(reinterpret_cast<char*>(art.data()), std::streamsize(art.size()));
            if (sized && f)
                for (uint32_t y = 0; y < th; ++y)
                    for (uint32_t x = 0; x < tw; ++x)
                    {
                        const uint8_t* src = &art[(size_t(y * ah / th) * aw + x * aw / tw) * 4];
                        uint8_t* dst = &tex[(size_t(y) * tw + x) * 4];
                        dst[0] = src[2]; dst[1] = src[1]; dst[2] = src[0]; dst[3] = 255;
                    }
        }
        const uint32_t layer = scene.carTex.layers++;
        scene.carTex.texels.insert(scene.carTex.texels.end(), tex.begin(), tex.end());
        const int copies = kind == 0 ? barriers : flares;
        for (int c = 0; c < copies; ++c)
        {
            PropInstance prop;
            prop.barrier = kind == 0;
            prop.model = uint32_t(scene.models.size());
            scene.models.push_back(scene.models.front());
            const size_t first = scene.vertices.size();
            for (uint32_t pi = 0; pi < fce.nParts && pi < fce.carParts.size(); ++pi)
            {
                const auto& part = fce.carParts[pi];
                for (const auto& t : part.triangles)
                {
                    static const int order[3] = {0, 2, 1};   // x is mirrored: the winding turns round
                    for (int k : order)
                    {
                        const uint32_t vi = t.vertex[k];
                        if (vi >= part.vertices.size()) continue;
                        const glm::vec3 p = part.vertices[vi] + fce.partCoords[pi];
                        Vertex v{};
                        v.pos[0] = -p.x; v.pos[1] = p.y; v.pos[2] = p.z;
                        v.uv[0] = t.uvTable[k]; v.uv[1] = t.uvTable[3 + k];
                        v.shade[0] = v.shade[1] = v.shade[2] = v.shade[3] = 1.f;
                        if (vi < part.normals.size()) { const glm::vec3 n = glm::normalize(part.normals[vi]); v.normal[0] = -n.x; v.normal[1] = n.y; v.normal[2] = n.z; }
                        v.layer = layer | ((0x4000u | 0x0400u) << 16);   // car texture layer, no chrome
                        scene.vertices.push_back(v);
                    }
                }
            }
            for (int k = 0; k < 3; ++k) { prop.lo[k] = 1e9f; prop.hi[k] = -1e9f; }
            for (size_t vi = first; vi < scene.vertices.size(); ++vi)
                for (int k = 0; k < 3; ++k) { prop.lo[k] = std::min(prop.lo[k], scene.vertices[vi].pos[k]); prop.hi[k] = std::max(prop.hi[k], scene.vertices[vi].pos[k]); }
            if (getenv("L4S_DEBUG_CAR") && c == 0)
                fprintf(stderr, "prop %s: %zu triangles, box %.2f %.2f %.2f .. %.2f %.2f %.2f\n", base.c_str(), (scene.vertices.size() - first) / 3, double(prop.lo[0]), double(prop.lo[1]), double(prop.lo[2]), double(prop.hi[0]), double(prop.hi[1]), double(prop.hi[2]));
            DrawRange r;
            r.always = true; r.first = uint32_t(first); r.count = uint32_t(scene.vertices.size() - first); r.model = prop.model;
            prop.range = uint32_t(scene.ranges.size());
            scene.ranges.push_back(r);
            scene.props.push_back(prop);
        }
    }
    return true;
}

} // namespace lib4speed
