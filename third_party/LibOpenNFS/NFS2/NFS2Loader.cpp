#include <cstdlib>
#include "NFS2Loader.h"

#include "Common/Logging.h"
#include "Common/TextureUtils.h"

#include <array>


namespace {
    /* NFS II structures are built mirrored: the game's object transform flips x (checked with the multi-plane trees and
     * flower boxes). TRIED AND REJECTED (b1122-114045: many objects turned wrong); NFS2_STRUCT_FLIPX=1 switches it on. */
    bool StructFlipX() {
        static const bool flip = [] {
            char const *v = std::getenv("NFS2_STRUCT_FLIPX");
            return v && v[0] == '1'; // REJECTED by the user's screenshots (tr00 grass slab, ship, billboards turn wrong)
        }();
        return flip;
    }
    glm::vec3 StructLocal(glm::vec3 v) {
        return StructFlipX() ? glm::vec3(-v.x, v.y, v.z) : v;
    }
    /* Texture alignment flags from the COL texture table (XBID 2). The bit layout is not
     * documented; NFS2_TEX_RULE selects an interpretation while it is being worked out. */
    /* Texture coordinates of a quad exactly as NFS2SE builds them (NFS2SEA.EXE 0x4452d4 with the
     * corner permutations of 0x4336d4): every corner k gets the UV kUV[rec[k]], rec starts as
     * {0,1,2,3}; flags = alignment >> 8: 0x10 / 0x40 mirror, then 0x02 / 0x04 / 0x08 rotate.
     * Returns the 6 UVs of the triangles (0,1,2), (0,2,3). */
    std::vector<glm::vec2> GameQuadUVs(uint16_t const alignment, bool const structure = false) {
        static const glm::vec2 kUV[4] = {{0.f, 0.f}, {1.f, 0.f}, {1.f, 1.f}, {0.f, 1.f}};
        uint8_t const flags = alignment >> 8;
        int rec[4] = {0, 1, 2, 3};
        auto apply = [&rec](int op) {
            int const a = rec[0], b = rec[1], c = rec[2], d = rec[3];
            switch (op) {
            case 0: rec[0] = b; rec[1] = a; rec[2] = d; rec[3] = c; break;
            case 1: rec[0] = d; rec[1] = c; rec[2] = b; rec[3] = a; break;
            case 3: rec[0] = c; rec[1] = d; rec[2] = a; rec[3] = b; break;
            case 2:
            case 4: {
                /* quarter turn; the direction depends on the winding of the record */
                bool const left = (op == 2) ? (b < a) : (b >= a);
                if (left) { rec[0] = b; rec[1] = c; rec[2] = d; rec[3] = a; }
                else { rec[0] = d; rec[1] = a; rec[2] = b; rec[3] = c; }
                break;
            }
            }
        };
        if (flags & 0x10) apply(0);
        else if (flags & 0x40) apply(1);
        if (flags & 0x02) apply(2);
        else if (flags & 0x04) apply(3);
        else if (flags & 0x08) apply(4);
        std::vector<glm::vec2> uvs;
        for (uint8_t const k : {0, 1, 2, 0, 2, 3}) {
            /* ONE rule for track quads and structure quads (measured against the game's per-corner UVs on tr00, 1500+ samples, all
             * flag combinations 0x01/0x03/0x05/0x09): corner k takes kUV[rec[gameOrder[k]]], gameOrder = {1,0,3,2}.
             * The earlier structure rule (record order + U mirror) only agrees for unrotated quads (flag 0x01).
             * NFS2_STRUCT_OLDUV=1 restores it for comparison. */
            static const int gameOrder[4] = {1, 0, 3, 2};
            static const bool oldStructUV = std::getenv("NFS2_STRUCT_OLDUV") != nullptr;
            glm::vec2 uv;
            if (structure && oldStructUV) {
                uv = kUV[rec[k]];
                if (!StructFlipX()) uv.x = 1.f - uv.x;
            } else {
                uv = kUV[rec[gameOrder[k]]];
            }
            /* experiment: mirrored text on track polygons (tr00 barrier "PIONEER") */
            static const bool trackUFlip = std::getenv("NFS2_TRACK_UFLIP") != nullptr;
            if (!structure && trackUFlip) uv.x = 1.f - uv.x;
            uvs.push_back(uv);
        }
        return uvs;
    }
}

namespace LibOpenNFS::NFS2 {
    template <typename Platform>
    Car Loader<Platform>::LoadCar(std::string const &carBasePath, std::string const &carOutPath, NFSVersion nfsVersion) {
        std::filesystem::path p(carBasePath);
        std::string carName = p.filename().string();

        std::string geoPath = carBasePath + ".geo";
        std::string pshPath = carBasePath + ".psh";
        std::string qfsPath = carBasePath + ".qfs";

        // For every file in here that's a BMP, load the data into a Texture object. This lets us easily access textures
        // by an ID.
        // std::map<uint32_t, Texture> carTextures;
        std::map<std::string, uint32_t> remappedTextureIds;
        uint32_t remappedTextureID = 0;

        switch (nfsVersion) {
        case NFSVersion::NFS_3_PS1:
        case NFSVersion::NFS_2_PS1: {
            Shared::FshArchive archive;
            archive.Load(pshPath);
            ASSERT(archive.ExtractAll(carOutPath), "Failed to extract NFS2/3 PSX car texture)");
        } break;
        case NFSVersion::NFS_2:
        case NFSVersion::NFS_2_SE:
            TextureUtils::ExtractQFS(qfsPath, carOutPath);
            break;
        default:
            ASSERT(false, "Poop");
        }

        GeoFile<Platform> geoFile;
        ASSERT(GeoFile<Platform>::Load(geoPath, geoFile), "Could not load GEO file: " << geoPath);

        Car::MetaData const carData = _ParseGEOModels(geoFile);
        return Car(carData, nfsVersion, carName, true);
    }

    template <> Track Loader<PC>::LoadTrack(NFSVersion nfsVersion, std::string const &trackBasePath) {
        LogInfo("Loading Track located at %s", trackBasePath.c_str());
        std::filesystem::path p(trackBasePath);
        Track track(nfsVersion, p.filename().string(), trackBasePath);

        std::string trkPath, colPath, canPath;
        trkPath = trackBasePath + ".trk";
        colPath = trackBasePath + ".col";

        switch (nfsVersion) {
        case NFSVersion::NFS_2:
        case NFSVersion::NFS_2_SE:
            canPath = p.parent_path().parent_path().string() + "/data/pc/" + track.name + "00.can";
            break;
        case NFSVersion::NFS_2_PS1:
            canPath = trackBasePath + "00.can";
            break;
        default:
            ASSERT(false, "Attempting to load unknown NFS version with NFS2 PC Track parser");
        }

        TrkFile<PC> trkFile;
        ColFile<PC> colFile;
        Shared::CanFile canFile;

        ASSERT(Shared::CanFile::Load(canPath, canFile),
               "Could not load CAN file (camera animation): " << canPath); // Load camera intro/outro animation data
        ASSERT(TrkFile<PC>::Load(trkPath, trkFile, track.nfsVersion),
               "Could not load TRK file: " << trkPath); // Load TRK file to get track block specific data
        ASSERT(ColFile<PC>::Load(colPath, colFile, track.nfsVersion),
               "Could not load COL file: " << colPath); // Load Catalogue file to get global (non block specific) data

        track.nBlocks = trkFile.nBlocks;
        track.cameraAnimation = canFile.animPoints;
        track.trackTextureAssets = _ParseTextures(track);
        track.trackBlocks = _ParseTRKModels(trkFile, colFile, track);
        track.globalObjects = _ParseCOLModels(colFile, track);
        track.virtualRoad = _ParseVirtualRoad(colFile);

        LogInfo("Track loaded successfully");

        return track;
    }

    template <> Track Loader<PS1>::LoadTrack(NFSVersion const nfsVersion, std::string const &trackBasePath) {
        LogInfo("Loading Track located at %s", trackBasePath.c_str());
        std::filesystem::path p(trackBasePath);
        Track track(nfsVersion, p.filename().string(), trackBasePath);

        std::string trkPath = trackBasePath + ".trk";
        std::string colPath = trackBasePath + ".col";
        colPath.replace(colPath.find("zz"), 2, "");

        TrkFile<PS1> trkFile;
        ColFile<PS1> colFile;

        ASSERT(TrkFile<PS1>::Load(trkPath, trkFile, nfsVersion),
               "Could not load TRK file: " << trkPath); // Load TRK file to get track block specific data
        ASSERT(ColFile<PS1>::Load(colPath, colFile, nfsVersion),
               "Could not load COL file: " << colPath); // Load Catalogue file to get global (non block specific) data

        track.nBlocks = trkFile.nBlocks;
        track.trackTextureAssets = _ParseTextures(track);
        track.trackBlocks = _ParseTRKModels(trkFile, colFile, track);
        track.globalObjects = _ParseCOLModels(colFile, track);
        track.virtualRoad = _ParseVirtualRoad(colFile);

        LogInfo("Track loaded successfully");

        return track;
    }

    template <> Car::MetaData Loader<PC>::_ParseGEOModels(GeoFile<PC> const &geoFile) {
        Car::MetaData carMetadata;

        for (auto &geoBlock : geoFile.blocks) {
            std::vector<uint32_t> indices;
            std::vector<glm::vec3> verts;
            std::vector<glm::vec3> norms;
            std::vector<glm::vec2> uvs;
            std::vector<uint32_t> texture_indices;

            for (auto vertex : geoBlock.vertices) {
                verts.emplace_back(glm::vec3(vertex) * CAR_SCALE_FACTOR);
            }

            for (auto const &[texMapType, vertex, texName] : geoBlock.polygons) {
                std::string textureName(texName, texName + 4);
                indices.emplace_back(vertex[0]);
                indices.emplace_back(vertex[1]);
                indices.emplace_back(vertex[2]);
                indices.emplace_back(vertex[0]);
                indices.emplace_back(vertex[2]);
                indices.emplace_back(vertex[3]);

                uvs.emplace_back(0.0f, 0.0f);
                uvs.emplace_back(1.0f, 0.0f);
                uvs.emplace_back(1.0f, 1.0f);
                uvs.emplace_back(0.0f, 0.0f);
                uvs.emplace_back(1.0f, 1.0f);
                uvs.emplace_back(0.0f, 1.0f);

                glm::vec3 normal = Utils::CalculateQuadNormal(verts[vertex[0]], verts[vertex[1]], verts[vertex[2]], verts[vertex[3]]);
                // Use the R/L flag to flip normals
                if (texMapType & 0x4) {
                    normal = -normal;
                }

                norms.emplace_back(normal);
                norms.emplace_back(normal);
                norms.emplace_back(normal);
                norms.emplace_back(normal);
                norms.emplace_back(normal);
                norms.emplace_back(normal);

                // Texture gl_texture = car_textures[remapped_texture_ids[textureName]];
                texture_indices.emplace_back(0); // remapped_texture_ids[textureName]);
                texture_indices.emplace_back(0); // remapped_texture_ids[textureName]);
                texture_indices.emplace_back(0); // remapped_texture_ids[textureName]);
                texture_indices.emplace_back(0); // remapped_texture_ids[textureName]);
                texture_indices.emplace_back(0); // remapped_texture_ids[textureName]);
                texture_indices.emplace_back(0); // remapped_texture_ids[textureName]);
            }
            auto center = glm::vec3(glm::vec3(geoBlock.header.position) / 256.f * CAR_SCALE_FACTOR);
            carMetadata.meshes.emplace_back(std::string(PC::PART_NAMES[geoBlock.partIdx]), verts, uvs, texture_indices, norms, indices,
                                            center);
        }

        return carMetadata;
    }

    template <> Car::MetaData Loader<PS1>::_ParseGEOModels(GeoFile<PS1> const &geoFile) {
        Car::MetaData carMetadata;

        for (auto &geoBlock : geoFile.blocks) {
            std::vector<uint32_t> indices;
            std::vector<glm::vec3> verts;
            std::vector<glm::vec3> norms;
            std::vector<glm::vec2> uvs;
            std::vector<uint32_t> texture_indices;

            for (auto vertex : geoBlock.vertices) {
                verts.emplace_back(glm::vec3(vertex) * CAR_SCALE_FACTOR);
            }

            for (auto const &[texMapType, vert_idx, norm_idx, uv_idx, texName] : geoBlock.polygons) {
                std::string textureName(texName, texName + 4);
                indices.emplace_back(vert_idx[0]);
                indices.emplace_back(vert_idx[1]);
                indices.emplace_back(vert_idx[2]);
                indices.emplace_back(vert_idx[0]);
                indices.emplace_back(vert_idx[2]);
                indices.emplace_back(vert_idx[3]);

                uvs.emplace_back(0.0f, 0.0f);
                uvs.emplace_back(1.0f, 0.0f);
                uvs.emplace_back(1.0f, 1.0f);
                uvs.emplace_back(0.0f, 0.0f);
                uvs.emplace_back(1.0f, 1.0f);
                uvs.emplace_back(0.0f, 1.0f);

                glm::vec3 normal =
                    Utils::CalculateQuadNormal(verts[vert_idx[0]], verts[vert_idx[1]], verts[vert_idx[2]], verts[vert_idx[3]]);
                // Use the R/L flag to flip normals
                if (texMapType & 0x4) {
                    normal = -normal;
                }

                norms.emplace_back(normal);
                norms.emplace_back(normal);
                norms.emplace_back(normal);
                norms.emplace_back(normal);
                norms.emplace_back(normal);
                norms.emplace_back(normal);

                // Texture gl_texture = car_textures[remapped_texture_ids[textureName]];
                texture_indices.emplace_back(0); // remapped_texture_ids[textureName]);
                texture_indices.emplace_back(0); // remapped_texture_ids[textureName]);
                texture_indices.emplace_back(0); // remapped_texture_ids[textureName]);
                texture_indices.emplace_back(0); // remapped_texture_ids[textureName]);
                texture_indices.emplace_back(0); // remapped_texture_ids[textureName]);
                texture_indices.emplace_back(0); // remapped_texture_ids[textureName]);
            }
            auto center = glm::vec3(geoBlock.header.position) / 256.f * CAR_SCALE_FACTOR;
            carMetadata.meshes.emplace_back(std::string(PS1::PART_NAMES[geoBlock.partIdx]), verts, uvs, texture_indices, norms, indices,
                                            center);
        }

        return carMetadata;
    }

    template <typename Platform> std::map<uint32_t, TrackTextureAsset> Loader<Platform>::_ParseTextures(Track const &track) {
        Shared::FshArchive archive;
        ASSERT(archive.Load(track.texturePath), "Failed to load texture archive: " << track.texturePath << " - " << archive.LastError());

        std::map<uint32_t, TrackTextureAsset> textureAssetMap;
        size_t max_width{0}, max_height{0};

        uint32_t texId{0};
        if (std::getenv("NFS2_DUMP_FSHNAMES"))
            for (auto const &t : archive.Textures())
                std::fprintf(stderr, "FSHNAME %u '%s' %ux%u\n", texId++, t.Name().c_str(), unsigned(t.Width()), unsigned(t.Height()));
        texId = 0;
        for (auto const &tex : archive.Textures()) {
            // Find the maximum width and height for UV scaling
            max_width = tex.Width() > max_width ? tex.Width() : max_width;
            max_height = tex.Height() > max_height ? tex.Height() : max_height;

            // Get pixel data directly from FSH as RGBA
            textureAssetMap[texId] = TrackTextureAsset(texId, tex.Width(), tex.Height(), tex.ToRGBA());
            texId++;
        }

        // Now that maximum width/height is known, set the Max U/V for the texture
        for (auto &[id, textureAsset] : textureAssetMap) {
            // Attempt to remove potential for sampling texture from transparent area
            textureAsset.maxU = (static_cast<float>(textureAsset.width) / static_cast<float>(max_width)) - 0.005f;
            textureAsset.maxV = (static_cast<float>(textureAsset.height) / static_cast<float>(max_height)) - 0.005f;
        }

        return textureAssetMap;
    }

    // One might question why a TRK parsing function requires the COL file too. Simples, we need XBID 2 for Texture
    // remapping during ONFS texgen.
    template <typename Platform>
    std::vector<LibOpenNFS::TrackBlock> Loader<Platform>::_ParseTRKModels(TrkFile<Platform> const &trkFile, ColFile<Platform> &colFile,
                                                                          Track const &track) {
        LogInfo("Parsing TRK file into ONFS GL structures");
        std::vector<LibOpenNFS::TrackBlock> trackBlocks;

        // Pull out a shorter reference to the texture table
        auto polyToQfsTexTable = colFile.GetExtraObjectBlock(ExtraBlockID::TEXTURE_BLOCK_ID).polyToQfsTexTable;
        if (std::getenv("NFS2_DUMP_TEXTABLE"))
            for (size_t i = 0; i < polyToQfsTexTable.size(); ++i) {
                auto const &t = polyToQfsTexTable[i];
                std::fprintf(stderr, "TEXTAB %zu qfs %u align %04x RGB %u %u %u black %u %u %u\n", i, unsigned(t.texNumber),
                             unsigned(t.alignmentData), unsigned(t.RGB[0]), unsigned(t.RGB[1]), unsigned(t.RGB[2]), unsigned(t.RGBlack[0]),
                             unsigned(t.RGBlack[1]), unsigned(t.RGBlack[2]));
            }

        // Parse out TRKBlock data
        for (auto const &superBlock : trkFile.superBlocks) {
            for (auto rawTrackBlock : superBlock.trackBlocks) {
                // Get position all vertices need to be relative to
                glm::vec3 rawTrackBlockCenter = Utils::PointToVec(trkFile.blockReferenceCoords[rawTrackBlock.serialNum]) * TRACK_SCALE_FACTOR;
                std::vector<uint32_t> trackBlockNeighbourIds;

                // Convert the neighbor int16_t's to uint32_t for OFNS trackblock representation
                if (rawTrackBlock.IsBlockPresent(ExtraBlockID::NEIGHBOUR_BLOCK_ID)) {
                    // if the numbers go beyond the track length they start back at 0, and if they drop below 0 they
                    // start back at the track length - 1
                    for (auto &trackBlockNeighbourRaw :
                         rawTrackBlock.GetExtraObjectBlock(ExtraBlockID::NEIGHBOUR_BLOCK_ID).blockNeighbours) {
                        trackBlockNeighbourIds.push_back(trackBlockNeighbourRaw % trkFile.nBlocks);
                    }
                }

                // Count the number of virtual road positions for this trackblock
                uint32_t nVroadPositions = 0;
                uint32_t vroadStartIndex = 0;
                auto collisionBlock = colFile.GetExtraObjectBlock(ExtraBlockID::COLLISION_BLOCK_ID);
                for (uint32_t vroadIdx = 0; vroadIdx < collisionBlock.nCollisionData; ++vroadIdx) {
                    auto vroadEntry = collisionBlock.collisionData[vroadIdx];
                    if (vroadEntry.blockNumber == rawTrackBlock.serialNum) {
                        if (nVroadPositions == 0) {
                            vroadStartIndex = vroadIdx;
                        }
                        ++nVroadPositions;
                    }
                }

                // Build the base OpenNFS trackblock, to hold all of the geometry and virtual road data, lights, sounds
                // etc. for this portion of track
                LibOpenNFS::TrackBlock trackBlock(rawTrackBlock.serialNum, rawTrackBlockCenter, vroadStartIndex, nVroadPositions,
                                                  trackBlockNeighbourIds);

                // Collate all available Structure References, 3 different ID types can store this information, check
                // them all
                std::vector<StructureRefBlock> structureReferences;
                for (auto &structRefBlockId : {ExtraBlockID::STRUCTURE_REF_BLOCK_A_ID, ExtraBlockID::STRUCTURE_REF_BLOCK_B_ID,
                                               ExtraBlockID::STRUCTURE_REF_BLOCK_C_ID}) {
                    if (rawTrackBlock.IsBlockPresent(structRefBlockId)) {
                        auto structureRefBlock = rawTrackBlock.GetExtraObjectBlock(structRefBlockId);
                        structureReferences.insert(structureReferences.end(), structureRefBlock.structureReferences.begin(),
                                                   structureRefBlock.structureReferences.end());
                    }
                }

                // Pull out structures from trackblock if present
                if (std::getenv("NFS2_DUMP_ANIM")) {
                    for (auto &r : structureReferences)
                        if (r.recType == 3) {
                            std::fprintf(stderr, "ANIM block %u struct %u len %u delay %u:", unsigned(rawTrackBlock.serialNum),
                                         unsigned(r.structureRef), unsigned(r.animLength), unsigned(r.animDelay));
                            for (size_t k = 0; k < r.animKeyframes.size() && k < 6; ++k) {
                                auto const &f = r.animKeyframes[k];
                                std::fprintf(stderr, " [%d %d %d | %d %d %d %d]", f.pt.x, f.pt.y, f.pt.z, int(f.od.x), int(f.od.y), int(f.od.z), int(f.od.w));
                            }
                            std::fprintf(stderr, "\n");
                        }
                }
                if (std::getenv("NFS2_DUMP_REFS")) {
                    const unsigned nStruct = rawTrackBlock.IsBlockPresent(ExtraBlockID::STRUCTURE_BLOCK_ID)
                                                 ? unsigned(rawTrackBlock.GetExtraObjectBlock(ExtraBlockID::STRUCTURE_BLOCK_ID).nStructures) : 0u;
                    for (auto &r : structureReferences)
                        std::fprintf(stderr, "REF block %u type %u struct %u of %u\n", unsigned(rawTrackBlock.serialNum),
                                     unsigned(r.recType), unsigned(r.structureRef), nStruct);
                }
                if (rawTrackBlock.IsBlockPresent(ExtraBlockID::STRUCTURE_BLOCK_ID)) {
                    // Check whether there are enough struct references for how many strucutres there are for this
                    // trackblock
                    if (rawTrackBlock.GetExtraObjectBlock(ExtraBlockID::STRUCTURE_BLOCK_ID).nStructures != structureReferences.size()) {
                        LogWarning("Trk block %d is missing %d structure locations!", (int)rawTrackBlock.serialNum,
                                   rawTrackBlock.GetExtraObjectBlock(ExtraBlockID::STRUCTURE_BLOCK_ID).nStructures -
                                       structureReferences.size());
                    }

                    // Shorter reference to structures for trackblock
                    auto structures = rawTrackBlock.GetExtraObjectBlock(ExtraBlockID::STRUCTURE_BLOCK_ID).structures;

                    // Structures
                    for (uint32_t structureIdx = 0;
                         structureIdx < rawTrackBlock.GetExtraObjectBlock(ExtraBlockID::STRUCTURE_BLOCK_ID).nStructures; ++structureIdx) {
                        // Mesh Data
                        std::vector<uint32_t> structureVertexIndices;
                        std::vector<glm::vec2> structureUVs;
                        std::vector<uint32_t> structureTextureIndices;
                        std::vector<glm::vec3> structureVertices;
                        std::vector<glm::vec4> structureShadingData;
                        std::vector<uint32_t> structureDebugData;
                        std::vector<glm::vec3> structureNormals;

                        // Find the structure reference that matches this structure, else use block default
                        glm::ivec3 structureReferenceCoordinates = trkFile.blockReferenceCoords[rawTrackBlock.serialNum];
                        bool refCoordsFound = false;
                        std::vector<AnimKeyframe> animKeyframes;
                        uint16_t animDelay;

                        if (std::getenv("NFS2_DUMP_REFS")) {
                            int count = 0;
                            for (auto &r : structureReferences)
                                count += r.structureRef == structureIdx;
                            if (count != 1)
                                std::fprintf(stderr, "REFS block %u struct %u: %d references\n", unsigned(rawTrackBlock.serialNum),
                                             structureIdx, count);
                        }
                        for (auto &structureReference : structureReferences) {
                            // Only check fixed type structure references
                            if (structureReference.structureRef == structureIdx) {
                                if (structureReference.recType == 1 || structureReference.recType == 4) {
                                    structureReferenceCoordinates = structureReference.refCoordinates;
                                    refCoordsFound = true;
                                    break;
                                }
                                if (structureReference.recType == 3) {
                                    // For now, if animated, use position 0 of animation sequence
                                    structureReferenceCoordinates = structureReference.animKeyframes[0].pt;
                                    refCoordsFound = true;
                                    animKeyframes = structureReference.animKeyframes;
                                    animDelay = structureReference.animDelay;
                                    break;
                                }
                            }
                        }
                        if (!refCoordsFound) {
                            LogWarning("Couldn't find a reference coordinate for Structure %d in TB %d", structureIdx,
                                       rawTrackBlock.serialNum);
                        }
                        for (uint16_t vertIdx = 0; vertIdx < structures[structureIdx].nVerts; ++vertIdx) {
                            structureVertices.emplace_back(
                                StructLocal(256.f * Utils::PointToVec(structures[structureIdx].vertexTable[vertIdx])) * TRACK_SCALE_FACTOR);
                            structureShadingData.emplace_back(1.0, 1.0f, 1.0f, 1.0f);
                        }
                        if (const char* wb = std::getenv("NFS2_DUMP_STRUCT_BLOCKS")) { // blocks below this number: list all structures
                            if (rawTrackBlock.serialNum < unsigned(std::atoi(wb))) {
                                std::fprintf(stderr, "SB block %u struct %u verts %u polys %u ref %d %d %d tex", unsigned(rawTrackBlock.serialNum),
                                             structureIdx, unsigned(structures[structureIdx].nVerts), unsigned(structures[structureIdx].nPoly),
                                             structureReferenceCoordinates.x, structureReferenceCoordinates.y, structureReferenceCoordinates.z);
                                for (uint32_t q = 0; q < structures[structureIdx].nPoly; ++q)
                                    std::fprintf(stderr, " %u", unsigned(polyToQfsTexTable[structures[structureIdx].polygonTable[q].texture].texNumber));
                                std::fprintf(stderr, "\n");
                            }
                        }
                        if (const char* want = std::getenv("NFS2_DUMP_STRUCT_TEX")) {
                            bool has = false;
                            for (uint32_t q = 0; q < structures[structureIdx].nPoly; ++q)
                                has |= polyToQfsTexTable[structures[structureIdx].polygonTable[q].texture].texNumber == unsigned(std::atoi(want));
                            if (has) {
                                std::fprintf(stderr, "STRUCT block %u idx %u ref %d %d %d\n", unsigned(rawTrackBlock.serialNum), structureIdx,
                                             structureReferenceCoordinates.x, structureReferenceCoordinates.y, structureReferenceCoordinates.z);
                                for (uint32_t q = 0; q < structures[structureIdx].nPoly; ++q) {
                                    auto const &sp = structures[structureIdx].polygonTable[q];
                                    const int other = sp.otherSideTex;
                                    std::fprintf(stderr, "  poly %u vtx %u,%u,%u,%u tex %d (qfs %u) other %d (qfs %d) align %04x\n", q,
                                                 unsigned(sp.vertex[0]), unsigned(sp.vertex[1]), unsigned(sp.vertex[2]), unsigned(sp.vertex[3]),
                                                 int(sp.texture), unsigned(polyToQfsTexTable[sp.texture].texNumber), other,
                                                 other >= 0 && size_t(other) < polyToQfsTexTable.size() ? int(polyToQfsTexTable[other].texNumber) : -1,
                                                 unsigned(polyToQfsTexTable[sp.texture].alignmentData));
                                }
                                for (uint16_t q = 0; q < structures[structureIdx].nVerts; ++q) {
                                    auto const &v = structures[structureIdx].vertexTable[q];
                                    std::fprintf(stderr, "  vert %u %d %d %d\n", unsigned(q), int(v.x), int(v.y), int(v.z));
                                }
                            }
                        }
                        for (uint32_t polyIdx = 0; polyIdx < structures[structureIdx].nPoly; ++polyIdx) {
                            // Remap the COL TextureID's using the COL texture block (XBID2)
                            TEXTURE_BLOCK polygonTexture = polyToQfsTexTable[structures[structureIdx].polygonTable[polyIdx].texture];
                            TrackTextureAsset textureAsset = track.trackTextureAssets.at(polygonTexture.texNumber);
                            /* the texture table's colour (XBID 2 "luminosity") multiplies the texture of every corner */
                            for (int corner = 0; corner < 4; ++corner)
                                structureShadingData[structures[structureIdx].polygonTable[polyIdx].vertex[corner]] =
                                    glm::vec4(polygonTexture.RGB[0] / 255.f, polygonTexture.RGB[1] / 255.f, polygonTexture.RGB[2] / 255.f, 1.f);
                            // Convert the UV's into ONFS space, to enable tiling/mirroring etc based on NFS texture flags
                            std::vector<glm::vec2> transformedUVs =
                                textureAsset.ScaleUVs(GameQuadUVs(polygonTexture.alignmentData, true), false, false);
                            structureUVs.insert(structureUVs.end(), transformedUVs.begin(), transformedUVs.end());

                            // Calculate the normal, as no provided data
                            glm::vec3 normal =
                                Utils::CalculateQuadNormal(structureVertices[structures[structureIdx].polygonTable[polyIdx].vertex[0]],
                                                           structureVertices[structures[structureIdx].polygonTable[polyIdx].vertex[1]],
                                                           structureVertices[structures[structureIdx].polygonTable[polyIdx].vertex[2]],
                                                           structureVertices[structures[structureIdx].polygonTable[polyIdx].vertex[3]]);

                            // Two triangles per raw quad, hence 6 vertices. Normal data and texture index required
                            // per-vertex.
                            for (auto &quadToTriVertNumber : quadToTriVertNumbers) {
                                structureNormals.emplace_back(normal);
                                structureVertexIndices.emplace_back(
                                    structures[structureIdx].polygonTable[polyIdx].vertex[quadToTriVertNumber]);
                                structureTextureIndices.emplace_back(polygonTexture.texNumber);
                                /* low byte: corner | alignment low-byte flags (0x10 two-sided, 0x20 transparent texels) */
                                structureDebugData.emplace_back(
                                    (uint32_t(uint16_t(structures[structureIdx].polygonTable[polyIdx].otherSideTex)) << 16) |
                                    ((uint32_t(polygonTexture.alignmentData) >> 8) << 8) | (uint32_t(polygonTexture.alignmentData) & 0xf0) |
                                    quadToTriVertNumber);
                            }
                        }

                        auto structureModel = TrackGeometry(structureVertices, structureNormals, structureUVs, structureTextureIndices,
                                                            structureVertexIndices, structureShadingData, structureDebugData,
                                                            Utils::PointToVec(structureReferenceCoordinates) * TRACK_SCALE_FACTOR);
                        if (animKeyframes.empty()) {
                            trackBlock.objects.emplace_back(rawTrackBlock.serialNum + structureIdx, EntityType::OBJ_POLY, structureModel,
                                                            0);
                        } else {
                            trackBlock.objects.emplace_back(rawTrackBlock.serialNum + structureIdx, EntityType::OBJ_POLY, structureModel,
                                                            animKeyframes, animDelay, 0);
                        }
                    }
                }

                if (std::getenv("NFS2_DUMP_MEDIAN") && rawTrackBlock.serialNum < 4 && rawTrackBlock.IsBlockPresent(ExtraBlockID::MEDIAN_BLOCK_ID)) {
                    auto const &m = rawTrackBlock.GetExtraObjectBlock(ExtraBlockID::MEDIAN_BLOCK_ID);
                    std::fprintf(stderr, "MEDIAN block %u: %zu records\n", unsigned(rawTrackBlock.serialNum), m.medianData.size());
                    for (size_t i = 0; i < m.medianData.size() && i < 6; ++i) {
                        auto const &d = m.medianData[i];
                        auto const *b = reinterpret_cast<uint8_t const *>(&d);
                        std::fprintf(stderr, "  rec %zu:", i);
                        for (size_t k = 0; k < sizeof(d); ++k) std::fprintf(stderr, " %02x", b[k]);
                        std::fprintf(stderr, "\n");
                    }
                }
                // Track Mesh Data
                std::vector<uint32_t> trackBlockVertexIndices;
                std::vector<glm::vec2> trackBlockUVs;
                std::vector<uint32_t> trackBlockTextureIndices;
                std::vector<glm::vec3> trackBlockVertices;
                std::vector<glm::vec4> trackBlockShadingData;
                std::vector<uint32_t> trackBlockDebugData;
                std::vector<glm::vec3> trackBlockNormals;

                // Base Track Geometry
                glm::ivec3 blockRefCoord = {};

                static const char *allPolys = std::getenv("NFS2_ALL_POLYS"); // experiment: low/med/high resolution polygons
                int32_t const polyBegin = allPolys ? 0 : (rawTrackBlock.nLowResPoly + rawTrackBlock.nMedResPoly);
                if (std::getenv("NFS2_DUMP_GROUPS") && rawTrackBlock.serialNum < 6) {
                    std::fprintf(stderr, "GROUPS block %u verts stick %u low %u med %u high %u (table %zu) polys low %u med %u high %u\n",
                                 unsigned(rawTrackBlock.serialNum), unsigned(rawTrackBlock.nStickToNextVerts), unsigned(rawTrackBlock.nLowResVert),
                                 unsigned(rawTrackBlock.nMedResVert), unsigned(rawTrackBlock.nHighResVert), rawTrackBlock.vertexTable.size(),
                                 unsigned(rawTrackBlock.nLowResPoly), unsigned(rawTrackBlock.nMedResPoly), unsigned(rawTrackBlock.nHighResPoly));
                    unsigned lo = 0;
                    for (int g = 0; g < 3; ++g) {
                        unsigned n = g == 0 ? rawTrackBlock.nLowResPoly : g == 1 ? rawTrackBlock.nMedResPoly : rawTrackBlock.nHighResPoly;
                        std::fprintf(stderr, "  group %d: ", g);
                        for (unsigned i = 0; i < n && i < 12; ++i) {
                            auto const &pg = rawTrackBlock.polygonTable[lo + i];
                            std::fprintf(stderr, "[tex %d vtx %u,%u,%u,%u] ", int(polyToQfsTexTable[pg.texture].texNumber), unsigned(pg.vertex[0]),
                                         unsigned(pg.vertex[1]), unsigned(pg.vertex[2]), unsigned(pg.vertex[3]));
                        }
                        std::fprintf(stderr, "\n");
                        lo += n;
                    }
                }
                int32_t const vertTotal = allPolys ? int32_t(rawTrackBlock.vertexTable.size())
                                                   : rawTrackBlock.nStickToNextVerts + rawTrackBlock.nHighResVert;
                for (int32_t vertIdx = 0; vertIdx < vertTotal; vertIdx++) {
                    if (vertIdx < rawTrackBlock.nStickToNextVerts) {
                        // If in last block go get ref coord of first block, else get ref of next block
                        blockRefCoord = (rawTrackBlock.serialNum == track.nBlocks - 1)
                                            ? trkFile.blockReferenceCoords[0]
                                            : trkFile.blockReferenceCoords[rawTrackBlock.serialNum + 1];
                    } else {
                        blockRefCoord = trkFile.blockReferenceCoords[rawTrackBlock.serialNum];
                    }

                    trackBlockVertices.emplace_back(
                        (Utils::PointToVec(blockRefCoord) + (256.f * Utils::PointToVec(rawTrackBlock.vertexTable[vertIdx]))) *
                        TRACK_SCALE_FACTOR);
                    if (std::getenv("NFS2_DUMP_BLOCK") && rawTrackBlock.serialNum == unsigned(std::atoi(std::getenv("NFS2_DUMP_BLOCK")))) {
                        auto const &w = trackBlockVertices.back() / TRACK_SCALE_FACTOR / 65536.f;
                        std::fprintf(stderr, "VERT %d %.2f %.2f %.2f\n", vertIdx, w.x, w.y, w.z);
                    }
                    trackBlockShadingData.emplace_back(1.f, 1.f, 1.f, 1.f);
                }
                for (int32_t polyIdx = polyBegin;
                     polyIdx < (rawTrackBlock.nLowResPoly + rawTrackBlock.nMedResPoly + rawTrackBlock.nHighResPoly); ++polyIdx) {
                    /* Degenerate quad (two equal corners, e.g. a,b,c,c) = triangle. Some of them name the wrong apex vertex
                     * (a nearby helper vertex, e.g. half-way to the right one), which leaves a gap to the neighbour polygons
                     * (tr03 block 47, tr06 block 18). The right apex d is the vertex that the neighbours connect to both other
                     * corners u1, u2: edges u1-d and u2-d exist in other polygons of the block. If the triangle's corner v
                     * is not that vertex, replace it by d (the nearest such d on v's side of u1-u2). NFS2_NO_GAPFIX=1 disables. */
                    static const bool noGapFix = std::getenv("NFS2_NO_GAPFIX") != nullptr;
                    {
                        auto &pg = rawTrackBlock.polygonTable[polyIdx];
                        uint8_t tri[4];
                        int n = 0;
                        for (int k = 0; k < 4; ++k)
                            if (pg.vertex[k] != pg.vertex[(k + 3) % 4]) tri[n++] = pg.vertex[k];
                        int32_t const polyEnd = rawTrackBlock.nLowResPoly + rawTrackBlock.nMedResPoly + rawTrackBlock.nHighResPoly;
                        auto hasEdge = [&](unsigned x, unsigned y) {
                            for (int32_t o = polyBegin; o < polyEnd; ++o) {
                                if (o == polyIdx) continue;
                                auto const &op = rawTrackBlock.polygonTable[o];
                                for (int e = 0; e < 4; ++e) {
                                    const unsigned e0 = op.vertex[e], e1 = op.vertex[(e + 1) % 4];
                                    if ((e0 == x && e1 == y) || (e0 == y && e1 == x)) return true;
                                }
                            }
                            return false;
                        };
                        if (!noGapFix && n == 3) {
                            int bestV = -1, bestD = -1;
                            float bestDist = 1e30f;
                            for (int k = 0; k < 3; ++k) {
                                const unsigned u1 = tri[(k + 1) % 3], u2 = tri[(k + 2) % 3];
                                if (hasEdge(u1, tri[k]) && hasEdge(u2, tri[k])) continue; // v is already connected properly
                                const glm::vec3 v = trackBlockVertices[tri[k]], p1 = trackBlockVertices[u1], p2 = trackBlockVertices[u2];
                                const glm::vec3 side = glm::cross(p2 - p1, v - p1);
                                for (size_t d = 0; d < trackBlockVertices.size(); ++d) {
                                    if (d == tri[0] || d == tri[1] || d == tri[2]) continue;
                                    const glm::vec3 dv = trackBlockVertices[d];
                                    if (glm::dot(side, glm::cross(p2 - p1, dv - p1)) <= 0.f) continue;
                                    if (!hasEdge(u1, unsigned(d)) || !hasEdge(u2, unsigned(d))) continue;
                                    const float dist = glm::length(dv - v);
                                    if (dist < bestDist) {
                                        bestDist = dist;
                                        bestV = tri[k];
                                        bestD = int(d);
                                    }
                                }
                            }
                            if (bestV >= 0) {
                                if (std::getenv("NFS2_DUMP_DEGEN"))
                                    std::fprintf(stderr, "GAPFIX block %u poly %d vtx %u,%u,%u,%u: %d -> %d (moved %.2f, triangle edge %.2f)\n",
                                                 unsigned(rawTrackBlock.serialNum), polyIdx, unsigned(pg.vertex[0]), unsigned(pg.vertex[1]),
                                                 unsigned(pg.vertex[2]), unsigned(pg.vertex[3]), bestV, bestD,
                                                 double(bestDist / 65536.f / std::abs(TRACK_SCALE_FACTOR.y)),
                                                 double(glm::length(trackBlockVertices[tri[0]] - trackBlockVertices[tri[1]]) / 65536.f /
                                                        std::abs(TRACK_SCALE_FACTOR.y)));
                                for (auto &vi : pg.vertex)
                                    if (vi == bestV) vi = uint8_t(bestD);
                            }
                        }
                    }
                    if (std::getenv("NFS2_DUMP_BLOCK") && rawTrackBlock.serialNum == unsigned(std::atoi(std::getenv("NFS2_DUMP_BLOCK")))) {
                        auto const &pg = rawTrackBlock.polygonTable[polyIdx];
                        std::fprintf(stderr, "POLY %d vtx %u,%u,%u,%u tex %u\n", polyIdx, unsigned(pg.vertex[0]), unsigned(pg.vertex[1]),
                                     unsigned(pg.vertex[2]), unsigned(pg.vertex[3]), unsigned(pg.texture));
                    }
                    if (std::getenv("NFS2_DUMP_DEGEN")) {
                        auto const &pg = rawTrackBlock.polygonTable[polyIdx];
                        if (pg.vertex[0] == pg.vertex[1] || pg.vertex[1] == pg.vertex[2] || pg.vertex[2] == pg.vertex[3] ||
                            pg.vertex[0] == pg.vertex[3] || pg.vertex[0] == pg.vertex[2] || pg.vertex[1] == pg.vertex[3])
                            std::fprintf(stderr, "DEGEN block %u poly %d vtx %u,%u,%u,%u tex %u otherSide %04x (verts %u, stick %u, hi %u, poly begin %d)\n",
                                         unsigned(rawTrackBlock.serialNum), polyIdx, unsigned(pg.vertex[0]), unsigned(pg.vertex[1]),
                                         unsigned(pg.vertex[2]), unsigned(pg.vertex[3]), unsigned(pg.texture), 
                                         unsigned(uint16_t(pg.otherSideTex)), unsigned(vertTotal), unsigned(rawTrackBlock.nStickToNextVerts),
                                         unsigned(rawTrackBlock.nHighResVert), polyBegin);
                    }
                    // Remap the COL TextureID's using the COL texture block (XBID2)
                    TEXTURE_BLOCK polygonTexture = polyToQfsTexTable[rawTrackBlock.polygonTable[polyIdx].texture];
                    TrackTextureAsset textureAsset = track.trackTextureAssets.at(polygonTexture.texNumber);
                    // Convert the UV's into ONFS space, to enable tiling/mirroring etc based on NFS texture flags
                    std::vector<glm::vec2> transformedUVs = textureAsset.ScaleUVs(GameQuadUVs(polygonTexture.alignmentData), false, false);
                    trackBlockUVs.insert(trackBlockUVs.end(), transformedUVs.begin(), transformedUVs.end());
                    // Calculate the normal, as no provided data
                    glm::vec3 normal = Utils::CalculateQuadNormal(trackBlockVertices[rawTrackBlock.polygonTable[polyIdx].vertex[0]],
                                                                  trackBlockVertices[rawTrackBlock.polygonTable[polyIdx].vertex[1]],
                                                                  trackBlockVertices[rawTrackBlock.polygonTable[polyIdx].vertex[2]],
                                                                  trackBlockVertices[rawTrackBlock.polygonTable[polyIdx].vertex[3]]);

                    // Two triangles per raw quad, hence 6 vertices. Normal data and texture index required per-vertex.
                    for (auto &quadToTriVertNumber : quadToTriVertNumbers) {
                        trackBlockNormals.emplace_back(normal);
                        trackBlockVertexIndices.emplace_back(rawTrackBlock.polygonTable[polyIdx].vertex[quadToTriVertNumber]);
                        trackBlockTextureIndices.emplace_back(polygonTexture.texNumber);
                        /* per vertex: texture alignment flags and the corner within the quad */
                        /* per vertex: raw otherSideTex (corner shades) << 16, alignment flags (alignment >> 8) << 8,
                         * corner within the quad */
                        trackBlockDebugData.emplace_back((uint32_t(uint16_t(rawTrackBlock.polygonTable[polyIdx].otherSideTex)) << 16) |
                                                         ((uint32_t(polygonTexture.alignmentData) >> 8) << 8) | quadToTriVertNumber);
                    }
                }

                TrackGeometry trackBlockModel(trackBlockVertices, trackBlockNormals, trackBlockUVs, trackBlockTextureIndices,
                                              trackBlockVertexIndices, trackBlockShadingData, trackBlockDebugData, glm::vec3());
                trackBlock.track.emplace_back(rawTrackBlock.serialNum, EntityType::ROAD, trackBlockModel, 0);

                // Add the parsed ONFS trackblock to the list of trackblocks
                trackBlocks.push_back(trackBlock);
            }
        }
        return trackBlocks;
    }

    template <typename Platform> std::vector<TrackVRoad> Loader<Platform>::_ParseVirtualRoad(ColFile<Platform> &colFile) {
        std::vector<TrackVRoad> virtualRoad;

        if (!colFile.IsBlockPresent(ExtraBlockID::COLLISION_BLOCK_ID)) {
            LogWarning("Col file is missing virtual road data");
            return virtualRoad;
        }

        for (auto &vroadEntry : colFile.GetExtraObjectBlock(ExtraBlockID::COLLISION_BLOCK_ID).collisionData) {
            // Transform NFS2 coords into ONFS 3d space
            glm::vec3 vroadCenter = Utils::PointToVec(vroadEntry.trackPosition) * TRACK_SCALE_FACTOR;
            vroadCenter.y += 0.2f;

            // Get VROAD forward and normal vectors, fake a right vector
            glm::vec3 right = glm::vec3(vroadEntry.rightVec) * TRACK_SCALE_FACTOR;
            glm::vec3 forward = glm::vec3(vroadEntry.fwdVec) * TRACK_SCALE_FACTOR;
            glm::vec3 normal = glm::vec3(vroadEntry.vertVec) * TRACK_SCALE_FACTOR;

            glm::vec3 leftWall = static_cast<float>(vroadEntry.leftBorder) * right * 2.f;
            glm::vec3 rightWall = static_cast<float>(vroadEntry.rightBorder) * right * 2.f;
            glm::vec3 lateralRespawn = static_cast<float>(vroadEntry.postCrashPosition) * right; // TODO: This is incorrect

            // Adjust vroadCenter to be the actual midpoint between left and right walls
            // vroadCenter += (leftWall + rightWall) / 2.f;

            virtualRoad.emplace_back(vroadCenter, glm::vec3(), normal, forward, right, leftWall, rightWall, vroadEntry.unknown2);
        }

        return virtualRoad;
    }

    template class Loader<PC>;

    template <typename Platform>
    std::vector<TrackEntity> Loader<Platform>::_ParseCOLModels(ColFile<Platform> &colFile, Track const &track) {
        LogInfo("Parsing COL file into ONFS GL structures");
        std::vector<TrackEntity> colEntities;

        // Shorter reference to structures and texture table
        auto structures = colFile.GetExtraObjectBlock(ExtraBlockID::STRUCTURE_BLOCK_ID).structures;
        auto polyToQfsTexTable = colFile.GetExtraObjectBlock(ExtraBlockID::TEXTURE_BLOCK_ID).polyToQfsTexTable;

        // Parse out COL data
        for (uint32_t structureIdx = 0; structureIdx < colFile.GetExtraObjectBlock(ExtraBlockID::STRUCTURE_BLOCK_ID).nStructures;
             ++structureIdx) {
            std::vector<uint32_t> globalStructureVertexIndices;
            std::vector<glm::vec2> globalStructureUVs;
            std::vector<uint32_t> globalStructureTextureIndices;
            std::vector<glm::vec3> globalStructureVertices;
            std::vector<glm::vec4> globalStructureShadingData;
            std::vector<glm::vec3> globalStructureNormals;

            std::vector<uint32_t> globalStructureDebugData;

            /* Global structures are models shared by the whole track: every reference (fixed types 1 and 4, animated
             * type 3 at its first keyframe) places one instance (e.g. the same railing segment many times). */
            struct Instance {
                glm::ivec3 position;
                std::vector<AnimKeyframe> keyframes;
                uint16_t animDelay = 0;
            };
            std::vector<Instance> instances;
            for (auto &structure : colFile.GetExtraObjectBlock(ExtraBlockID::STRUCTURE_REF_BLOCK_A_ID).structureReferences) {
                if (structure.structureRef != structureIdx) continue;
                if (structure.recType == 1 || structure.recType == 4) {
                    instances.push_back({structure.refCoordinates, {}, 0});
                } else if (structure.recType == 3 && !structure.animKeyframes.empty()) {
                    instances.push_back({structure.animKeyframes[0].pt, structure.animKeyframes, structure.animDelay});
                }
            }
            if (std::getenv("NFS2_DUMP_REFS"))
                std::fprintf(stderr, "COL struct %u: %zu instances\n", structureIdx, instances.size());
            if (std::getenv("NFS2_DUMP_ANIM"))
                for (auto const &in : instances)
                    if (!in.keyframes.empty()) {
                        std::fprintf(stderr, "COLANIM struct %u len %zu delay %u:", structureIdx, in.keyframes.size(), unsigned(in.animDelay));
                        for (size_t k = 0; k < in.keyframes.size() && k < (std::getenv("NFS2_DUMP_ANIM")[0] == '2' ? 400u : 5u); ++k) {
                            auto const &f = in.keyframes[k];
                            std::fprintf(stderr, " [%d %d %d | %d %d %d %d]", f.pt.x, f.pt.y, f.pt.z, int(f.od.x), int(f.od.y), int(f.od.z), int(f.od.w));
                        }
                        std::fprintf(stderr, "\n");
                    }
            if (instances.empty()) {
                LogWarning("Couldn't find a reference coordinate for Structure %d in COL file", structureIdx);
                continue;
            }
            for (uint16_t vertIdx = 0; vertIdx < structures[structureIdx].nVerts; ++vertIdx) {
                globalStructureVertices.emplace_back(
                    StructLocal(256.f * Utils::PointToVec(structures[structureIdx].vertexTable[vertIdx])) * TRACK_SCALE_FACTOR);
                globalStructureShadingData.emplace_back(1.0, 1.0f, 1.0f, 1.0f);
            }

            for (uint32_t polyIdx = 0; polyIdx < structures[structureIdx].nPoly; ++polyIdx) {
                // Remap the COL TextureID's using the COL texture block (XBID2)
                TEXTURE_BLOCK polygonTexture = polyToQfsTexTable[structures[structureIdx].polygonTable[polyIdx].texture];
                TrackTextureAsset textureAsset = track.trackTextureAssets.at(polygonTexture.texNumber);
                for (int corner = 0; corner < 4; ++corner)
                    globalStructureShadingData[structures[structureIdx].polygonTable[polyIdx].vertex[corner]] =
                        glm::vec4(polygonTexture.RGB[0] / 255.f, polygonTexture.RGB[1] / 255.f, polygonTexture.RGB[2] / 255.f, 1.f);
                // Calculate the normal, as no provided data
                glm::vec3 normal =
                    Utils::CalculateQuadNormal(globalStructureVertices[structures[structureIdx].polygonTable[polyIdx].vertex[0]],
                                               globalStructureVertices[structures[structureIdx].polygonTable[polyIdx].vertex[1]],
                                               globalStructureVertices[structures[structureIdx].polygonTable[polyIdx].vertex[2]],
                                               globalStructureVertices[structures[structureIdx].polygonTable[polyIdx].vertex[3]]);

                std::vector<glm::vec2> const quadUVs = textureAsset.ScaleUVs(GameQuadUVs(polygonTexture.alignmentData, true), false, false);
                globalStructureUVs.insert(globalStructureUVs.end(), quadUVs.begin(), quadUVs.end());

                // Two triangles per raw quad, hence 6 vertices. Normal data and texture index required per-vertex.
                for (auto &quadToTriVertNumber : quadToTriVertNumbers) {
                    globalStructureNormals.push_back(normal);
                    globalStructureVertexIndices.push_back(structures[structureIdx].polygonTable[polyIdx].vertex[quadToTriVertNumber]);
                    globalStructureTextureIndices.push_back(polygonTexture.texNumber);
                    /* same debug data as block structures: otherSideTex, alignment flags, low-byte flags, corner */
                    globalStructureDebugData.push_back(
                        (uint32_t(uint16_t(structures[structureIdx].polygonTable[polyIdx].otherSideTex)) << 16) |
                        ((uint32_t(polygonTexture.alignmentData) >> 8) << 8) | (uint32_t(polygonTexture.alignmentData) & 0xf0) |
                        quadToTriVertNumber);
                }
            }

            for (auto const &instance : instances) {
                glm::vec3 position = Utils::PointToVec(instance.position) * TRACK_SCALE_FACTOR;
                TrackGeometry globalStructureModel(globalStructureVertices, globalStructureNormals, globalStructureUVs,
                                                   globalStructureTextureIndices, globalStructureVertexIndices, globalStructureShadingData,
                                                   globalStructureDebugData, position);
                if (instance.keyframes.empty()) {
                    colEntities.emplace_back(structureIdx, EntityType::GLOBAL, globalStructureModel, 0);
                } else {
                    colEntities.emplace_back(structureIdx, EntityType::GLOBAL, globalStructureModel, instance.keyframes,
                                             instance.animDelay, 0);
                }
            }
        }

        return colEntities;
    }
    template class Loader<PS1>;

} // namespace LibOpenNFS::NFS2
