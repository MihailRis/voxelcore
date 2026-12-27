#include "WorldGenerator.hpp"

#include "maths/util.hpp"
#include "content/Content.hpp"
#include "voxels/Block.hpp"
#include "voxels/Chunk.hpp"
#include "GeneratorDef.hpp"
#include "VoxelFragment.hpp"
#include "util/timeutil.hpp"
#include "util/listutil.hpp"
#include "maths/voxmaths.hpp"
#include "maths/util.hpp"
#include "debug/Logger.hpp"

#include <cstring>
#include <algorithm>

static debug::Logger logger("world-generator");

/// @brief Max number of biome parameters
static inline constexpr uint MAX_PARAMETERS = 4;

/// @brief Initial + wide_structs + biomes + heightmaps + complete
static inline constexpr uint BASIC_PROTOTYPE_LAYERS = 5;

/// @brief Max distance from chunk to non-wide structure affecting it
static inline constexpr int STRUCTS_CHUNKS_RADIUS = 1;

static inline uint count_levels(const GeneratorDef& def) {
    return BASIC_PROTOTYPE_LAYERS + def.wideStructsChunksRadius * 2;
}

WorldGenerator::WorldGenerator(WorldGenContext& context)
    : context(context),
      def(context.def),
      content(context.content),
      surroundMap(0, count_levels(context.def)) {
    uint levels = count_levels(def);

    logger.info() << "total number of prototype levels is " << levels;
    surroundMap.setOutCallback([this](int const x, int const z, int8_t) {
        this->context.release(x, z);
    });
    surroundMap.setLevelCallback(1, [this](int const x, int const z) {
        this->context.acquire(x, z);
    });
    surroundMap.setLevelCallback(def.wideStructsChunksRadius + 1, 
    [this](int const x, int const z) {
        generateStructuresWide(this->context.require(x, z), x, z);
    });
    surroundMap.setLevelCallback(levels-3, [this](int const x, int const z) {
        generateBiomes(this->context.require(x, z), x, z);
    });
    surroundMap.setLevelCallback(levels-2, [this](int const x, int const z) {
        generateHeightmap(this->context.require(x, z), x, z);
    });
    surroundMap.setLevelCallback(levels-1, [this](int const x, int const z) {
        generateStructures(this->context.require(x, z), x, z);
    });
}

WorldGenerator::~WorldGenerator() {
    surroundMap.clear();
}

static inline void generate_pole(
    const BlocksLayers& layers,
    int top, int bottom,
    int seaLevel,
    voxel* voxels,
    int x, int z
) {
    uint y = std::min<uint>(top, CHUNK_H - 1);
    uint layerExtension = 0;
    for (const auto& layer : layers.layers) {
        // skip layer if can't be generated under sea level
        if (y < seaLevel && !layer.belowSeaLevel) {
            layerExtension = std::max(0, layer.height);
            continue;
        }
        int layerHeight = layer.height;
        if (layerHeight == -1) {
            // resizeable layer
            layerHeight = y - layers.lastLayersHeight - bottom + 1;
        } else {
            layerHeight += layerExtension;
        }
        layerHeight = std::min(
            static_cast<uint>(layerHeight), std::min<uint>(CHUNK_H - 1, y + 1)
        );

        for (uint i = 0; i < layerHeight; i++, y--) {
            voxels[vox_index(x, y, z)].id = layer.rt.id;
        }
        layerExtension = 0;
    }
}

static inline const Biome* choose_biome(
    const std::vector<Biome>& biomes,
    const std::vector<std::shared_ptr<Heightmap>>& maps,
    uint x, uint z
) {
    uint paramsCount = maps.size();
    float params[MAX_PARAMETERS];
    for (uint i = 0; i < paramsCount; i++) {
        params[i] = maps[i]->getUnchecked(x, z);
    }
    const Biome* chosenBiome = nullptr;
    float chosenScore = std::numeric_limits<float>::infinity();
    for (const auto& biome : biomes) {
        float score = 0.0f;
        for (uint i = 0; i < paramsCount; i++) {
            score += glm::abs((params[i] - biome.parameters[i].value) / 
                              biome.parameters[i].weight);
        }
        if (score < chosenScore || std::isinf(chosenScore)) {
            chosenScore = score;
            chosenBiome = &biome;
        }
    }
    assert(chosenBiome != nullptr);
    return chosenBiome;
}

inline AABB gen_chunk_aabb(int chunkX, int chunkZ) {
    return AABB({chunkX * CHUNK_W, 0, chunkZ * CHUNK_D}, 
                {(chunkX + 1)*CHUNK_W, 256, (chunkZ + 1) * CHUNK_D});
}

static bool is_line_affecting(
    const LinePlacement& line, const glm::ivec2& chunk
) {
    AABB aabb(line.a, line.b);
    aabb.fix();
    aabb.a -= line.radius;
    aabb.b += line.radius;
    return chunk.x >= floordiv<CHUNK_W>(aabb.a.x) &&
           chunk.x <= floordiv<CHUNK_W>(aabb.b.x) &&
           chunk.y >= floordiv<CHUNK_D>(aabb.a.z) &&
           chunk.y <= floordiv<CHUNK_D>(aabb.b.z);
}

static bool is_block_affecting(
    const BlockPlacement& block, const Block& def, const glm::ivec2& chunk
) {
    const auto& rot = def.rotations.variants[block.rotation & 0b11];

    glm::ivec3 minp = block.position;
    glm::ivec3 maxp = block.position;
    const auto size = def.size;
    for (int sy = 0; sy < size.y; sy++) {
        for (int sz = 0; sz < size.z; sz++) {
            for (int sx = 0; sx < size.x; sx++) {
                glm::ivec3 p = block.position;
                p += rot.axes[0] * sx;
                p += rot.axes[1] * sy;
                p += rot.axes[2] * sz;
                minp = glm::min(minp, p);
                maxp = glm::max(maxp, p);
            }
        }
    }
    return chunk.x >= floordiv<CHUNK_W>(minp.x) &&
           chunk.x <= floordiv<CHUNK_W>(maxp.x) &&
           chunk.y >= floordiv<CHUNK_D>(minp.z) &&
           chunk.y <= floordiv<CHUNK_D>(maxp.z);
}

void WorldGenerator::collectPlacement(
    std::vector<Placement>& dst,
    const Placement& placement,
    const glm::ivec2& source,
    const glm::ivec2& chunk
) const {
    int priority = placement.priority;
    if (auto sp = std::get_if<StructurePlacement>(&placement.placement)) {
        auto offset = chunk - source;
        if (std::abs(offset.x) > 1 || std::abs(offset.y) > 1) {
            return;
        }
        const auto& fragment =
            *def.structures[sp->structure]->fragments[sp->rotation];
        auto position =
            glm::ivec3(source.x * CHUNK_W, 0, source.y * CHUNK_D) +
            sp->position;
        auto size = fragment.getSize() + glm::ivec3(0, CHUNK_H, 0);
        AABB aabb(position, position + size);
        if (gen_chunk_aabb(chunk.x, chunk.y).intersects(aabb)) {
            dst.emplace_back(
                priority,
                StructurePlacement {
                    sp->structure,
                    sp->position -
                        glm::ivec3(offset.x * CHUNK_W, 0, offset.y * CHUNK_D),
                    sp->rotation}
            );
        }
    } else if (auto lp = std::get_if<LinePlacement>(&placement.placement)) {
        if (is_line_affecting(*lp, chunk)) {
            dst.push_back(placement);
        }
    } else {
        const auto& bp = std::get<BlockPlacement>(placement.placement);
        const auto& blockDef = content.getIndices()->blocks.require(bp.block);
        if (is_block_affecting(bp, blockDef, chunk)) {
            // relative
            auto position =
                bp.position -
                glm::ivec3(chunk.x * CHUNK_W, 0, chunk.y * CHUNK_D);
            bool owner = chunk.x == floordiv<CHUNK_W>(bp.position.x) &&
                         chunk.y == floordiv<CHUNK_D>(bp.position.z);
            dst.emplace_back(
                priority,
                BlockPlacement {bp.block, position, bp.rotation, !owner}
            );
        }
    }
}

std::vector<Placement> WorldGenerator::collectPlacements(
    int chunkX, int chunkZ
) const {
    std::vector<Placement> collected;

    auto collect = [&](int radius, auto placements) {
        for (int z = chunkZ - radius; z <= chunkZ + radius; z++) {
            for (int x = chunkX - radius; x <= chunkX + radius; x++) {
                const auto prototype = context.find(x, z);
                if (prototype == nullptr) {
                    continue;
                }
                for (const auto& placement : prototype->*placements) {
                    collectPlacement(
                        collected, placement, {x, z}, {chunkX, chunkZ}
                    );
                }
            }
        }
    };
    int wideRadius = def.wideStructsChunksRadius;
    collect(
        std::max(wideRadius, STRUCTS_CHUNKS_RADIUS),
        &ChunkPrototype::widePlacements
    );
    collect(STRUCTS_CHUNKS_RADIUS, &ChunkPrototype::placements);
    return collected;
}

void WorldGenerator::filterInvalid(std::vector<Placement>& placements) const {
    auto isInvalid = [this](const Placement& placement) {
        auto sp = std::get_if<StructurePlacement>(&placement.placement);
        if (sp == nullptr ||
            (sp->structure >= 0 && sp->structure < def.structures.size())) {
            return false;
        }
        logger.error() << "invalid structure index " << sp->structure;
        return true;
    };
    placements.erase(
        std::remove_if(placements.begin(), placements.end(), isInvalid),
        placements.end()
    );
}

void WorldGenerator::generateStructuresWide(
    ChunkPrototype& prototype, int chunkX, int chunkZ
) {
    if (prototype.level >= ChunkPrototypeLevel::WIDE_STRUCTS) {
        return;
    }
    prototype.widePlacements = def.script->placeStructuresWide(
        {chunkX * CHUNK_W, chunkZ * CHUNK_D}, {CHUNK_W, CHUNK_D}, CHUNK_H
    );
    filterInvalid(prototype.widePlacements);
    prototype.level = ChunkPrototypeLevel::WIDE_STRUCTS;
}

void WorldGenerator::generateStructures(
    ChunkPrototype& prototype, int chunkX, int chunkZ
) {
    if (prototype.level >= ChunkPrototypeLevel::STRUCTURES) {
        return;
    }
    const auto& biomes = prototype.biomes;
    const auto& heightmap = prototype.heightmap;

    prototype.placements = def.script->placeStructures(
        {chunkX * CHUNK_W, chunkZ * CHUNK_D}, {CHUNK_W, CHUNK_D},
        heightmap, CHUNK_H
    );
    filterInvalid(prototype.placements);

    util::PseudoRandom structsRand;
    structsRand.setSeed(chunkX, chunkZ);

    // Place structures defined in biome
    auto heights = heightmap->getValues();
    for (uint z = 0; z < CHUNK_D; z++) {
        for (uint x = 0; x < CHUNK_W; x++) {
            float rand = structsRand.randFloat();
            const Biome* biome = biomes[z * CHUNK_W + x];
            int structureId = biome->structures.choose(rand, -1);
            if (structureId == -1) {
                continue;
            }
            uint8_t rotation = structsRand.randU32() % 4;
            int height = heights[z * CHUNK_W + x] * CHUNK_H;
            if (height < def.seaLevel) {
                continue;
            }
            auto& structure = *def.structures[structureId];
            auto& fragment = *structure.fragments[rotation];
            glm::ivec3 position {x, height-structure.meta.lowering, z};
            position.x -= fragment.getSize().x / 2;
            position.z -= fragment.getSize().z / 2;
            prototype.placements.emplace_back(
                1, StructurePlacement {structureId, position, rotation}
            );
        }
    }
    prototype.level = ChunkPrototypeLevel::STRUCTURES;
}

void WorldGenerator::generateBiomes(
    ChunkPrototype& prototype, int chunkX, int chunkZ
) {
    if (prototype.level >= ChunkPrototypeLevel::BIOMES) {
        return;
    }
    uint bpd = def.biomesBPD;
    auto biomeParams = def.script->generateParameterMaps(
        {floordiv(chunkX * CHUNK_W, bpd), floordiv(chunkZ * CHUNK_D, bpd)},
        {floordiv(CHUNK_W, bpd)+1, floordiv(CHUNK_D, bpd)+1},
        bpd
    );
    for (auto index : def.heightmapInputs) {
        // copy non-scaled maps
        auto copy = std::make_shared<Heightmap>(*biomeParams[index]);
        copy->resize(
            floordiv(CHUNK_W, def.heightsBPD) + 1,
            floordiv(CHUNK_D, def.heightsBPD) + 1,
            def.heightsInterpolation
        );
        prototype.heightmapInputs.push_back(std::move(copy));
    }
    for (const auto& map : biomeParams) {
        map->resize(
            CHUNK_W + bpd, CHUNK_D + bpd, def.biomesInterpolation
        );
        map->crop(0, 0, CHUNK_W, CHUNK_D);
    }
    const auto& biomes = def.biomes;

    auto chunkBiomes = std::make_unique<const Biome*[]>(CHUNK_W*CHUNK_D);
    for (uint z = 0; z < CHUNK_D; z++) {
        for (uint x = 0; x < CHUNK_W; x++) {
            chunkBiomes.get()[z * CHUNK_W + x] =
                choose_biome(biomes, biomeParams, x, z);
        }
    }
    prototype.biomes = std::move(chunkBiomes);
    prototype.level = ChunkPrototypeLevel::BIOMES;
}

void WorldGenerator::generateHeightmap(
    ChunkPrototype& prototype, int chunkX, int chunkZ
) {
    if (prototype.level >= ChunkPrototypeLevel::HEIGHTMAP) {
        return;
    }
    uint bpd = def.heightsBPD;
    prototype.heightmap = def.script->generateHeightmap(
        {floordiv(chunkX * CHUNK_W, bpd), floordiv(chunkZ * CHUNK_D, bpd)},
        {floordiv(CHUNK_W, bpd)+1, floordiv(CHUNK_D, bpd)+1},
        bpd,
        prototype.heightmapInputs
    );
    prototype.heightmap->clamp();
    prototype.heightmap->resize(
        CHUNK_W + bpd, CHUNK_D + bpd, def.heightsInterpolation
    );
    prototype.heightmap->crop(0, 0, CHUNK_W, CHUNK_D);
    prototype.level = ChunkPrototypeLevel::HEIGHTMAP;
}

void WorldGenerator::update(int centerX, int centerY, int loadDistance) {
    surroundMap.setCenter(centerX, centerY);
    surroundMap.resize(loadDistance);
    surroundMap.setCenter(centerX, centerY);
}

void WorldGenerator::generatePlants(
    float* heights, voxel* voxels, int chunkX, int chunkZ, const Biome** biomes
) {
    const auto& indices = content.getIndices()->blocks;
    util::PseudoRandom plantsRand;
    plantsRand.setSeed(chunkX, chunkZ);

    for (uint z = 0; z < CHUNK_D; z++) {
        for (uint x = 0; x < CHUNK_W; x++) {
            const Biome* biome = biomes[z * CHUNK_W + x];

            int height = heights[z * CHUNK_W + x] * CHUNK_H;
            height = std::min(std::max(0, height), CHUNK_H-1);
            
            if (height+1 > def.seaLevel && height+1 < CHUNK_H) {
                float rand = plantsRand.randFloat();
                blockid_t plant = biome->plants.choose(rand);
                if (plant) {
                    auto& voxel = voxels[vox_index(x, height+1, z)];
                    if (voxel.id) {
                        continue;
                    }
                    auto& groundVoxel = voxels[vox_index(x, height, z)];
                    if (indices.get(groundVoxel.id)->rt.solid) {
                        const auto& def = indices.require(plant);
                        voxel = {plant, {}};
                        if (def.rotatable && def.rotations.variantsCount) {
                            voxel.state.rotation =
                                plantsRand.rand() % def.rotations.variantsCount;
                        }
                    }
                }
            }
        }
    }
}

void WorldGenerator::generateLand(
    float* values, voxel* voxels, const Biome** biomes
) {
    uint seaLevel = def.seaLevel;
    for (uint z = 0; z < CHUNK_D; z++) {
        for (uint x = 0; x < CHUNK_W; x++) {
            const Biome* biome = biomes[z * CHUNK_W + x];

            int height = values[z * CHUNK_W + x] * CHUNK_H;
            height = std::max(0, height);

            const auto& groundLayers = biome->groundLayers;
            const auto& seaLayers = biome->seaLayers;

            generate_pole(seaLayers, seaLevel, height, seaLevel, voxels, x, z);
            generate_pole(groundLayers, height, 0, seaLevel, voxels, x, z);
        }
    }
}

#include "util/timeutil.hpp"

void WorldGenerator::generate(voxel* voxels, int chunkX, int chunkZ) {
    timeutil::ScopeLogTimer log(555);
    surroundMap.completeAt(chunkX, chunkZ);

    const auto& prototype = context.require(chunkX, chunkZ);
    const auto values = prototype.heightmap->getValues();

    std::memset(voxels, 0, sizeof(voxel) * CHUNK_VOL);

    const auto& biomes = prototype.biomes.get();

    generateLand(values, voxels, biomes);
    generatePlacements(voxels, chunkX, chunkZ);
    generatePlants(values, voxels, chunkX, chunkZ, biomes);

    [[maybe_unused]] const auto& indices = content.getIndices()->blocks;
    for (uint i = 0; i < CHUNK_VOL; i++) {
        blockid_t& id = voxels[i].id;
        if (id == BLOCK_STRUCT_AIR) {
            id = BLOCK_AIR;
        }
#ifndef NDEBUG
        if (indices.get(id) == nullptr) {
            abort();
        }
#endif
    }
}

void WorldGenerator::generatePlacements(
    voxel* voxels, int chunkX, int chunkZ
) {
    auto placements = collectPlacements(chunkX, chunkZ);
    std::stable_sort(
        placements.begin(),
        placements.end(), 
        [](const auto& a, const auto& b) {
            return a.priority < b.priority;
        }
    );
    for (const auto& placement : placements) {
        if (auto structure = std::get_if<StructurePlacement>(&placement.placement)) {
            generateStructure(*structure, voxels);
        } else if (auto line = std::get_if<LinePlacement>(&placement.placement)) {
            generateLine(*line, voxels, chunkX, chunkZ);
        } else if (auto block = std::get_if<BlockPlacement>(&placement.placement)) {
            generateBlock(*block, voxels);
        }
    }
}

void WorldGenerator::generateStructure(
    const StructurePlacement& placement, voxel* voxels
) {
    if (placement.structure < 0 || placement.structure >= def.structures.size()) {
        logger.error() << "invalid structure index " << placement.structure;
        return;
    }
    auto& generatingStructure = def.structures[placement.structure];
    auto& structure = *generatingStructure->fragments[placement.rotation];
    auto& structVoxels = structure.getRuntimeVoxels();
    const auto& offset = placement.position;
    const auto& size = structure.getSize();

    for (int y = 0; y < size.y; y++) {
        int sy = y + offset.y;
        if (sy < 0 || sy >= CHUNK_H) {
            continue;
        }
        for (int z = 0; z < size.z; z++) {
            int sz = z + offset.z;
            if (sz < 0 || sz >= CHUNK_D) {
                continue;
            }
            for (int x = 0; x < size.x; x++) {
                int sx = x + offset.x;
                if (sx < 0 || sx >= CHUNK_W) {
                    continue;
                }
                const auto& structVoxel = 
                    structVoxels[vox_index(x, y, z, size.x, size.z)];
                if (structVoxel.id) {
                    voxels[vox_index(sx, sy, sz)] = structVoxel;
                }
            }
        }
    }
}

void WorldGenerator::generateLine(
    const LinePlacement& line, voxel* voxels, int chunkX, int chunkZ
) {
    const auto& indices = content.getIndices()->blocks;

    int cgx = chunkX * CHUNK_W;
    int cgz = chunkZ * CHUNK_D;

    int const radius = line.radius;

    auto a = line.a;
    auto b = line.b;

    int minX = std::max(0, std::min(a.x-radius-cgx, b.x-radius-cgx));
    int maxX = std::min(CHUNK_W, std::max(a.x+radius-cgx, b.x+radius-cgx) + 1);

    int minZ = std::max(0, std::min(a.z-radius-cgz, b.z-radius-cgz));
    int maxZ = std::min(CHUNK_D, std::max(a.z+radius-cgz, b.z+radius-cgz) + 1);

    int minY = std::max(0, std::min(a.y-radius, b.y-radius));
    int maxY = std::min(CHUNK_H, std::max(a.y+radius, b.y+radius) + 1);

    for (int y = minY; y < maxY; y++) {
        for (int z = minZ; z < maxZ; z++) {
            for (int x = minX; x < maxX; x++) {
                int gx = x + cgx;
                int gz = z + cgz;
                glm::ivec3 point {gx, y, gz};
                glm::ivec3 closest = util::closest_point_on_segment(
                    a, b, point
                );
                if (y <= 0 || util::distance2(closest, point) > radius * radius) {
                    continue;
                }
                auto& voxel = voxels[vox_index(x, y, z)];
                if (line.block != BLOCK_AIR) {
                    voxel = {line.block, {}};
                    continue;
                }
                if (!indices.require(voxel.id).replaceable) {
                    voxel = {line.block, {}};
                }
                auto& below = voxels[vox_index(x, y-1, z)];
                glm::ivec3 closest2 = util::closest_point_on_segment(
                    a, b, {gx, y-1, gz}
                );
                if (util::distance2(closest2, {gx, y - 1, gz}) >
                    radius * radius) {
                    const auto& def = indices.require(below.id);
                    if (def.rt.surfaceReplacement != below.id) {
                        below = {def.rt.surfaceReplacement, {}};
                    }
                }
            }
        }
    }
}

void WorldGenerator::generateBlock(
    const BlockPlacement& placement, voxel* voxels
) {
    const auto& indices = content.getIndices()->blocks;
    const auto& def = indices.require(placement.block);

    glm::ivec3 origin = placement.position; // relative; may be outside
    int rotIndex = 0;
    if (def.rotatable && def.rotations.variantsCount) {
        rotIndex = placement.rotation % def.rotations.variantsCount;
    }

    // write origin only for owner chunk (mirror==false) and if inside bounds
    if (!placement.mirror &&
        origin.x >= 0 && origin.x < CHUNK_W &&
        origin.y >= 0 && origin.y < CHUNK_H &&
        origin.z >= 0 && origin.z < CHUNK_D) {
        auto& vox = voxels[vox_index(origin.x, origin.y, origin.z)];
        vox.id = placement.block;
        vox.state = {};
        vox.state.rotation = rotIndex;
    }

    // expand extended blocks
    if (def.rt.extended) {
        const auto& rot = def.rotations.variants[rotIndex];
        const auto size = def.size;
        for (int sy = 0; sy < size.y; sy++) {
            for (int sz = 0; sz < size.z; sz++) {
                for (int sx = 0; sx < size.x; sx++) {
                    if ((sx | sy | sz) == 0) continue;
                    glm::ivec3 pos = origin;
                    pos += rot.axes[0] * sx;
                    pos += rot.axes[1] * sy;
                    pos += rot.axes[2] * sz;
                    if (pos.x < 0 || pos.x >= CHUNK_W ||
                        pos.y < 0 || pos.y >= CHUNK_H ||
                        pos.z < 0 || pos.z >= CHUNK_D) {
                        continue;
                    }
                    struct voxel seg;
                    seg.id = placement.block;
                    seg.state = {};
                    seg.state.rotation = rotIndex;
                    seg.state.segment = ((sx > 0) | ((sy > 0) << 1) | ((sz > 0) << 2));
                    voxels[vox_index(pos.x, pos.y, pos.z)] = seg;
                }
            }
        }
    }
}

WorldGenDebugInfo WorldGenerator::createDebugInfo() const {
    const auto& area = surroundMap.getArea();
    const auto& levels = area.getBuffer();
    auto values = std::make_unique<ubyte[]>(area.getWidth()*area.getHeight());

    for (uint i = 0; i < levels.size(); i++) {
        values[i] = levels[i];
    }

    return WorldGenDebugInfo {
        area.getOffsetX(),
        area.getOffsetY(),
        static_cast<uint>(area.getWidth()),
        static_cast<uint>(area.getHeight()),
        std::move(values)
    };
}

uint64_t WorldGenerator::getSeed() const {
    return context.seed;
}
