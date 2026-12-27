#pragma once

#include <array>
#include <string>
#include <memory>
#include <vector>

#include "constants.hpp"
#include "typedefs.hpp"
#include "voxels/voxel.hpp"
#include "SurroundMap.hpp"
#include "StructurePlacement.hpp"
#include "WorldGenContext.hpp"

class Content;
struct GeneratorDef;
struct Biome;
class VoxelFragment;

struct WorldGenDebugInfo {
    int areaOffsetX;
    int areaOffsetY;
    uint areaWidth;
    uint areaHeight;
    std::unique_ptr<ubyte[]> areaLevels;
};

/// @brief High-level world generation controller
class WorldGenerator {
    WorldGenContext& context;
    const GeneratorDef& def;
    const Content& content;
    /// @brief Chunk prototypes loading surround map
    SurroundMap surroundMap;

    void generateStructuresWide(ChunkPrototype& prototype, int x, int z);

    void generateStructures(ChunkPrototype& prototype, int x, int z);

    void generateBiomes(ChunkPrototype& prototype, int x, int z);

    void generateHeightmap(ChunkPrototype& prototype, int x, int z);

    void filterInvalid(std::vector<Placement>& placements) const;
    std::vector<Placement> collectPlacements(int chunkX, int chunkZ) const;

    void collectPlacement(
        std::vector<Placement>& dst,
        const Placement& placement,
        const glm::ivec2& source,
        const glm::ivec2& chunk
    ) const;

    void generatePlacements(voxel* voxels, int x, int z);
    void generateLine(
        const LinePlacement& placement,
        voxel* voxels, 
        int x, int z
    );
    void generateBlock(const BlockPlacement& placement, voxel* voxels);
    void generateStructure(const StructurePlacement& placement, voxel* voxels);
    void generatePlants(
        float* values,
        voxel* voxels,
        int x,
        int z,
        const Biome** biomes
    );
    void generateLand(
        float* values,
        voxel* voxels,
        const Biome** biomes
    );
public:
    WorldGenerator(WorldGenContext& context);
    WorldGenerator(const WorldGenerator&) = delete;
    ~WorldGenerator();

    void update(int centerX, int centerY, int loadDistance);

    /// @brief Generate complete chunk voxels
    /// @param voxels destinatiopn chunk voxels buffer
    /// @param x chunk position X divided by CHUNK_W
    /// @param z chunk position Y divided by CHUNK_D
    void generate(voxel* voxels, int x, int z);

    WorldGenDebugInfo createDebugInfo() const;

    uint64_t getSeed() const;
};
