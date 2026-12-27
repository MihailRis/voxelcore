#pragma once

#include <memory>
#include <stdint.h>
#include <unordered_map>
#include <vector>

#define GLM_ENABLE_EXPERIMENTAL
#include <glm/gtx/hash.hpp>

#include "typedefs.hpp"
#include "StructurePlacement.hpp"

class Content;
class Heightmap;
struct Biome;
struct GeneratorDef;

enum class ChunkPrototypeLevel {
    VOID=0, WIDE_STRUCTS, BIOMES, HEIGHTMAP, STRUCTURES
};

struct ChunkPrototype {
    ChunkPrototypeLevel level = ChunkPrototypeLevel::VOID;

    /// @brief number of world generators holding the prototype
    uint holders = 0;

    /// @brief chunk biomes matrix
    std::unique_ptr<const Biome*[]> biomes;

    /// @brief chunk heightmap
    std::shared_ptr<Heightmap> heightmap;

    /// @brief wide structures originating from the chunk
    std::vector<Placement> widePlacements;

    /// @brief structures originating from the chunk
    std::vector<Placement> placements;

    /// @brief biome parameters maps saved until heightmaps generation
    std::vector<std::shared_ptr<Heightmap>> heightmapInputs {};
};

/// @brief World generation state shared between world generators
class WorldGenContext {
    std::unordered_map<glm::ivec2, std::unique_ptr<ChunkPrototype>> prototypes;
public:
    const GeneratorDef& def;
    const Content& content;
    const uint64_t seed;

    /// @brief Initializes generator script and structures
    WorldGenContext(
        const GeneratorDef& def, const Content& content, uint64_t seed
    );
    WorldGenContext(const WorldGenContext&) = delete;
    ~WorldGenContext();

    /// @brief Hold chunk prototype, creating it if it does not exist
    void acquire(int x, int z);

    /// @brief Release chunk prototype, destroying it if there are no holders
    void release(int x, int z);

    /// @return nullptr if prototype does not exist
    const ChunkPrototype* find(int x, int z) const;

    /// @throws std::runtime_error - prototype does not exist
    ChunkPrototype& require(int x, int z);
};
