#pragma once

#include "typedefs.hpp"
#include "voxels/voxel.hpp"
#include "voxels/Block.hpp"
#include "voxels/Chunk.hpp"
#include "voxels/VoxelsVolume.hpp"
#include "maths/util.hpp"
#include "maths/aabb.hpp"
#include "commons.hpp"
#include "settings.hpp"

#include <memory>
#include <glm/glm.hpp>

template<typename VertexStructure> class Mesh;
class Content;
class Block;
class Chunk;
class Chunks;
class ContentGfxCache;
struct UVRegion;

class BlocksRenderer final {
public:
    static constexpr float DEFAULT_DIRECTIONAL_LIGHT_FACTOR = 0.3f;

    BlocksRenderer(
        size_t capacity,
        const Block* const* blockDefs,
        const ContentGfxCache& cache,
        const EngineSettings& settings
    );
    ~BlocksRenderer();

    void build(const Chunk* chunk, const VoxelsRenderVolume& volume);
    ChunkMesh render(
        const Chunk* chunk, const VoxelsRenderVolume& volume
    );
    ChunkMeshData createMesh();

    size_t getMemoryConsumption() const;

    bool isCancelled() const {
        return cancelled;
    }
private:
    static const glm::vec3 SUN_VECTOR;
    std::unique_ptr<ChunkVertex[]> vertexBuffer;
    std::unique_ptr<uint32_t[]> indexBuffer;
    std::unique_ptr<uint32_t[]> denseIndexBuffer;
    size_t vertexCount;
    size_t vertexOffset;
    size_t indexCount;
    size_t denseIndexCount;
    size_t capacity;
    bool overflow = false;
    bool cancelled = false;
    bool densePass = false;
    bool denseRender = false;
    float directionalLightFactor = 0.0f;

    AABB meshAABB {};
    const Chunk* chunk = nullptr;
    const VoxelsRenderVolume* voxelsBuffer = nullptr;

    const Block* const* blockDefsCache;
    const ContentGfxCache& cache;
    const EngineSettings& settings;
    
    util::PseudoRandom randomizer;

    SortingMeshData sortingMesh;

    void vertex(
        const glm::vec3& coord,
        float u,
        float v,
        const glm::vec4& light,
        const glm::vec3& normal,
        float emission
    );
    void index(uint32_t a, uint32_t b, uint32_t c, uint32_t d, uint32_t e, uint32_t f);

    void vertexAO(
        const glm::vec3& coord, float u, float v, 
        const glm::vec4& brightness,
        const glm::vec3& axisX,
        const glm::vec3& axisY,
        const glm::vec3& axisZ
    );
    void face(
        const glm::vec3& coord, 
        float w, float h, float d,
        const glm::vec3& axisX,
        const glm::vec3& axisY,
        const glm::vec3& axisZ,
        const UVRegion& region,
        const glm::vec4(&lights)[4],
        const glm::vec4& tint
    );
    void face(
        const glm::vec3& coord,
        const glm::vec3& X,
        const glm::vec3& Y,
        const glm::vec3& Z,
        const UVRegion& region,
        glm::vec4 tint,
        bool lights
    );
    void faceAO(
        const glm::vec3& coord,
        const glm::vec3& axisX,
        const glm::vec3& axisY,
        const glm::vec3& axisZ,
        const UVRegion& region,
        bool lights
    );
    void blockCube(
        const glm::ivec3& coord,
        const UVRegion(&faces)[6], 
        const Block& block, 
        blockstate states, 
        bool lights,
        bool ao
    );
    void blockAABB(
        const glm::ivec3& coord,
        const UVRegion(&faces)[6], 
        const Block* block, 
        blockstate states,
        bool lights,
        bool ambientOcclusion
    );
    void blockXSprite(
        int x, int y, int z, 
        const glm::vec3& size, 
        const UVRegion& face1, 
        const UVRegion& face2, 
        float spread
    );
    void blockCustomModel(
        const glm::ivec3& icoord,
        const Block& block,
        blockstate states,
        bool lights,
        bool ao
    );
    void blockLiquid(
        const glm::ivec3& coord,
        const UVRegion(&faces)[6],
        const Block& block,
        blockstate states,
        bool lights,
        bool ao
    );
    void liquidFace(
        const glm::ivec3& coord,
        const glm::ivec3& X,
        const glm::ivec3& Y,
        const glm::ivec3& Z,
        const float (&heights)[4],
        const UVRegion& region,
        bool lights,
        bool ao,
        const LiquidModelSettings& settings
    );
    const voxel* pickLocal(const glm::ivec3& pos) const;
    bool isSameLiquid(const glm::ivec3& pos, const Block& def) const;

    // Does block allow to see other blocks sides (is it transparent)
    bool isOpen(const glm::ivec3& pos, const Block& def, const Variant& variant) const {
        if (pos.y >= CHUNK_H) {
            return true;
        }
        const auto& vox = voxelsBuffer->pickBlock(
            chunk->x * CHUNK_W + pos.x, pos.y, chunk->z * CHUNK_D + pos.z
        );
        if (vox.id == BLOCK_VOID) {
            return false;
        }
        if (def.rt.id == vox.id && def.rt.solid && variant.culling == CullingMode::DEFAULT) {
            return false;
        }
        const auto& block = *blockDefsCache[vox.id];
        const auto& blockVariant = block.getVariantByBits(vox.state.userbits);
        uint8_t otherDrawGroup = blockVariant.drawGroup;
        if ((otherDrawGroup && (otherDrawGroup != variant.drawGroup)) || !blockVariant.rt.solid) {
            return true;
        }
        if (densePass) {
            return variant.culling == CullingMode::OPTIONAL;
        } else if (variant.culling == CullingMode::OPTIONAL) {
            return false;
        }
        if (variant.culling == CullingMode::DISABLED && vox.id == def.rt.id) {
            return true;
        }
        return !vox.id;
    }

    glm::vec4 pickLight(int x, int y, int z) const;
    glm::vec4 pickLight(const glm::ivec3& coord) const;
    glm::vec4 pickSoftLight(
        const glm::ivec3& coord, const glm::ivec3& right, const glm::ivec3& up
    ) const;
    glm::vec4 pickSoftLight(
        float x, float y, float z, const glm::ivec3& right, const glm::ivec3& up
    ) const;

    void render(const voxel* voxels, int totalBegin, int totalEnd);
    SortingMeshData renderTranslucent(const voxel* voxels, int totalBegin, int totalEnd);
};
