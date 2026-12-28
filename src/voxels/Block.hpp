#pragma once

#include <glm/glm.hpp>
#include <memory>
#include <string>
#include <vector>
#include <array>
#include <set>
#include <variant>

#include "data/dv.hpp"
#include "maths/UVRegion.hpp"
#include "maths/aabb.hpp"
#include "typedefs.hpp"
#include "voxel.hpp"
#include "util/EnumMetadata.hpp"
#include "util/stack_vector.hpp"
#include "interfaces/Serializable.hpp"

struct ParticlesPreset;

namespace data {
    class StructLayout;
}

inline std::string BLOCK_ITEM_SUFFIX = ".item";

inline constexpr uint FACE_MX = 0;
inline constexpr uint FACE_PX = 1;
inline constexpr uint FACE_MY = 2;
inline constexpr uint FACE_PY = 3;
inline constexpr uint FACE_MZ = 4;
inline constexpr uint FACE_PZ = 5;

/// @brief Grid size used for physics solver collision checking with
/// complex hitboxes
inline constexpr uint BLOCK_AABB_GRID = 16;

inline constexpr size_t MAX_USER_BLOCK_FIELDS_SIZE = 240;

inline constexpr int BLOCK_MAX_VARIANTS = 64;

struct BlockFuncsSet {
    bool init : 1;
    bool update : 1;
    bool onplaced : 1;
    bool canbeplaced : 1;
    bool onbreaking : 1;
    bool onbreak : 1;
    bool onbroken : 1;
    bool onreplaced : 1;
    bool oninteract : 1;
    bool randupdate : 1;
    bool onblocktick : 1;
    bool onblockstick : 1;
    bool onblockpresent : 1;
    bool onblockremoved : 1;
};

struct BlockFuncNamesCache {
    std::string update;
    std::string randomUpdate;
};

struct CoordSystem {
    std::array<glm::ivec3, 3> axes;
    /// @brief Grid 3d position fix offset (for negative vectors)
    glm::ivec3 fix;

    CoordSystem() = default;
    CoordSystem(glm::ivec3 axisX, glm::ivec3 axisY, glm::ivec3 axisZ);

    void transform(AABB& aabb) const;

    inline bool isVectorHasNegatives(glm::ivec3 vec) {
        return (vec.x < 0 || vec.y < 0 || vec.z < 0);
    }
};

struct BlockRotProfile {
    static const int MAX_COUNT = 8;
    std::string name;
    CoordSystem variants[MAX_COUNT];
    int variantsCount;

    /// @brief No rotation
    static const BlockRotProfile NONE;

    /// @brief Wood logs, pillars, pipes
    static const BlockRotProfile PIPE;

    /// @brief Doors, signs and other panes
    static const BlockRotProfile PANE;

    /// @brief Stairs, stairs and stairs
    static const BlockRotProfile STAIRS;

    /// @brief Ladders, wall signs, paintings
    static const BlockRotProfile LADDER;

    static inline std::string PIPE_NAME = "pipe";
    static inline std::string PANE_NAME = "pane";
    static inline std::string STAIRS_NAME = "stairs";
    static inline std::string LADDER_NAME = "ladder";
};

enum class BlockModelType {
    /// @brief invisible
    NONE,
    /// @brief default cube shape
    BLOCK,
    /// @brief X-shape (grass)
    XSPRITE,
    /// @brief box shape sized as block hitbox
    AABB,
    /// @brief custom model defined in json
    CUSTOM,
    /// @brief liquid
    LIQUID,
};

struct LiquidModelSettings {
    bool flowBasedUvDir = false;
    bool flowBasedUvScale = false;
};

struct BlockModel {
    BlockModelType type = BlockModelType::BLOCK;

    /// @brief Custom model name (generated or an asset)
    std::string name = "";

    std::variant<
        dv::value,
        LiquidModelSettings
    > modelSettings;
};

VC_ENUM_METADATA(BlockModelType)
    {"none", BlockModelType::NONE},
    {"block", BlockModelType::BLOCK},
    {"X", BlockModelType::XSPRITE},
    {"aabb", BlockModelType::AABB},
    {"custom", BlockModelType::CUSTOM},
    {"liquid", BlockModelType::LIQUID},
VC_ENUM_END

enum class CullingMode : uint8_t {
    DEFAULT,
    OPTIONAL,
    DISABLED,
};

VC_ENUM_METADATA(CullingMode)
    {"default", CullingMode::DEFAULT},
    {"optional", CullingMode::OPTIONAL},
    {"disabled", CullingMode::DISABLED},
VC_ENUM_END

/// @brief Grounding behaviour for extended blocks
enum class GroundingBehaviour : uint8_t {
    /// @brief at least one segment must be grounded
    PARTIAL,
    /// @brief all segments must be grounded
    COMPLETE,
    /// @brief origin segment must be grounded
    ORIGIN
};

VC_ENUM_METADATA(GroundingBehaviour)
    {"partial", GroundingBehaviour::PARTIAL},
    {"complete", GroundingBehaviour::COMPLETE},
    {"origin", GroundingBehaviour::ORIGIN},
VC_ENUM_END

/// @brief Common kit of block properties applied to groups of blocks
struct BlockMaterial : Serializable {
    std::string name;
    std::string stepsSound;
    std::string placeSound;
    std::string breakSound;
    std::string hitSound;
    float soundAbsorption = 0.5f;

    dv::value toTable() const; // for compatibility
    dv::value serialize() const override;
    void deserialize(const dv::value& src) override;
};

struct Variant {
    /// @brief Block model
    BlockModel model {};
    /// @brief Textures set applied to block sides
    std::array<std::string, 6> textureFaces;  // -x,x, -y,y, -z,z
    /// @brief Culling mode
    CullingMode culling = CullingMode::DEFAULT;
    /// @brief Influences visible block sides for transparent blocks
    uint8_t drawGroup = 0;
    /// @brief Set of block physical hitboxes
    std::vector<AABB> hitboxes {AABB()};
    /// @brief Block particles emitter preset
    std::shared_ptr<const ParticlesPreset> particles;
    /// @brief Block ambient noises
    std::string noise;
    /// @brief Block ambient noises play rate
    float noiseRate = 1.0f;

    /// @brief Light emission R, G, B, S (sky lights: sun, moon, radioactive
    /// clouds)
    uint8_t emission[4] {0, 0, 0, 0};

    /// @brief packs emission into an uint32_t for comparison
    uint32_t emissionPacked() const {
        return static_cast<uint32_t>(emission[0]) |
               static_cast<uint32_t>(emission[1]) << 8 |
               static_cast<uint32_t>(emission[2]) << 16 |
               static_cast<uint32_t>(emission[3]) << 24;
    }

    struct {
        /// @brief is the block completely opaque for render
        bool solid = true;
        /// @brief set of hitboxes sets with all coord-systems precalculated
        std::vector<AABB> hitboxes[BlockRotProfile::MAX_COUNT];
        /// @brief does the variant emit any light
        bool emissive = false;
    } rt;
};

struct Variants {
    uint8_t offset;
    uint8_t mask;
    /// First variant is copy of Block::defaults
    std::vector<Variant> variants;
};

/// @brief Block properties definition
class Block {
public:
    /// @brief Block string id (with prefix included)
    std::string const name;

    std::string caption;

    Variant defaults {};

    dv::value properties = nullptr;

    /// @brief id of used BlockMaterial, may specify non-existing material
    std::string material;

    glm::i8vec3 size {1, 1, 1};

    /// @brief Does the block passing lights into itself
    bool lightPassing = false;

    /// @brief Does the block passing top-down sky lights into itself
    bool skyLightPassing = false;

    /// @brief Does block model have shading
    bool shadeless = false;

    /// @brief Does block model have vertex-based AO effect
    bool ambientOcclusion = true;

    /// @brief Is the block a physical obstacle
    bool obstacle = true;

    /// @brief Physical density (non-obstacle blocks)
    float density = 0.0f;

    /// @brief Can the block be selected
    bool selectable = true;

    /// @brief Can the block be replaced with other.
    /// Examples of replaceable blocks: air, flower, water
    bool replaceable = false;

    /// @brief Can player destroy the block
    bool breakable = true;

    /// @brief Can the block be oriented different ways
    bool rotatable = false;

    /// @brief Keep custom model textures aligned to world axes
    /// when the block is rotated
    bool uvLock = false;

    /// @brief Can the block exist without physical support be a solid block
    /// below
    bool grounded = false;

    /// @brief Makes block abstract
    bool abstract = false;

    /// @brief Turns off block item generation
    bool hidden = false;

    /// @brief Block has semi-transparent texture
    bool translucent = false;

    /// @brief Explicitly overriding 'solid' property if true assigned
    bool explictlySolid = false;

    /// @brief Grounding behaviour
    GroundingBehaviour groundingBehaviour = GroundingBehaviour::PARTIAL;

    /// @brief Set of available block rotations (coord-systems)
    BlockRotProfile rotations = BlockRotProfile::NONE;

    /// @brief Item will be picked on MMB click on the block
    std::string pickingItem;

    /// @brief Block script name in blocks/ without extension
    std::string scriptName = name.substr(name.find(':') + 1);

    std::string scriptFile;

    /// @brief Block will be used instead of this if generated on surface
    std::string surfaceReplacement = name;

    /// @brief Texture will be shown on screen if camera is inside of the block
    std::string overlayTexture;

    /// @brief Default block layout will be used by hud.open_block(...)
    std::string uiLayout = name;

    /// @brief Block inventory size. 0 - no inventory
    uint inventorySize = 0;

    // @brief Block tick interval (1 - 20tps, 2 - 10tps)
    uint tickInterval = 1;

    std::unique_ptr<data::StructLayout> dataStruct;

    std::unique_ptr<Variants> variants;

    std::vector<std::string> tags;

    /// @brief Runtime indices (content indexing results)
    struct {
        /// @brief block runtime integer id
        blockid_t id;

        /// @brief is the block completely opaque for raycast
        bool solid = true;

        /// @brief does the block emit any lights
        bool emissive = false;

        // @brief block size is greater than 1x1x1
        bool extended = false;

        /// @brief set of block callbacks flags
        BlockFuncsSet funcsset {};

        /// @brief picking item integer id
        itemid_t pickingItem = 0;

        blockid_t surfaceReplacement = 0;

        std::set<int> tags;

        BlockFuncNamesCache eventNames;
    } rt {};

    Block(const std::string& name);
    Block(std::string name, const std::string& texture);
    Block(const Block&) = delete;
    ~Block();

    void cloneTo(Block& dst);

    uint8_t getVariantIndex(uint8_t userbits) const {
        if (variants == nullptr)
            return 0;
        return (userbits >> variants->offset) & variants->mask;
    }

    const Variant& getVariantByBits(uint8_t userbits) const {
        if (userbits == 0 || variants == nullptr)
            return defaults;
        return variants->variants[
            (userbits >> variants->offset) & variants->mask
        ];
    }

    const Variant& getVariant(uint8_t index) const {
        if (index == 0)
            return defaults;
        return variants->variants[index];
    }

    const BlockModel& getModel(uint8_t bits) const {
        return getVariantByBits(bits).model;
    }

    /// @brief Get precalculated hitboxes of the variant and rotation
    /// by the block state
    const std::vector<AABB>& getHitboxes(blockstate state) const {
        return getVariantByBits(state.userbits)
            .rt.hitboxes[rotatable ? state.rotation : 0];
    }

    static bool isReservedBlockField(std::string_view view);
};

inline glm::ivec3 get_ground_direction(const Block& def, int rotation) {
    return -def.rotations.variants[rotation].axes[1];
}
