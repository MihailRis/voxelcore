#include "WorldGenContext.hpp"

#include <stdexcept>

#include "content/Content.hpp"
#include "debug/Logger.hpp"
#include "GeneratorDef.hpp"
#include "VoxelFragment.hpp"

static debug::Logger logger("world-generator");

WorldGenContext::WorldGenContext(
    const GeneratorDef& def, const Content& content, uint64_t seed
)
    : def(def), content(content), seed(seed) {
    def.script->initialize(seed);

    for (const auto& structure : def.structures) {
        // pre-calculate rotated structure variants
        auto& fragments = structure->fragments;
        fragments[0]->prepare(content);
        for (int i = 1; i < 4; i++) {
            fragments[i] = fragments[i - 1]->rotated(content);
        }
    }
}

WorldGenContext::~WorldGenContext() = default;

void WorldGenContext::acquire(int x, int z) {
    auto& prototype = prototypes[{x, z}];
    if (prototype == nullptr) {
        prototype = std::make_unique<ChunkPrototype>();
    }
    prototype->holders++;
}

void WorldGenContext::release(int x, int z) {
    const auto& found = prototypes.find({x, z});
    if (found == prototypes.end()) {
        logger.warning() << "unable to release non-existing chunk prototype";
        return;
    }
    if (--found->second->holders == 0) {
        prototypes.erase(found);
    }
}

const ChunkPrototype* WorldGenContext::find(int x, int z) const {
    const auto& found = prototypes.find({x, z});
    return found == prototypes.end() ? nullptr : found->second.get();
}

ChunkPrototype& WorldGenContext::require(int x, int z) {
    const auto& found = prototypes.find({x, z});
    if (found == prototypes.end()) {
        throw std::runtime_error("prototype not found");
    }
    return *found->second;
}
