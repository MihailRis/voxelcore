#include "Decorator.hpp"

#include "assets/assets_util.hpp"
#include "assets/Assets.hpp"
#include "audio/audio.hpp"
#include "content/Content.hpp"
#include "debug/Logger.hpp"
#include "engine/Engine.hpp"
#include "engine/EnginePaths.hpp"
#include "io/io.hpp"
#include "logic/LevelController.hpp"
#include "maths/util.hpp"
#include "objects/Entities.hpp"
#include "objects/Entity.hpp"
#include "objects/Player.hpp"
#include "objects/Players.hpp"
#include "ParticlesRenderer.hpp"
#include "settings.hpp"
#include "TextNote.hpp"
#include "TextsRenderer.hpp"
#include "util/stringutil.hpp"
#include "voxels/Block.hpp"
#include "voxels/Chunk.hpp"
#include "voxels/Chunks.hpp"
#include "voxels/blocks_agent.hpp"
#include "window/Camera.hpp"
#include "world/Level.hpp"
#include "world/Weather.hpp"
#include "WorldRenderer.hpp"

namespace fs = std::filesystem;

static debug::Logger logger("decorator");

/// @brief Not greater than 64 for this BIG_PRIME value
inline constexpr int UPDATE_AREA_DIAMETER = 32;
/// @brief Number of blocks in the volume
inline constexpr int UPDATE_BLOCKS =
    UPDATE_AREA_DIAMETER * UPDATE_AREA_DIAMETER * UPDATE_AREA_DIAMETER;
/// @brief Number of update iterations
inline constexpr int ITERATIONS = 512;
/// @brief Big prime number used for pseudo-random 3d array iteration
inline constexpr int BIG_PRIME = 666667;
/// @brief Max simultaneously playing block noises
inline constexpr int BLOCK_SPEAKERS_LIMIT = 32;

Decorator::Decorator(
    Engine& engine,
    LevelController& controller,
    WorldRenderer& renderer,
    const Assets& assets,
    Player& player
)
    : level(*controller.getLevel()),
      assets(assets),
      settings(engine.getSettings()),
      player(player),
      renderer(renderer) {
    controller.getBlocksController()->listenBlockInteraction(
    [this](auto player, const auto& pos, const auto& def, BlockInteraction type) {
        if (type == BlockInteraction::placing) {
            placedBlocks.push_back(pos);
        }
    });
    playerNamePreset.deserialize(engine.getResPaths().readCombinedObject(
        "presets/text3d/player_name.toml"
    ));
    for (const auto& [id, player] : *level.players) {
        if (id == this->player.getId() || player->isSuspended()) {
            continue;
        }
        playerTexts[id] = renderer.texts->add(std::make_unique<TextNote>(
            player->getName(), playerNamePreset, player->getPosition()
        ));
    }
}

void Decorator::addParticles(
    const ParticlesPreset& preset, const glm::ivec3& pos
) {
    const auto& found = blockEmitters.find(pos);
    if (found != blockEmitters.end()) {
        return;
    }
    auto treg = util::get_texture_region(assets, preset.texture, "");
    auto id = renderer.particles->add(std::make_unique<Emitter>(
        level,
        glm::vec3{pos.x + 0.5, pos.y + 0.5, pos.z + 0.5},
        preset,
        treg.texture,
        treg.region,
        -1
    ));
    blockEmitters[pos] = BlockEmitter {id, &preset};
}

void Decorator::updateEmitter(const glm::ivec3& pos) {
    const auto& chunks = *player.chunks;
    const auto& indices = *level.content.getIndices();
    if (auto vox = chunks.get(pos)) {
        const auto& def = indices.blocks.require(vox->id);
        const auto& variant = def.getVariantByBits(vox->state.userbits);
        if (variant.particles) {
            addParticles(*variant.particles, pos);
        }
    }
}

void Decorator::updateAcoustics(const Camera& camera) {
    if (!settings.audio.acousticEffects.get()) {
        return;
    }
    audio::Acoustics acoustics {};
    util::PseudoRandom random(34621U);

    auto& chunks = *player.chunks;
    const auto& start = camera.position;
    float length = 40.0f;

    auto& blocks = level.content.getIndices()->blocks;

    int rays = 100;
    int hit = 0;
    float averageDistance = 0.0f;
    float averageAbsorption = 0.0f;
    float speedOfSound = 300.0f;
    float minDistance = length;
    for (int i = 0; i < rays; i++) {
        float u1 = random.randFloat();
        float u2 = random.randFloat();
        float z = 2.0f * u1 - 1.0f;
        float phi = 2.0f * glm::pi<float>() * u2;
        float r = std::sqrt(1.0f - z * z);

        glm::vec3 dir = { r * std::cos(phi), r * std::sin(phi), z };

        dir = glm::normalize(dir);
        glm::vec3 end;
        glm::ivec3 norm;
        glm::ivec3 iend;
        blocks_agent::RaycastSettings raycast {};
        auto vox = chunks.rayCast(start, dir, length, end, norm, iend, raycast);
        if (vox == nullptr) {
            continue;
        }
        auto distance = glm::distance(start, end);
        if (distance >= length * 0.98f) {
            continue;
        }
        if (distance < minDistance) {
            minDistance = distance;
        }
        auto def = blocks.get(vox->id);
        if (def == nullptr) {
            continue;
        }
        auto material = level.content.findBlockMaterial(def->material);
        if (material == nullptr) {
            return;
        }
        hit++;
        averageDistance += distance;
        averageAbsorption += material->soundAbsorption;
    }
    if (hit > 0) {
        averageDistance /= hit;
        averageAbsorption /= hit;
    }

    float decayTime = 20.0f * (averageDistance / length);
    float escapeRatio = static_cast<float>(rays - hit) / static_cast<float>(rays);

    acoustics.reverbGain = glm::pow(hit / static_cast<float>(rays), 3.0f);
    acoustics.reverbReflectionsDelay = minDistance / speedOfSound;
    acoustics.reverbLateReflectionsDelay = averageDistance / speedOfSound;
    acoustics.reverbDecayTime = decayTime;
    acoustics.reverbRoomRolloff = 0.1f + escapeRatio * 1.5f;
    acoustics.reverbAbsorption = averageAbsorption;

    audio::set_acoustics(std::move(acoustics));
}

void Decorator::cleanNoises() {
    const auto& chunks = *player.chunks;
    const auto& indices = *level.content.getIndices();
    for (auto it = blocksSpeakers.begin(); it != blocksSpeakers.end();) {
        auto speaker = audio::get_speaker(it->second);
        auto vox = chunks.get(it->first);
        if (speaker == nullptr || vox == nullptr || speaker->isStopped()) {
            it = blocksSpeakers.erase(it);
            continue;
        }
        const auto& def = indices.blocks.require(vox->id);
        const auto& variant =
            def.getVariant(def.getVariantIndex(vox->state.userbits));
        if (variant.noise.empty()) {
            it = blocksSpeakers.erase(it);
            continue;
        }
        ++it;
    }
}

void Decorator::updateRandom(
    const glm::ivec3& areaCenter,
    const WeatherPreset& weather
) {
    util::PseudoRandom random(rand());

    const auto& chunks = *player.chunks;
    const auto& indices = *level.content.getIndices();
    const auto& rainSplash = weather.fall.splash;

    auto pos = areaCenter + glm::ivec3(
        random.rand32() % 12,
        random.rand32() % 12,
        random.rand32() % 12
    );
    auto vox = chunks.get(pos);
    auto chunk = chunks.getChunkByVoxel(pos);
    if (vox == nullptr || chunk == nullptr) {
        return;
    }

    const auto& def = indices.blocks.require(vox->id);
    auto dst2 = util::distance2(pos, areaCenter);
    if (dst2 >= 256) {
        return;
    }

    const auto& variant =
        def.getVariant(def.getVariantIndex(vox->state.userbits));
    if (!variant.noise.empty() && blocksSpeakers.size() < BLOCK_SPEAKERS_LIMIT && blocksSpeakers.find(pos) == blocksSpeakers.end() && rand() % (ITERATIONS / 2) == 0 && rand() / static_cast<float>(RAND_MAX) < variant.noiseRate) {
        auto sound = assets.get<audio::Sound>(variant.noise);
        blocksSpeakers[pos] = audio::play(
            sound,
            glm::vec3(pos) + 0.5f,
            false,
            0.05f,
            1.0f + rand() / static_cast<float>(RAND_MAX) * 0.2f - 0.1f,
            false,
            audio::PRIORITY_LOW,
            audio::get_channel_index("ambient")
        );
    }
    cleanNoises();

    if ((!def.obstacle && def.density) <= 0.0f || weather.fall.noise.empty()) {
        return;
    }
    for (int y = pos.y + 1; y < chunk->top; y++) {
        const auto& sdef = indices.blocks.require(chunks.get(pos.x, y, pos.z)->id);
        if (sdef.obstacle || sdef.density > 0.0f) {
            return;
        }
    }
    float intensity = weather.intensity * weather.fall.maxIntensity;
    if (rainSplash.has_value() && dst2 < 128 &&
        random.randFloat() < glm::pow(intensity, 2.0f)) {
        auto treg = util::get_texture_region(
            assets, "particles:rain_splash_0", ""
        );
        renderer.particles->add(std::make_unique<Emitter>(
            level,
            glm::vec3 {
                pos.x + random.randFloat(),
                pos.y + 1.1,
                pos.z + random.randFloat()},
            *rainSplash,
            treg.texture,
            treg.region,
            2
        ));
    }
    if (random.rand() % 200 < 3 && pos.y < areaCenter.y + 1) {
        auto sound = assets.get<audio::Sound>(weather.fall.noise);
        audio::play(
            sound,
            pos,
            false,
            intensity * intensity,
            1.0f,
            false,
            audio::PRIORITY_LOW,
            audio::get_channel_index("ambient")
        );
    }
}

void Decorator::update(
    float delta,
    const glm::ivec3& areaStart,
    const glm::ivec3& areaCenter
) {
    int index = currentIndex;
    currentIndex = (currentIndex + BIG_PRIME) % UPDATE_BLOCKS;

    int lx = index % UPDATE_AREA_DIAMETER;
    int lz = (index / UPDATE_AREA_DIAMETER) % UPDATE_AREA_DIAMETER;
    int ly = (index / UPDATE_AREA_DIAMETER / UPDATE_AREA_DIAMETER);
    
    glm::ivec3 offset {lx, ly, lz};
    updateEmitter(areaStart + offset);
}

void Decorator::updateBlockEmitters(const Camera& camera) {
    const auto& chunks = *player.chunks;
    const auto& indices = *level.content.getIndices();
    auto iter = blockEmitters.begin();
    while (iter != blockEmitters.end()) {
        auto emitter = renderer.particles->getEmitter(iter->second.id);
        if (emitter == nullptr) {
            iter = blockEmitters.erase(iter);
            continue;
        }

        bool remove = false;
        if (auto vox = chunks.get(iter->first)) {
            const auto& def = indices.blocks.require(vox->id);
            const auto& variant = def.getVariantByBits(vox->state.userbits);
            if (variant.particles.get() != iter->second.preset) {
                remove = true;
            }
        } else {
            remove = true;
        }
        if (util::distance2(iter->first, glm::ivec3(camera.position)) >
            UPDATE_AREA_DIAMETER * UPDATE_AREA_DIAMETER) {
            remove = true;
        }
        if (remove) {
            emitter->stop();
            iter = blockEmitters.erase(iter);
            continue;
        }
        iter++;
    }
}

void Decorator::updateTextNotes() {
    for (const auto& [id, player] : *level.players) {
        if (id == this->player.getId() ||
            playerTexts.find(id) != playerTexts.end()) {
            continue;
        }
        playerTexts[id] = renderer.texts->add(std::make_unique<TextNote>(
            player->getName(), playerNamePreset, player->getPosition()
        ));
    }

    auto textsIter = playerTexts.begin();
    while (textsIter != playerTexts.end()) {
        auto note = renderer.texts->get(textsIter->second);
        auto player = level.players->get(textsIter->first);
        if (player == nullptr || player->isSuspended()) {
            renderer.texts->remove(textsIter->second);
            textsIter = playerTexts.erase(textsIter);
        } else {
            glm::vec3 position = player->getPosition();
            if (auto entity = level.entities->get(player->getEntity())) {
                position = entity->getInterpolatedPosition();
            }
            note->setPosition(position + glm::vec3(0, 1, 0));
            if (note->getText() != player->getName()) {
                note->setText(player->getName());
            }
            ++textsIter;
        }
    }
}

void Decorator::updateRandomSounds(float delta, const Weather& weather) {
    thunderTimer += delta;
    util::PseudoRandom random(rand());
    if (thunderTimer >= 1.0f) {
        thunderTimer = 0.0f;
        if (random.randFloat() < weather.thunderRate()) {
            audio::play(
                assets.get<audio::Sound>("ambient/thunder"),
                glm::vec3(),
                false,
                1.0f,
                1.0f + random.randFloat() - 0.5f,
                false,
                audio::PRIORITY_NORMAL,
                audio::get_channel_index("ambient")
            );
        }
    }
}

void Decorator::update(
    float delta,
    const Camera& camera,
    const Weather& weather
) {
    updateRandomSounds(delta, weather);    

    glm::ivec3 pos = camera.position;
    for (int i = 0; i < ITERATIONS; i++) {
        update(delta, pos - glm::ivec3(UPDATE_AREA_DIAMETER / 2), pos);
    }
    int randIters = std::min(50'000, static_cast<int>(delta * 24'000));
    for (int i = 0; i < randIters; i++) {
        if (weather.a.intensity > 1.e-3f) {
            updateRandom(pos, weather.a);
        }
        if (weather.b.intensity > 1.e-3f) {
            updateRandom(pos, weather.b);
        }
    }
    updateBlockEmitters(camera);
    for (const auto& blockPos : placedBlocks) {
        updateEmitter(blockPos);
    }
    placedBlocks.clear();
    updateTextNotes();
    updateAcoustics(camera);
}
