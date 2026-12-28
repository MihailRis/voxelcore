#pragma once

#include <glm/glm.hpp>
#define GLM_ENABLE_EXPERIMENTAL
#include <glm/gtx/hash.hpp>

#include <unordered_map>
#include <vector>

#include "typedefs.hpp"
#include "presets/NotePreset.hpp"

class Level;
class Chunks;
class Camera;
class Assets;
class Player;
class Block;
class Engine;
class LevelController;
class WorldRenderer;
struct Weather;
struct WeatherPreset;
struct EngineSettings;
struct ParticlesPreset;

class Decorator {
    const Level& level;
    const Assets& assets;
    const EngineSettings& settings;
    Player& player;
    WorldRenderer& renderer;
    struct BlockEmitter {
        uint64_t id;
        const ParticlesPreset* preset;
    };
    std::unordered_map<glm::ivec3, BlockEmitter> blockEmitters;
    std::vector<glm::ivec3> placedBlocks;
    std::unordered_map<glm::ivec3, int64_t> blocksSpeakers;
    std::unordered_map<int64_t, u64id_t> playerTexts;
    int currentIndex = 0;
    NotePreset playerNamePreset {};
    float thunderTimer = 0.0f;

    void update(
        float delta,
        const glm::ivec3& areaStart,
        const glm::ivec3& areaCenter
    );
    
    /// @brief Updates weather effects, blocks ambient sounds, etc..
    void updateRandom(
        const glm::ivec3& areaCenter, const WeatherPreset& weather
    );
    void updateRandomSounds(float delta, const Weather& weather);
    void updateBlockEmitters(const Camera& camera);
    void updateTextNotes();
    void addParticles(const ParticlesPreset& preset, const glm::ivec3& pos);
    void updateEmitter(const glm::ivec3& pos);
    void updateAcoustics(const Camera& camera);
    void cleanNoises();
public:
    Decorator(
        Engine& engine,
        LevelController& level,
        WorldRenderer& renderer,
        const Assets& assets,
        Player& player
    );

    void update(
        float delta,
        const Camera& camera,
        const Weather& weather
    );
};
