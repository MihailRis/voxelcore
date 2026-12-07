#pragma once

#define GLM_ENABLE_EXPERIMENTAL
#include <glm/gtx/hash.hpp>
#include <glm/vec2.hpp>
#include <glm/vec3.hpp>
#include <cstdint>
#include <memory>
#include <queue>
#include <set>
#include <unordered_map>
#include <vector>

#include "typedefs.hpp"

class Block;
class Level;
class GlobalChunks;

template <typename T, typename IdType>
class ContentUnitIndices;

namespace voxels {
    // Значение лимита "без ограничений" (ломание, установка, спрыгивание).
    constexpr int UNLIMITED = -1;

    struct RouteNode {
        glm::ivec3 pos;

        // Действия, которые контроллер должен выполнить ДО входа в этот узел.
        // Порядок: сначала все breaks, затем все places, затем движение.
        std::vector<glm::ivec3> breaks;  // блоки, которые нужно сломать
        std::vector<glm::ivec3> places;  // клетки, куда нужно поставить блок
    };

    struct Route {
        std::vector<RouteNode> nodes;
        int totalVisited = 0;
        bool found = false;

        // Сколько блоков потребуется сломать/поставить на всём маршруте.
        int breaksUsed = 0;
        int placesUsed = 0;
    };

    struct Node {
        glm::ivec3 pos;
        float gScore;
        float fScore;
    };

    struct NodeLess {
        bool operator()(const Node& l, const Node& r) const {
            return l.fScore > r.fScore;
        }
    };

    struct Visit {
        glm::ivec3 parent;
        float gScore;
        bool closed;
        // Сколько блоков потрачено на пути от старта до этого узла.
        int breaks = 0;
        int places = 0;
    };

    struct State {
        std::priority_queue<Node, std::vector<Node>, NodeLess> queue;
        std::unordered_map<glm::ivec3, Visit> visits;
        std::vector<int16_t> blockCosts;
        // Кэш лимитов спрыгивания по ID блока (см. Agent::dropLimits).
        std::vector<int16_t> blockDrops;
        int closedCount = 0;
        glm::ivec3 nearest {};
        float minHScore = 0.0f;
        bool finished = true;
    };

    struct Agent {
        bool enabled = false;
        bool mayBeIncomplete = true;
        int height = 2;
        float width = 0.6f;
        int jumpHeight = 1;
        // На сколько блоков агент может безопасно спрыгнуть вниз
        // (значение по умолчанию для блоков без записи в dropLimits).
        // Если спуск выше - планировщик строит мост/ступень вместо спуска.
        int maxDrop = 1;

        // Индивидуальные лимиты спрыгивания: runtime ID блока, НА КОТОРЫЙ
        // приземляемся -> лимит высоты падения.
        //   UNLIMITED (-1) - безопасно с любой высоты (до 32 блоков,
        //                    дальше поиск не смотрит);
        //   N > 0          - частично безопасно: можно падать до N блоков,
        //                    даже если maxDrop меньше;
        //   0              - спрыгивать на этот блок нельзя (только заходить
        //                    с того же уровня), даже если maxDrop больше.
        // Блока нет в таблице -> используется maxDrop.
        std::unordered_map<int, int> dropLimits;

        void setDropLimit(int blockId, int limit);
        bool removeDropLimit(int blockId);
        void clearDropLimits();
        int maxVisitedBlocks = 1000;
        glm::ivec3 start {};
        glm::ivec3 target {};
        Route route;
        State state {};

        // Pair: (block tag ID, traversal cost).
        std::set<std::pair<int, int>> avoidTags;

        // --- Ломание блоков ---------------------------------------------
        // Если включено, блоки-препятствия (obstacle && breakable) могут быть
        // пройдены ценой obstacleBreakCost за каждый сломанный блок.
        bool breakObstacles = false;
        int obstacleBreakCost = 8;
        // Лимит на количество ломаемых блоков на весь маршрут
        // (UNLIMITED / любое отрицательное значение = без лимита).
        int maxBreaks = UNLIMITED;

        // Индивидуальные веса ломания: runtime ID блока -> вес.
        // Блока нет в таблице -> используется obstacleBreakCost.
        // Отрицательный вес -> этот блок ломать нельзя.
        std::unordered_map<int, int> breakWeights;

        void setBreakWeight(int blockId, int weight);
        bool removeBreakWeight(int blockId);
        void clearBreakWeights();

        // --- Строительство ----------------------------------------------
        // Если включено, агент может ставить блоки: мосты над провалами и
        // подъём "столбом" вверх.
        bool placeBlocks = false;
        int placeCost = 6;
        // Лимит на количество ставимых блоков на весь маршрут
        // (UNLIMITED / любое отрицательное значение = без лимита).
        int maxPlaces = UNLIMITED;

        void setMaxDrop(int blocks);
        void setBreakObstacles(
            bool enabled, int cost = 8, int maxBreaks = UNLIMITED
        );
        void setPlaceBlocks(
            bool enabled, int cost = 6, int maxPlaces = UNLIMITED
        );

        // Set, replace or remove a tag's traversal weight.
        // Changing weights invalidates cached costs and restarts path search.
        void setTagWeight(int tag, int weight);
        bool removeTagWeight(int tag);
        void clearTagWeights();

        // Сброс кэша и перезапуск поиска (вызывается при смене настроек).
        void resetSearch();
    };

    class Pathfinding {
    public:
        Pathfinding(const Level& level);

        int createAgent();
        bool removeAgent(int id);
        void performAllAsync(int stepsPerAgent);
        Route perform(Agent& agent, int maxVisited = -1);
        Agent* getAgent(int id);
        const std::unordered_map<int, Agent>& getAgents() const;

        // Convenience API for changing weights by agent ID.
        bool setTagWeight(int agentId, int tag, int weight);
        bool removeTagWeight(int agentId, int tag);
        bool clearTagWeights(int agentId);
        bool setBreakObstacles(
            int agentId, bool enabled, int cost = 8, int maxBreaks = UNLIMITED
        );
        bool setPlaceBlocks(
            int agentId, bool enabled, int cost = 6, int maxPlaces = UNLIMITED
        );

        // Индивидуальные лимиты спрыгивания на блок (см. Agent::dropLimits).
        bool setDropLimit(int agentId, int blockId, int limit);
        bool removeDropLimit(int agentId, int blockId);
        bool clearDropLimits(int agentId);

        // Индивидуальные веса ломания по ID блока.
        bool setBreakWeight(int agentId, int blockId, int weight);
        bool removeBreakWeight(int agentId, int blockId);
        bool clearBreakWeights(int agentId);

    private:
        const GlobalChunks& chunks;
        const ContentUnitIndices<Block, blockid_t>& blockDefs;
        std::unordered_map<int, Agent> agents;
        int nextAgent = 1;
    };
}
