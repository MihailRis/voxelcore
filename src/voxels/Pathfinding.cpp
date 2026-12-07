#include "Pathfinding.hpp"

#include "constants.hpp"
#include "content/Content.hpp"
#include "maths/voxmaths.hpp"
#include "voxels/Block.hpp"
#include "voxels/Chunk.hpp"
#include "voxels/GlobalChunks.hpp"
#include "world/Level.hpp"

#include <algorithm>
#include <climits>
#include <cmath>
#include <iterator>
#include <limits>
#include <unordered_set>

static constexpr float SQRT2 = 1.4142135623730951f;  // sqrt(2)

// Значения, возвращаемые BlocksSampler::at():
//   >= 0       - клетка проходима, значение = штраф (avoid tags)
//   SOLID      - непроходимо и не ломается (также ground)
//   <= -2      - непроходимо, но может быть сломано (также ground);
//                вес слома закодирован: value = -2 - weight
// Любое отрицательное значение считается твёрдым для стояния.
static constexpr int16_t SOLID = -1;
static constexpr int MAX_BREAK_WEIGHT = INT16_MAX - 2;
// Максимальная глубина, на которую поиск вообще смотрит вниз.
// UNLIMITED-лимит спрыгивания означает именно её.
static constexpr int MAX_DROP = 32;

static int effective_drop(int limit) {
    return limit < 0 ? MAX_DROP : std::clamp(limit, 0, MAX_DROP);
}

static int16_t encode_breakable(int weight) {
    return static_cast<int16_t>(-2 - std::clamp(weight, 0, MAX_BREAK_WEIGHT));
}
static bool is_breakable(int16_t cost) {
    return cost <= -2;
}
static int decode_break_weight(int16_t cost) {
    return -2 - cost;
}
static constexpr int16_t UNKNOWN = std::numeric_limits<int16_t>::min();
static constexpr int NO_SURFACE = std::numeric_limits<int>::min();
static constexpr float SEGMENT_SAMPLE_STEP = 0.2f;
static constexpr size_t MAX_SEGMENT_NODES = 32;

using namespace voxels;

// Насколько глубоко findSurfaceHeight должен искать опору: максимум из
// общего maxDrop и всех индивидуальных лимитов.
static int compute_scan_drop(const voxels::Agent& agent) {
    int result = std::clamp(agent.maxDrop, 0, MAX_DROP);
    for (const auto& [id, limit] : agent.dropLimits) {
        result = std::max(result, effective_drop(limit));
    }
    return result;
}

static const glm::ivec2 NEIGHBORS[] {
    {0, 1}, {1, 0}, {0, -1}, {-1, 0},
    {-1, -1}, {1, -1}, {1, 1}, {-1, 1},
};

static float heuristic(const glm::ivec3& a, const glm::ivec3& b) {
    return glm::distance(glm::vec3(a), glm::vec3(b));
}

namespace {
    // Объём, который уже занимает агент (x, z - включительно, y - [y0, y1)).
    // Клетки внутри него считаются уже расчищенными: ломать их повторно
    // не нужно.
    struct Volume {
        int x0, z0, x1, z1, y0, y1;

        bool contains(int x, int y, int z) const {
            return x >= x0 && x <= x1 && z >= z0 && z <= z1 && y >= y0 &&
                   y < y1;
        }
    };

    // Накопитель стоимости и действий одного шага A*.
    struct Plan {
        int16_t avoid = 0;   // макс. штраф по тегам (как раньше)
        float extra = 0.0f;  // сумма весов ломания/установки
        int breaks = 0;
        int places = 0;
        int breakBudget = INT_MAX;  // сколько ещё можно сломать
        int placeBudget = INT_MAX;  // сколько ещё можно поставить
        std::vector<glm::ivec3>* breakList = nullptr;
        std::vector<glm::ivec3>* placeList = nullptr;

        float cost() const {
            return static_cast<float>(avoid) + extra;
        }
    };
}

class BlocksSampler {
public:
    BlocksSampler(
        const GlobalChunks& chunks,
        const ContentUnitIndices<Block, blockid_t>& defs,
        const Agent& agent,
        std::vector<int16_t>& costs,
        std::vector<int16_t>& drops
    )
        : height(std::max(agent.height, 1)),
          radius(static_cast<int>(
              std::ceil(std::max(agent.width - 1.0f, 0.0f) * 0.5f - 1e-4f)
          )),
          halfWidth(std::max(agent.width * 0.5f, 0.05f)),
          jumpHeight(std::max(agent.jumpHeight, 0)),
          maxDrop(std::clamp(agent.maxDrop, 0, MAX_DROP)),
          scanDrop(compute_scan_drop(agent)),
          chunks(chunks),
          defs(defs),
          agent(agent),
          costs(costs),
          drops(drops) {
        if (costs.size() != defs.count()) {
            costs.assign(defs.count(), UNKNOWN);
        }
        if (drops.size() != defs.count()) {
            drops.assign(defs.count(), UNKNOWN);
        }
    }

    // ID блока в клетке. false - клетка вне мира или чанк не загружен.
    bool blockIdAt(int x, int y, int z, blockid_t& id) {
        if (y < 0 || y >= CHUNK_H) {
            return false;
        }
        int cx = floordiv<CHUNK_W>(x);
        int cz = floordiv<CHUNK_D>(z);
        if (!hasChunk || cx != chunkX || cz != chunkZ) {
            chunk = chunks.getChunk(cx, cz);
            chunkX = cx;
            chunkZ = cz;
            hasChunk = true;
        }
        if (chunk == nullptr) {
            return false;
        }
        int lx = x - cx * CHUNK_W;
        int lz = z - cz * CHUNK_D;
        id = chunk->voxels[(y * CHUNK_D + lz) * CHUNK_W + lx].id;
        return true;
    }

    // Лимит высоты падения на блок в клетке (x, y, z).
    int dropLimitAt(int x, int y, int z) {
        blockid_t id;
        if (!blockIdAt(x, y, z, id) || id >= drops.size()) {
            return maxDrop;
        }
        auto& limit = drops[id];
        if (limit == UNKNOWN) {
            limit = classifyDrop(id);
        }
        return limit;
    }

    int16_t at(int x, int y, int z) {
        if (y < 0) {
            return SOLID;
        }
        if (y >= CHUNK_H) {
            return 0;
        }
        blockid_t id;
        if (!blockIdAt(x, y, z, id)) {
            return SOLID;
        }
        if (id >= costs.size()) {
            return SOLID;
        }
        auto& cost = costs[id];
        if (cost == UNKNOWN) {
            cost = classify(id);
        }
        return cost;
    }

    // Строгая версия (без ломания): используется для сглаживания пути.
    int16_t getMaxCostInBox(int x0, int z0, int x1, int z1, int y0, int y1) {
        int16_t result = 0;
        for (int y = y0; y < y1; y++) {
            for (int z = z0; z <= z1; z++) {
                for (int x = x0; x <= x1; x++) {
                    int16_t cost = at(x, y, z);
                    if (cost < 0) {
                        return SOLID;
                    }
                    result = std::max(result, cost);
                }
            }
        }
        return result;
    }

    int16_t getFootprintCost(int x, int z, int y0, int y1) {
        return getMaxCostInBox(
            x - radius, z - radius, x + radius, z + radius, y0, y1
        );
    }

    int16_t getStandingCost(const glm::ivec3& pos) {
        return getFootprintCost(pos.x, pos.z, pos.y, pos.y + height);
    }

    // Проходимый блок с явным лимитом падения (вода, лава и т.п.):
    // принимает падающего агента, хотя стоять на нём нельзя.
    bool isCushion(int x, int y, int z) {
        blockid_t id;
        return !agent.dropLimits.empty() && blockIdAt(x, y, z, id) &&
               id != 0 &&  // воздух не может гасить падение
               at(x, y, z) >= 0 &&
               agent.dropLimits.count(static_cast<int>(id)) != 0;
    }

    int findSurfaceHeight(int x, int y, int z) {
        if (at(x, y, z) < 0) {
            for (int i = 1; i <= jumpHeight; i++) {
                if (at(x, y + i, z) >= 0) {
                    return y + i;
                }
            }
            return NO_SURFACE;
        }
        // Падаем до твёрдого блока. Высота падения проверяется по блоку,
        // который принимает удар: твёрдому или жидкости из dropLimits.
        // Внутри жидкости агент тонет без урона.
        int fallFrom = y;
        bool wet = isCushion(x, y, z);
        for (int feet = y;; feet--) {  // y < 0 всегда SOLID
            int below = feet - 1;
            int fall = fallFrom - feet;
            if (at(x, below, z) < 0) {
                return wet || fall <= dropLimitAt(x, below, z) ? feet
                                                               : NO_SURFACE;
            }
            if (isCushion(x, below, z)) {
                if (!wet && fall > dropLimitAt(x, below, z)) {
                    return NO_SURFACE;
                }
                wet = true;
                fallFrom = below;  // новое падение считаем отсюда
            } else {
                wet = false;
                if (fallFrom - below > scanDrop) {
                    return NO_SURFACE;
                }
            }
        }
    }

    // ---------------------------------------------------------------------
    // Планирование шагов с учётом ломания/установки блоков
    // ---------------------------------------------------------------------

    Plan makePlan(int usedBreaks, int usedPlaces) const {
        Plan plan;
        if (agent.maxBreaks >= 0) {
            plan.breakBudget = std::max(0, agent.maxBreaks - usedBreaks);
        }
        if (agent.maxPlaces >= 0) {
            plan.placeBudget = std::max(0, agent.maxPlaces - usedPlaces);
        }
        return plan;
    }

    // Кандидаты высоты для соседней колонки (x, z).
    int candidateHeights(int y, int x, int z, int (&out)[3]) {
        int n = 0;
        auto add = [&](int value) {
            for (int i = 0; i < n; i++) {
                if (out[i] == value) {
                    return;
                }
            }
            out[n++] = value;
        };
        int surface = findSurfaceHeight(x, y, z);
        if (surface != NO_SURFACE) {
            add(surface);
        }
        // Тоннель на том же уровне: под ногами есть опора, а на пути стена.
        if (agent.breakObstacles && at(x, y - 1, z) < 0) {
            add(y);
        }
        // Мост: опоры нет, ставим блок под ноги.
        if (agent.placeBlocks && surface == NO_SURFACE) {
            add(y);
        }
        return n;
    }

    // Единая точка планирования: тип шага определяется геометрией.
    // Используется и в A*, и при восстановлении действий маршрута.
    bool planStep(const glm::ivec3& from, const glm::ivec3& to, Plan& plan) {
        if (from.x == to.x && from.z == to.z) {
            if (to.y > from.y) {
                return planPillar(from, plan);
            }
            return planDigDown(from, plan);
        }
        return planWalk(from, to, plan) && planGround(to, plan);
    }

    const int height;
    const int radius;
    const float halfWidth;
    const int jumpHeight;
    const int maxDrop;
    const int scanDrop;  // глубина поиска опоры (>= maxDrop)

    std::vector<glm::ivec3> simplifyPath(
        const std::vector<glm::ivec3>& path
    ) {
        if (path.size() <= 2) {
            return path;
        }
        std::vector<int16_t> nodeCosts(path.size());
        for (size_t i = 0; i < path.size(); i++) {
            nodeCosts[i] = std::max<int16_t>(getStandingCost(path[i]), 0);
        }
        auto isDirect = [&](size_t from, size_t to) {
            int16_t maxCost = std::max(nodeCosts[from], nodeCosts[to]);
            return canWalkDirectly(path[from], path[to], maxCost);
        };
        const size_t last = path.size() - 1;

        std::vector<glm::ivec3> result {path.front()};
        size_t anchor = 0;
        while (anchor < last) {
            size_t limit = std::min(last, anchor + MAX_SEGMENT_NODES);
            size_t good = anchor + 1;
            size_t bad = limit + 1;
            for (size_t step = 2; good < limit; step *= 2) {
                size_t next = std::min(anchor + step, limit);
                if (!isDirect(anchor, next)) {
                    bad = next;
                    break;
                }
                good = next;
            }
            while (bad - good > 1) {
                size_t mid = (good + bad) / 2;
                (isDirect(anchor, mid) ? good : bad) = mid;
            }
            result.push_back(path[good]);
            anchor = good;
        }
        return result;
    }

private:
    const GlobalChunks& chunks;
    const ContentUnitIndices<Block, blockid_t>& defs;
    const Agent& agent;
    std::vector<int16_t>& costs;
    std::vector<int16_t>& drops;
    const Chunk* chunk = nullptr;
    int chunkX = 0;
    int chunkZ = 0;
    bool hasChunk = false;

    int16_t classify(blockid_t id) const {
        const auto& def = defs.require(id);
        if (def.obstacle) {
            if (!def.breakable) {
                return SOLID;
            }
            // Вес слома: индивидуальный (breakWeights) или общий по умолчанию.
            // Отрицательный индивидуальный вес = ломать запрещено.
            int weight = agent.obstacleBreakCost;
            auto found = agent.breakWeights.find(static_cast<int>(id));
            if (found != agent.breakWeights.end()) {
                if (found->second < 0) {
                    return SOLID;
                }
                weight = found->second;
            }
            return encode_breakable(weight);
        }
        int cost = 0;
        for (const auto& [tag, tagCost] : agent.avoidTags) {
            if (def.rt.tags.find(tag) != def.rt.tags.end()) {
                cost = std::max(cost, tagCost);
            }
        }
        return static_cast<int16_t>(
            std::clamp(cost, 0, static_cast<int>(INT16_MAX))
        );
    }

    int16_t classifyDrop(blockid_t id) const {
        auto found = agent.dropLimits.find(static_cast<int>(id));
        if (found == agent.dropLimits.end()) {
            return static_cast<int16_t>(maxDrop);
        }
        return static_cast<int16_t>(effective_drop(found->second));
    }

    Volume standing(const glm::ivec3& pos) const {
        return {
            pos.x - radius, pos.z - radius, pos.x + radius, pos.z + radius,
            pos.y, pos.y + height
        };
    }

    // Клетка должна быть свободна для агента. Если это ломаемый блок и
    // ломание разрешено (и лимит не исчерпан) - планируем его слом.
    bool occupy(int x, int y, int z, Plan& plan) {
        int16_t cost = at(x, y, z);
        if (cost >= 0) {
            plan.avoid = std::max(plan.avoid, cost);
            return true;
        }
        if (!is_breakable(cost) || !agent.breakObstacles ||
            plan.breaks >= plan.breakBudget) {
            return false;
        }
        plan.breaks++;
        plan.extra += static_cast<float>(decode_break_weight(cost));
        if (plan.breakList) {
            plan.breakList->push_back({x, y, z});
        }
        return true;
    }

    bool occupyBox(
        int x0, int z0, int x1, int z1, int y0, int y1,
        Plan& plan, const Volume* skip
    ) {
        for (int y = y0; y < y1; y++) {
            for (int z = z0; z <= z1; z++) {
                for (int x = x0; x <= x1; x++) {
                    if (skip && skip->contains(x, y, z)) {
                        // Агент уже здесь: клетка расчищена, ломать не надо.
                        int16_t cost = at(x, y, z);
                        if (cost >= 0) {
                            plan.avoid = std::max(plan.avoid, cost);
                        }
                        continue;
                    }
                    if (!occupy(x, y, z, plan)) {
                        return false;
                    }
                }
            }
        }
        return true;
    }

    // Ходьба/прыжок/спуск на соседнюю колонку (аналог старого
    // getMovementCost, но с возможностью ломать блоки).
    bool planWalk(const glm::ivec3& from, const glm::ivec3& to, Plan& plan) {
        const Volume cur = standing(from);
        int top = std::max(from.y, to.y) + height;
        if (!occupyBox(
                to.x - radius, to.z - radius, to.x + radius, to.z + radius,
                to.y, top, plan, &cur
            )) {
            return false;
        }
        if (to.y > from.y &&
            !occupyBox(
                from.x - radius, from.z - radius, from.x + radius,
                from.z + radius, from.y + height, top, plan, &cur
            )) {
            return false;
        }
        int dx = to.x - from.x;
        int dz = to.z - from.z;
        if (dx == 0 || dz == 0) {
            return true;
        }
        int bottom = std::min(from.y, to.y);
        int ax = from.x + dx * (radius + 1);
        int az = from.z - dz * radius;
        int bx = from.x - dx * radius;
        int bz = from.z + dz * (radius + 1);
        return occupyBox(ax, az, ax, az, bottom, top, plan, &cur) &&
               occupyBox(bx, bz, bx, bz, bottom, top, plan, &cur);
    }

    // Опора под целевой клеткой: если её нет - ставим блок (мост).
    bool planGround(const glm::ivec3& to, Plan& plan) {
        if (at(to.x, to.y - 1, to.z) < 0) {
            return true;
        }
        if (!agent.placeBlocks || plan.places >= plan.placeBudget) {
            return false;
        }
        plan.places++;
        plan.extra += static_cast<float>(std::clamp(
            agent.placeCost, 0, static_cast<int>(INT16_MAX)
        ));
        if (plan.placeList) {
            plan.placeList->push_back({to.x, to.y - 1, to.z});
        }
        return true;
    }

    // Подъём на 1 вверх: ставим блок в клетку под ногами.
    bool planPillar(const glm::ivec3& from, Plan& plan) {
        if (!agent.placeBlocks || plan.places >= plan.placeBudget) {
            return false;
        }
        // Чтобы поставить блок под ноги, моб должен подпрыгнуть минимум
        // на блок. Если высота прыжка меньше - подъём столбом невозможен.
        if (jumpHeight < 1) {
            return false;
        }
        if (from.y + height + 1 >= CHUNK_H) {
            return false;
        }
        const Volume cur = standing(from);
        if (!occupyBox(
                from.x - radius, from.z - radius, from.x + radius,
                from.z + radius, from.y + height, from.y + height + 1,
                plan, &cur
            )) {
            return false;
        }
        plan.places++;
        plan.extra += static_cast<float>(std::clamp(
            agent.placeCost, 0, static_cast<int>(INT16_MAX)
        ));
        if (plan.placeList) {
            plan.placeList->push_back(from);
        }
        return true;
    }

    // Спуск на 1 вниз: ломаем блок под ногами (нужна опора ниже).
    bool planDigDown(const glm::ivec3& from, Plan& plan) {
        if (!agent.breakObstacles) {
            return false;
        }
        if (!is_breakable(at(from.x, from.y - 1, from.z))) {
            return false;
        }
        if (at(from.x, from.y - 2, from.z) >= 0) {
            return false;
        }
        const Volume cur = standing(from);
        return occupyBox(
            from.x - radius, from.z - radius, from.x + radius,
            from.z + radius, from.y - 1, from.y, plan, &cur
        );
    }

    int16_t getLineCost(glm::vec2 a, glm::vec2 b, int y0, int y1) {
        auto min = [this](float a, float b) {
            return static_cast<int>(std::floor(std::min(a, b) - halfWidth));
        };
        auto max = [this](float a, float b) {
            return static_cast<int>(std::ceil(std::max(a, b) + halfWidth));
        };
        int x0 = min(a.x, b.x);
        int z0 = min(a.y, b.y);
        int x1 = max(a.x, b.x);
        int z1 = max(a.y, b.y);
        return getMaxCostInBox(
            x0, z0, std::max(x0, x1 - 1), std::max(z0, z1 - 1), y0, y1
        );
    }

    bool canWalkDirectly(
        const glm::ivec3& a, const glm::ivec3& b, int16_t maxCost
    ) {
        if (b.y > a.y) {
            return false;
        }
        glm::vec2 from(a.x + 0.5f, a.z + 0.5f);
        glm::vec2 to(b.x + 0.5f, b.z + 0.5f);
        int steps = std::max(
            1,
            static_cast<int>(
                std::ceil(glm::distance(from, to) / SEGMENT_SAMPLE_STEP)
            )
        );
        int cx = a.x;
        int cz = a.z;
        int y = a.y;
        glm::vec2 prev = from;
        auto isBlocked = [&](glm::vec2 p, int y0, int y1) {
            int16_t cost = getLineCost(prev, p, y0, y1);
            return cost == SOLID || cost > maxCost;
        };
        for (int i = 1; i <= steps; i++) {
            float t = i / static_cast<float>(steps);
            glm::vec2 p = from + (to - from) * t;
            int px = static_cast<int>(std::floor(p.x));
            int pz = static_cast<int>(std::floor(p.y));
            int top = y + height;
            if (px != cx || pz != cz) {
                int ny = findSurfaceHeight(px, y, pz);
                if (ny == NO_SURFACE || ny > y) {
                    return false;
                }
                if (ny < y) {
                    if (isBlocked(p, y, top)) {
                        return false;
                    }
                    prev = p;
                }
                cx = px;
                cz = pz;
                y = ny;
            }
            if (isBlocked(p, y, top)) {
                return false;
            }
            prev = p;
        }
        return y == b.y;
    }
};

void Agent::resetSearch() {
    // Кэш стоимостей блоков зависит от настроек - сбрасываем всегда.
    state.blockCosts.clear();
    state.blockDrops.clear();
    // Перезапускаем только уже идущий поиск. Агент, у которого поиск не
    // запускался (start/target не заданы), не должен внезапно оказаться
    // "в процессе" и попасть в performAllAsync.
    if (!state.finished) {
        state.queue = {};
        state.visits.clear();
        state.closedCount = 0;
        route = {};
    }
}

void Agent::setMaxDrop(int blocks) {
    maxDrop = std::clamp(blocks, 0, MAX_DROP);
    resetSearch();
}

void Agent::setDropLimit(int blockId, int limit) {
    dropLimits[blockId] = limit < 0 ? UNLIMITED : std::min(limit, MAX_DROP);
    resetSearch();
}

bool Agent::removeDropLimit(int blockId) {
    if (dropLimits.erase(blockId) == 0) {
        return false;
    }
    resetSearch();
    return true;
}

void Agent::clearDropLimits() {
    if (dropLimits.empty()) {
        return;
    }
    dropLimits.clear();
    resetSearch();
}

void Agent::setBreakObstacles(bool enabled, int cost, int maxBreaks) {
    breakObstacles = enabled;
    obstacleBreakCost = std::clamp(cost, 1, static_cast<int>(INT16_MAX));
    this->maxBreaks = maxBreaks < 0 ? UNLIMITED : maxBreaks;
    resetSearch();
}

void Agent::setBreakWeight(int blockId, int weight) {
    breakWeights[blockId] = weight;
    resetSearch();
}

bool Agent::removeBreakWeight(int blockId) {
    if (breakWeights.erase(blockId) == 0) {
        return false;
    }
    resetSearch();
    return true;
}

void Agent::clearBreakWeights() {
    if (breakWeights.empty()) {
        return;
    }
    breakWeights.clear();
    resetSearch();
}

void Agent::setPlaceBlocks(bool enabled, int cost, int maxPlaces) {
    placeBlocks = enabled;
    placeCost = std::clamp(cost, 0, static_cast<int>(INT16_MAX));
    this->maxPlaces = maxPlaces < 0 ? UNLIMITED : maxPlaces;
    resetSearch();
}

void Agent::setTagWeight(int tag, int weight) {
    weight = std::clamp(weight, 0, static_cast<int>(INT16_MAX));

    for (auto it = avoidTags.begin(); it != avoidTags.end();) {
        if (it->first == tag) {
            it = avoidTags.erase(it);
        } else {
            ++it;
        }
    }
    avoidTags.insert({tag, weight});
    resetSearch();
}

bool Agent::removeTagWeight(int tag) {
    bool removed = false;

    for (auto it = avoidTags.begin(); it != avoidTags.end();) {
        if (it->first == tag) {
            it = avoidTags.erase(it);
            removed = true;
        } else {
            ++it;
        }
    }
    if (removed) {
        resetSearch();
    }
    return removed;
}

void Agent::clearTagWeights() {
    if (avoidTags.empty()) {
        return;
    }
    avoidTags.clear();
    resetSearch();
}

Pathfinding::Pathfinding(const Level& level)
    : chunks(*level.chunks),
      blockDefs(level.content.getIndices()->blocks) {
}

static Route finish_route(
    Agent& agent, BlocksSampler& sampler, const glm::ivec3& last, bool found
) {
    auto& state = agent.state;
    std::vector<glm::ivec3> path;
    for (auto pos = last;;) {
        path.push_back(pos);
        const auto& visit = state.visits.find(pos);
        if (visit == state.visits.end() || visit->second.parent == pos) {
            break;
        }
        pos = visit->second.parent;
    }
    std::reverse(path.begin(), path.end());

    // Восстанавливаем действия (что сломать / поставить) для каждого шага.
    std::vector<RouteNode> nodes(path.size());
    for (size_t i = 0; i < path.size(); i++) {
        nodes[i].pos = path[i];
    }
    int breaksUsed = 0;
    int placesUsed = 0;
    std::unordered_set<glm::ivec3> broken;
    std::unordered_set<glm::ivec3> placed;
    for (size_t i = 1; i < path.size(); i++) {
        std::vector<glm::ivec3> breakList;
        std::vector<glm::ivec3> placeList;
        Plan plan = sampler.makePlan(0, 0);
        plan.breakBudget = INT_MAX;
        plan.placeBudget = INT_MAX;
        plan.breakList = &breakList;
        plan.placeList = &placeList;
        if (!sampler.planStep(path[i - 1], path[i], plan)) {
            continue;  // мир изменился с момента поиска
        }
        // Один и тот же блок не ломаем/не ставим дважды (актуально для
        // широких агентов, у которых объёмы соседних шагов пересекаются).
        for (const auto& pos : breakList) {
            if (broken.insert(pos).second) {
                nodes[i].breaks.push_back(pos);
                breaksUsed++;
            }
        }
        for (const auto& pos : placeList) {
            if (placed.insert(pos).second) {
                nodes[i].places.push_back(pos);
                placesUsed++;
            }
        }
    }

    // Сглаживание пути допустимо только если на нём нет действий:
    // иначе контроллер пропустил бы клетки, где нужно ломать/строить.
    if (breaksUsed == 0 && placesUsed == 0) {
        auto simplified = sampler.simplifyPath(path);
        nodes.clear();
        nodes.reserve(simplified.size());
        for (const auto& pos : simplified) {
            nodes.push_back({pos, {}, {}});
        }
    }

    Route route {};
    route.found = found;
    route.totalVisited = state.closedCount;
    route.breaksUsed = breaksUsed;
    route.placesUsed = placesUsed;
    route.nodes.reserve(nodes.size());
    for (auto it = nodes.rbegin(); it != nodes.rend(); ++it) {
        route.nodes.push_back(std::move(*it));
    }

    state.finished = true;
    state.queue = {};
    state.visits = {};
    agent.route = route;
    return route;
}

int Pathfinding::createAgent() {
    int id = nextAgent++;
    agents[id] = Agent();
    return id;
}

bool Pathfinding::removeAgent(int id) {
    auto found = agents.find(id);
    if (found != agents.end()) {
        agents.erase(found);
        return true;
    }
    return false;
}

void Pathfinding::performAllAsync(int stepsPerAgent) {
    for (auto& [_, agent] : agents) {
        if (agent.state.finished) {
            continue;
        }
        perform(agent, stepsPerAgent);
    }
}

Route Pathfinding::perform(Agent& agent, int maxVisited) {
    auto& state = agent.state;
    BlocksSampler sampler(
        chunks, blockDefs, agent, state.blockCosts, state.blockDrops
    );

    if (state.visits.empty()) {
        float hScore = heuristic(agent.start, agent.target);
        state.queue.push({agent.start, 0.0f, hScore});
        state.visits[agent.start] = {agent.start, 0.0f, false};
        state.closedCount = 0;
        state.nearest = agent.start;
        state.minHScore = hScore;
    }

    int visited = 0;
    while (!state.queue.empty()) {
        if (state.closedCount >= agent.maxVisitedBlocks) {
            return finish_route(
                agent, sampler, state.nearest, agent.mayBeIncomplete
            );
        }
        if (visited++ == maxVisited) {
            state.finished = false;
            return {};
        }

        auto node = state.queue.top();
        state.queue.pop();

        auto& current = state.visits[node.pos];
        if (current.closed) {
            continue;
        }
        current.closed = true;
        state.closedCount++;
        const float gScore = current.gScore;
        const int usedBreaks = current.breaks;
        const int usedPlaces = current.places;

        if (node.pos.x == agent.target.x && node.pos.z == agent.target.z &&
            glm::abs(node.pos.y - agent.target.y) < sampler.height) {
            return finish_route(agent, sampler, node.pos, true);
        }

        auto relax = [&](const glm::ivec3& point, float stepCost) {
            auto found = state.visits.find(point);
            if (found != state.visits.end() && found->second.closed) {
                return;
            }
            Plan plan = sampler.makePlan(usedBreaks, usedPlaces);
            if (!sampler.planStep(node.pos, point, plan)) {
                return;
            }
            float nextGScore = gScore + stepCost + plan.cost();
            if (found != state.visits.end() &&
                found->second.gScore <= nextGScore) {
                return;
            }
            float hScore = heuristic(point, agent.target);
            if (hScore < state.minHScore) {
                state.minHScore = hScore;
                state.nearest = point;
            }
            state.visits[point] = {
                node.pos,
                nextGScore,
                false,
                usedBreaks + plan.breaks,
                usedPlaces + plan.places
            };
            state.queue.push({point, nextGScore, nextGScore * 0.75f + hScore});
        };

        for (size_t i = 0; i < std::size(NEIGHBORS); i++) {
            const auto& offset = NEIGHBORS[i];
            int x = node.pos.x + offset.x;
            int z = node.pos.z + offset.y;
            int heights[3];
            int count = sampler.candidateHeights(node.pos.y, x, z, heights);
            float stepCost = (i >= 4 ? SQRT2 : 1.0f);
            for (int k = 0; k < count; k++) {
                relax({x, heights[k], z}, stepCost);
            }
        }
        // Вертикальные ходы: столб вверх (строим) и копание вниз (ломаем).
        if (agent.placeBlocks) {
            relax({node.pos.x, node.pos.y + 1, node.pos.z}, 1.0f);
        }
        if (agent.breakObstacles) {
            relax({node.pos.x, node.pos.y - 1, node.pos.z}, 1.0f);
        }
    }
    return finish_route(agent, sampler, state.nearest, agent.mayBeIncomplete);
}

bool Pathfinding::setTagWeight(int agentId, int tag, int weight) {
    Agent* agent = getAgent(agentId);
    if (agent == nullptr) {
        return false;
    }
    agent->setTagWeight(tag, weight);
    return true;
}

bool Pathfinding::removeTagWeight(int agentId, int tag) {
    Agent* agent = getAgent(agentId);
    return agent != nullptr && agent->removeTagWeight(tag);
}

bool Pathfinding::clearTagWeights(int agentId) {
    Agent* agent = getAgent(agentId);
    if (agent == nullptr) {
        return false;
    }
    agent->clearTagWeights();
    return true;
}

Agent* Pathfinding::getAgent(int id) {
    const auto& found = agents.find(id);
    if (found != agents.end()) {
        return &found->second;
    }
    return nullptr;
}

const std::unordered_map<int, Agent>& Pathfinding::getAgents() const {
    return agents;
}

bool Pathfinding::setBreakObstacles(
    int agentId, bool enabled, int cost, int maxBreaks
) {
    Agent* agent = getAgent(agentId);
    if (agent == nullptr) {
        return false;
    }
    agent->setBreakObstacles(enabled, cost, maxBreaks);
    return true;
}

bool Pathfinding::setBreakWeight(int agentId, int blockId, int weight) {
    Agent* agent = getAgent(agentId);
    if (agent == nullptr) {
        return false;
    }
    agent->setBreakWeight(blockId, weight);
    return true;
}

bool Pathfinding::removeBreakWeight(int agentId, int blockId) {
    Agent* agent = getAgent(agentId);
    return agent != nullptr && agent->removeBreakWeight(blockId);
}

bool Pathfinding::clearBreakWeights(int agentId) {
    Agent* agent = getAgent(agentId);
    if (agent == nullptr) {
        return false;
    }
    agent->clearBreakWeights();
    return true;
}

bool Pathfinding::setPlaceBlocks(
    int agentId, bool enabled, int cost, int maxPlaces
) {
    Agent* agent = getAgent(agentId);
    if (agent == nullptr) {
        return false;
    }
    agent->setPlaceBlocks(enabled, cost, maxPlaces);
    return true;
}

bool Pathfinding::setDropLimit(int agentId, int blockId, int limit) {
    Agent* agent = getAgent(agentId);
    if (agent == nullptr) {
        return false;
    }
    agent->setDropLimit(blockId, limit);
    return true;
}

bool Pathfinding::removeDropLimit(int agentId, int blockId) {
    Agent* agent = getAgent(agentId);
    return agent != nullptr && agent->removeDropLimit(blockId);
}

bool Pathfinding::clearDropLimits(int agentId) {
    Agent* agent = getAgent(agentId);
    if (agent == nullptr) {
        return false;
    }
    agent->clearDropLimits();
    return true;
}
