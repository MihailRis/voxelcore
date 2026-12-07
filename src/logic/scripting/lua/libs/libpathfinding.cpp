#include "api_lua.hpp"

#include "content/Content.hpp"
#include "voxels/Pathfinding.hpp"
#include "world/Level.hpp"

using namespace scripting;

static voxels::Agent* get_agent(lua::State* L) {
    return level->pathfinding->getAgent(lua::tointeger(L, 1));
}

static int l_create_agent(lua::State* L) {
    return lua::pushinteger(L, level->pathfinding->createAgent());
}

static int l_remove_agent(lua::State* L) {
    int id = lua::tointeger(L, 1);
    return lua::pushboolean(L, level->pathfinding->removeAgent(id));
}

static int l_set_enabled(lua::State* L) {
    if (auto agent = get_agent(L)) {
        agent->enabled = lua::toboolean(L, 2);
    }
    return 0;
}

static int l_is_enabled(lua::State* L) {
    if (auto agent = get_agent(L)) {
        return lua::pushboolean(L, agent->enabled);
    }
    return lua::pushboolean(L, false);
}

// Кладёт на стек массив векторов {x, y, z}.
static void push_positions(lua::State* L, const std::vector<glm::ivec3>& list) {
    lua::createtable(L, list.size(), 0);
    for (size_t i = 0; i < list.size(); i++) {
        lua::pushvec3(L, list[i]);
        lua::rawseti(L, i + 1);
    }
}

// Формат маршрута (обратно совместим):
//   route[i]            - позиция узла (vec3), как раньше
//   route.total_visited - как раньше
//   route.breaks_used   - сколько блоков нужно сломать на всём маршруте
//   route.places_used   - сколько блоков нужно поставить
//   route.actions[i]    - только для узлов, где есть действия:
//                         { breaks = {{x,y,z}, ...}, places = {{x,y,z}, ...} }
//                         индекс i тот же, что у route[i]
static int push_route(lua::State* L, const voxels::Route& route) {
    lua::createtable(L, route.nodes.size(), 4);
    for (int i = 0; i < route.nodes.size(); i++) {
        lua::pushvec3(L, route.nodes[i].pos);
        lua::rawseti(L, i + 1);
    }
    lua::pushinteger(L, route.totalVisited);
    lua::setfield(L, "total_visited");
    lua::pushinteger(L, route.breaksUsed);
    lua::setfield(L, "breaks_used");
    lua::pushinteger(L, route.placesUsed);
    lua::setfield(L, "places_used");

    lua::createtable(L, 0, 0);
    for (int i = 0; i < route.nodes.size(); i++) {
        const auto& node = route.nodes[i];
        if (node.breaks.empty() && node.places.empty()) {
            continue;
        }
        lua::createtable(L, 0, 2);
        push_positions(L, node.breaks);
        lua::setfield(L, "breaks");
        push_positions(L, node.places);
        lua::setfield(L, "places");
        lua::rawseti(L, i + 1);
    }
    lua::setfield(L, "actions");
    return 1;
}

static int l_make_route(lua::State* L) {
    if (auto agent = get_agent(L)) {
        auto start = lua::tovec3(L, 2);
        auto target = lua::tovec3(L, 3);
        agent->state = {};
        agent->start = glm::floor(start);
        agent->target = target;
        auto route = level->pathfinding->perform(*agent);
        if (!route.found) {
            return 0;
        }
        return push_route(L, route);
    }
    return 0;
}

static int l_make_route_async(lua::State* L) {
    if (auto agent = get_agent(L)) {
        auto start = lua::tovec3(L, 2);
        auto target = lua::tovec3(L, 3);
        agent->state = {};
        agent->start = glm::floor(start);
        agent->target = target;
        level->pathfinding->perform(*agent, 0);
    }
    return 0;
}

static int l_pull_route(lua::State* L) {
    if (auto agent = get_agent(L)) {
        auto& route = agent->route;
        if (!agent->state.finished) {
            return 0;
        }
        if (!route.found && !agent->mayBeIncomplete) {
            return lua::createtable(L, 0, 0);
        }
        return push_route(L, route);
    }
    return 0;
}

static int l_set_max_visited_blocks(lua::State* L) {
    if (auto agent = get_agent(L)) {
        agent->maxVisitedBlocks = lua::tointeger(L, 2);
    }
    return 0;
}

static int l_set_jump_height(lua::State* L) {
    if (auto agent = get_agent(L)) {
        agent->jumpHeight = lua::tointeger(L, 2);
    }
    return 0;
}

static int l_set_width(lua::State* L) {
    if (auto agent = get_agent(L)) {
        agent->width = lua::tonumber(L, 2);
    }
    return 0;
}

static int l_set_height(lua::State* L) {
    if (auto agent = get_agent(L)) {
        agent->height = lua::touinteger(L, 2);
    }
    return 0;
}

// set_max_drop(agent, blocks) - на сколько блоков можно спрыгнуть вниз
static int l_set_max_drop(lua::State* L) {
    if (auto agent = get_agent(L)) {
        agent->setMaxDrop(lua::tointeger(L, 2));
    }
    return 0;
}

// set_drop_limit(agent, block_id, limit)
// block_id - runtime-индекс блока, НА КОТОРЫЙ приземляется агент.
// limit = -1 - безопасно с любой высоты (до 32 блоков), N > 0 - частично
// безопасно (до N блоков), 0 - спрыгивать на этот блок нельзя.
static int l_set_drop_limit(lua::State* L) {
    if (auto agent = get_agent(L)) {
        agent->setDropLimit(lua::tointeger(L, 2), lua::tointeger(L, 3));
    }
    return 0;
}

static int l_remove_drop_limit(lua::State* L) {
    if (auto agent = get_agent(L)) {
        return lua::pushboolean(
            L, agent->removeDropLimit(lua::tointeger(L, 2))
        );
    }
    return lua::pushboolean(L, false);
}

static int l_clear_drop_limits(lua::State* L) {
    if (auto agent = get_agent(L)) {
        agent->clearDropLimits();
    }
    return 0;
}

static int l_avoid_tag(lua::State* L) {
    if (auto agent = get_agent(L)) {
        int index =
            content->getTagIndex(std::string(lua::require_lstring(L, 2)));
        if (index != -1) {
            int cost = lua::tonumber(L, 3);
            if (cost == 0) {
                cost = 10;
            }
            agent->avoidTags.insert({index, cost});
        }
    }
    return 0;
}

// set_break_obstacles(agent, enabled, cost, max_breaks)
// Все аргументы обязательны. max_breaks = -1 - без лимита.
static int l_set_break_obstacles(lua::State* L) {
    if (auto agent = get_agent(L)) {
        agent->setBreakObstacles(
            lua::toboolean(L, 2), lua::tointeger(L, 3), lua::tointeger(L, 4)
        );
    }
    return 0;
}

// set_place_blocks(agent, enabled, cost, max_places)
// Все аргументы обязательны. max_places = -1 - без лимита.
static int l_set_place_blocks(lua::State* L) {
    if (auto agent = get_agent(L)) {
        agent->setPlaceBlocks(
            lua::toboolean(L, 2), lua::tointeger(L, 3), lua::tointeger(L, 4)
        );
    }
    return 0;
}

// set_break_weight(agent, block_id, weight)
// block_id - runtime-индекс блока (block.index("pack:name")).
// weight < 0 - этот блок ломать нельзя.
static int l_set_break_weight(lua::State* L) {
    if (auto agent = get_agent(L)) {
        agent->setBreakWeight(lua::tointeger(L, 2), lua::tointeger(L, 3));
    }
    return 0;
}

static int l_remove_break_weight(lua::State* L) {
    if (auto agent = get_agent(L)) {
        return lua::pushboolean(
            L, agent->removeBreakWeight(lua::tointeger(L, 2))
        );
    }
    return lua::pushboolean(L, false);
}

static int l_clear_break_weights(lua::State* L) {
    if (auto agent = get_agent(L)) {
        agent->clearBreakWeights();
    }
    return 0;
}

const luaL_Reg pathfindinglib[] = {
    {"create_agent", lua::wrap<l_create_agent>},
    {"remove_agent", lua::wrap<l_remove_agent>},
    {"set_enabled", lua::wrap<l_set_enabled>},
    {"is_enabled", lua::wrap<l_is_enabled>},
    {"make_route", lua::wrap<l_make_route>},
    {"make_route_async", lua::wrap<l_make_route_async>},
    {"pull_route", lua::wrap<l_pull_route>},
    {"set_max_visited", lua::wrap<l_set_max_visited_blocks>},
    {"set_jump_height", lua::wrap<l_set_jump_height>},
    {"set_width", lua::wrap<l_set_width>},
    {"set_height", lua::wrap<l_set_height>},
    {"avoid_tag", lua::wrap<l_avoid_tag>},
    {"set_max_drop", lua::wrap<l_set_max_drop>},
    {"set_drop_limit", lua::wrap<l_set_drop_limit>},
    {"remove_drop_limit", lua::wrap<l_remove_drop_limit>},
    {"clear_drop_limits", lua::wrap<l_clear_drop_limits>},
    {"set_break_obstacles", lua::wrap<l_set_break_obstacles>},
    {"set_place_blocks", lua::wrap<l_set_place_blocks>},
    {"set_break_weight", lua::wrap<l_set_break_weight>},
    {"remove_break_weight", lua::wrap<l_remove_break_weight>},
    {"clear_break_weights", lua::wrap<l_clear_break_weights>},
    {nullptr, nullptr}
};
