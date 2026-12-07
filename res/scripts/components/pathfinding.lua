local target
local route
local pending_route
local started

local tsf = entity.transform
local body = entity.rigidbody

local size = body:get_size()
agent = pathfinding.create_agent()
pathfinding.set_max_visited(agent, 1e4)
pathfinding.set_width(agent, math.max(size[1], size[3]))
pathfinding.set_height(agent, math.ceil(size[2] - 1e-3))
pathfinding.avoid_tag(agent, "core:liquid", 8)
pathfinding.set_max_drop(agent, 6)

function set_max_drop(blocks)
    pathfinding.set_max_drop(agent, blocks)
end

-- ---------------------------------------------------------------------------
-- Ломание / строительство (поддержка корутин и синхронных callable)
-- ---------------------------------------------------------------------------
local function default_break(x, y, z, ctx)
    block.set(x, y, z, 0)
    return true
end

local function default_place(x, y, z, block_id, ctx)
    block.set(x, y, z, block_id, 0)
    return true
end

local break_fn = default_break
local place_fn = default_place

-- Активная корутина действия: {kind, actions, pos, item, co, last_ok}
local active_task = nil

local function is_callable(val)
    if type(val) == "function" then
        return true
    end
    local mt = getmetatable(val)
    return mt ~= nil and type(mt.__call) == "function"
end

local function assert_callable(fn, name)
    if fn ~= nil and not is_callable(fn) then
        error(name .. " must be callable or nil, got " .. type(fn))
    end
end

function set_break_fn(fn)
    assert_callable(fn, "break_fn")
    break_fn = fn or default_break
end

function set_break(fn)
    set_break_fn(fn)
end

function set_place_fn(fn)
    assert_callable(fn, "place_fn")
    place_fn = fn or default_place
end

function set_place(fn)
    set_place_fn(fn)
end

local break_cfg = {enabled = false, cost = 8, left = -1}
local place_cfg = {enabled = false, left = -1}
local place_stock = {}

local ACTION_DELAY = 10
local ACTION_REACH_SQ = 2.5 * 2.5
local action_timer = 0

local mob_height = size[2]
local jump_height = 1

local RISE_TO_PLACE = 0.95
local PILLAR_APEX = RISE_TO_PLACE + 0.3
local GRAVITY = 19.6
local speed_scale = 1.0
local MAX_SPEED_SCALE = 1.6
local jump_speed_override = nil

local function jump_speed()
    if jump_speed_override then
        return jump_speed_override
    end
    return math.sqrt(2 * GRAVITY * PILLAR_APEX) * speed_scale
end
local JUMP_TIMEOUT = 60
local MAX_JUMP_TRIES = 5
local jump_state = nil
local jump_tries = 0

function set_gravity(g)
    GRAVITY = g
end

function set_jump_speed(speed)
    jump_speed_override = speed
end

local CENTER_TOL = math.min(0.1, math.max(
    0.02, 0.5 - math.max(size[1], size[3]) / 2 - 0.05
))
local CENTER_LERP = 0.4

local UNLIMITED = -1
local function normalize_limit(value)
    if value == nil or value < 0 or value == math.huge then
        return UNLIMITED
    end
    return math.floor(value)
end

local function to_block_id(ref)
    if type(ref) == "string" then
        return block.index(ref)
    end
    return ref
end

local function best_place_block()
    local best_id, best
    for id, item in pairs(place_stock) do
        if item.count ~= 0 and (not best or item.weight < best.weight or
            (item.weight == best.weight and id < best_id)) then
            best_id, best = id, item
        end
    end
    return best_id, best
end

local function places_available()
    local total = 0
    for _, item in pairs(place_stock) do
        if item.count < 0 then
            return place_cfg.left
        end
        total = total + item.count
    end
    if place_cfg.left >= 0 then
        return math.min(total, place_cfg.left)
    end
    return total
end

local function apply_build_settings()
    pathfinding.set_break_obstacles(
        agent, break_cfg.enabled, break_cfg.cost, break_cfg.left
    )
    local _, item = best_place_block()
    local available = places_available()
    pathfinding.set_place_blocks(
        agent,
        place_cfg.enabled and item ~= nil and available ~= 0,
        item and item.weight or 0,
        available
    )
end

function set_break_obstacles(enabled, cost, max_breaks)
    break_cfg.enabled = enabled and true or false
    break_cfg.cost = cost or 8
    break_cfg.left = normalize_limit(max_breaks)
end

function set_place_block(block_ref, weight, count)
    local id = to_block_id(block_ref)
    weight = weight or 6
    if weight < 0 then
        place_stock[id] = nil
        return
    end
    place_stock[id] = {
        weight = math.floor(weight), count = normalize_limit(count)
    }
end

function remove_place_block(block_ref)
    place_stock[to_block_id(block_ref)] = nil
end

function clear_place_blocks()
    place_stock = {}
end

function set_place_blocks(enabled, cost, max_places, block_name)
    place_cfg.enabled = enabled and true or false
    place_cfg.left = normalize_limit(max_places)
    if block_name then
        set_place_block(block_name, cost)
    end
end

function set_break_weight(block_ref, weight)
    pathfinding.set_break_weight(agent, to_block_id(block_ref), weight)
end

function remove_break_weight(block_ref)
    return pathfinding.remove_break_weight(agent, to_block_id(block_ref))
end

function clear_break_weights()
    pathfinding.clear_break_weights(agent)
end

function set_drop_limit(block_ref, limit)
    pathfinding.set_drop_limit(
        agent, to_block_id(block_ref), normalize_limit(limit)
    )
end

function remove_drop_limit(block_ref)
    if pathfinding.remove_drop_limit then
        return pathfinding.remove_drop_limit(agent, to_block_id(block_ref))
    end
end

function clear_drop_limits()
    if pathfinding.clear_drop_limits then
        pathfinding.clear_drop_limits(agent)
    end
end

function get_breaks_left() return break_cfg.left end
function get_places_left() return place_cfg.left end

function get_block_count(block_ref)
    local item = place_stock[to_block_id(block_ref)]
    return item and item.count or 0
end

-- ---------------------------------------------------------------------------

function is_at_target(tol)
    if not target then
        return false
    end
    local tx = math.floor(target[1]) + 0.5
    local tz = math.floor(target[3]) + 0.5
    local pos = tsf:get_pos()
    local dx = tx - pos[1]
    local dz = tz - pos[3]
    local eps = tol or 0.22
    return (dx * dx + dz * dz) <= (eps * eps)
end

function set_target(new_target)
    target = new_target
end

function set_jump_height(height)
    jump_height = height
    pathfinding.set_jump_height(agent, math.floor(height + 1e-3))
end

function set_width(width)
    pathfinding.set_width(agent, width)
end

function set_height(height)
    mob_height = height
    pathfinding.set_height(agent, math.ceil(height - 1e-3))
end

function set_max_visited(max_visited)
    pathfinding.set_max_visited(agent, max_visited)
end

function get_target()
    return target
end

function get_route()
    return route
end

function reset_route()
    route = nil
    pending_route = nil
    active_task = nil
    started = false
end

local refresh_internal = 100
local frameid = math.random(0, refresh_internal)

function set_refresh_interval(interval)
    refresh_internal = interval
end

function refresh_route(force_cancel)
    if force_cancel then
        active_task = nil
        route = nil
    end
    pending_route = nil
    started = false
    frameid = 1
end

function force_refresh(force_cancel)
    refresh_route(force_cancel)
end

local function attach_node_actions(r)
    if not r or not r.actions then
        return r
    end
    for i = 1, #r do
        local node = r[i]
        if type(node) == "table" and r.actions[i] then
            node._actions = r.actions[i]
        end
    end
    return r
end

local function is_valid_block_pos(p)
    return type(p) == "table" and
        type(p[1]) == "number" and
        type(p[2]) == "number" and
        type(p[3]) == "number"
end

local function pos_within_reach(p)
    local pos = tsf:get_pos()
    local dx = pos[1] - (p[1] + 0.5)
    local dy = pos[2] - p[2]
    local dz = pos[3] - (p[3] + 0.5)
    return dx * dx + dy * dy + dz * dz <= ACTION_REACH_SQ
end

local function pos_aligned_with_waypoint(p)
    if not route or #route == 0 then
        return true
    end
    local wp = route[#route]
    local pos = tsf:get_pos()
    local wx = (wp[1] + 0.5) - pos[1]
    local wz = (wp[3] + 0.5) - pos[3]
    local wlen2 = wx * wx + wz * wz
    if wlen2 < 0.04 then
        return true
    end
    local px = (p[1] + 0.5) - pos[1]
    local pz = (p[3] + 0.5) - pos[3]
    return (px * wx + pz * wz) >= -0.25 * wlen2
end

local function top_actions()
    if not route or #route == 0 then
        return nil
    end
    local node = route[#route]
    local a = node and (node._actions or (route.actions and route.actions[#route]))
    if not a then
        return nil
    end
    if (not a.breaks or #a.breaks == 0) and (not a.places or #a.places == 0) then
        node._actions = nil
        if route.actions then
            route.actions[#route] = nil
        end
        return nil
    end
    return a
end

function is_busy()
    if active_task then
        return true
    end
    if not top_actions() then
        return false
    end
    local node = route[#route]
    local pos = tsf:get_pos()
    local dx = pos[1] - (node[1] + 0.5)
    local dy = pos[2] - node[2]
    local dz = pos[3] - (node[3] + 0.5)
    return dx * dx + dy * dy + dz * dz <= ACTION_REACH_SQ
end

local function mob_in_column(p)
    local pos = tsf:get_pos()
    return math.floor(pos[1]) == p[1] and math.floor(pos[3]) == p[3]
end

local function center_mob(column_x, column_z)
    local pos = tsf:get_pos()
    local dx = column_x + 0.5 - pos[1]
    local dz = column_z + 0.5 - pos[3]
    local vel = body:get_vel()
    if math.abs(dx) <= CENTER_TOL and math.abs(dz) <= CENTER_TOL then
        if vel[1] ~= 0 or vel[3] ~= 0 then
            body:set_vel({0, vel[2], 0})
        end
        return true
    end
    tsf:set_pos({pos[1] + dx * CENTER_LERP, pos[2], pos[3] + dz * CENTER_LERP})
    body:set_vel({0, vel[2], 0})
    return false
end

local function ready_to_place(p)
    if not mob_in_column(p) then
        jump_state = nil
        return true
    end
    local pos = tsf:get_pos()
    if not jump_state then
        if not body:is_grounded() then
            return false
        end
        if not center_mob(p[1], p[3]) then
            return false
        end
        if jump_height < 1 then
            print("pathfinding: jump height < 1, cannot build upward")
            route = nil
            return false
        end
        if jump_tries >= MAX_JUMP_TRIES then
            jump_tries = 0
            route = nil
            print("pathfinding: pillar jump failed, route dropped")
            return false
        end
        jump_tries = jump_tries + 1
        jump_state = {base_y = pos[2], frames = 0, max_rise = 0}
        body:set_vel({0, jump_speed(), 0})
        return false
    end
    jump_state.frames = jump_state.frames + 1
    center_mob(p[1], p[3])
    pos = tsf:get_pos()
    local rise = pos[2] - jump_state.base_y
    jump_state.max_rise = math.max(jump_state.max_rise, rise)
    if rise >= RISE_TO_PLACE then
        jump_state = nil
        jump_tries = 0
        return true
    end
    local vel = body:get_vel()
    if (jump_state.frames > 3 and vel[2] <= 0.05) or
        jump_state.frames > JUMP_TIMEOUT then
        local reached = math.max(jump_state.max_rise, 0.2)
        local factor = math.min(1.25, math.sqrt(PILLAR_APEX / reached))
        speed_scale = math.min(MAX_SPEED_SCALE, speed_scale * factor)
        jump_state = nil
    end
    return false
end

local function finish_task(task, ok)
    if active_task == task then
        active_task = nil
    end
    local action_completed = false
    if ok ~= false then
        if task.kind == "break" then
            action_completed = true
            if task.actions and task.actions.breaks and task.actions.breaks[1] == task.pos then
                table.remove(task.actions.breaks, 1)
            end
            if break_cfg.left > 0 then
                break_cfg.left = break_cfg.left - 1
            end
        elseif task.kind == "place" then
            action_completed = true
            if task.actions and task.actions.places and task.actions.places[1] == task.pos then
                table.remove(task.actions.places, 1)
            end
            if task.item and task.item.count > 0 then
                task.item.count = task.item.count - 1
            end
            if place_cfg.left > 0 then
                place_cfg.left = place_cfg.left - 1
            end
        end
        if route and #route > 0 then
            local node = route[#route]
            local a = node and (node._actions or (route.actions and route.actions[#route]))
            if a and (#(a.breaks or {}) == 0) and (#(a.places or {}) == 0) then
                node._actions = nil
                if route.actions then
                    route.actions[#route] = nil
                end
            end
        end
    end
    action_timer = ACTION_DELAY
    if action_completed then
        local still_has_node_actions = top_actions() ~= nil
        if not still_has_node_actions then
            refresh_route(false)
        end
    end
end

local function step_task(task)
    local co = task.co
    if type(co) ~= "thread" then
        finish_task(task, co ~= false)
        return
    end
    if coroutine.status(co) == "dead" then
        finish_task(task, task.last_ok)
        return
    end
    local ok, res = coroutine.resume(co)
    if not ok then
        finish_task(task, false)
        return
    end
    if coroutine.status(co) == "dead" then
        finish_task(task, res ~= false)
    else
        task.last_ok = (res ~= false)
    end
end

local function start_task(kind, actions, pos, item, call_fn, ctx)
    local task = {
        kind = kind,
        actions = actions,
        pos = pos,
        item = item,
        co = nil,
        last_ok = true,
    }
    active_task = task
    local ret = call_fn(ctx)
    if type(ret) == "thread" then
        task.co = ret
        step_task(task)
    else
        finish_task(task, ret ~= false)
    end
end

local function run_actions()
    if active_task then
        step_task(active_task)
        return
    end
    if not is_busy() then
        jump_state = nil
        return
    end
    if action_timer > 0 then
        action_timer = action_timer - 1
        return
    end

    local actions = top_actions()
    if not actions then
        return
    end

    local pos = actions.breaks and actions.breaks[1]
    if pos then
        if not is_valid_block_pos(pos) or not pos_within_reach(pos) then
            table.remove(actions.breaks, 1)
            top_actions()
            return
        end
        if mob_in_column(pos) and not center_mob(pos[1], pos[3]) then
            return
        end
        start_task("break", actions, pos, nil, function(ctx)
            return break_fn(pos[1], pos[2], pos[3], ctx)
        end, {
            entity = entity,
            node = route[#route],
            mode = "break",
        })
    else
        pos = actions.places and actions.places[1]
        if pos then
            if not is_valid_block_pos(pos) or
                not pos_within_reach(pos) or
                not pos_aligned_with_waypoint(pos) then
                table.remove(actions.places, 1)
                top_actions()
                return
            end
            local id, item = best_place_block()
            if not id or place_cfg.left == 0 then
                route = nil
                jump_state = nil
                return
            end
            if not ready_to_place(pos) then
                return
            end
            local mode = mob_in_column(pos) and "pillar" or "bridge"
            if mode == "pillar" then
                local cur_y = tsf:get_pos()[2]
                if not mob_in_column(pos) or pos[2] > math.floor(cur_y + 0.15) then
                    return
                end
            end
            start_task("place", actions, pos, item, function(ctx)
                return place_fn(pos[1], pos[2], pos[3], id, ctx)
            end, {
                entity = entity,
                node = route[#route],
                mode = mode,
                stock = item,
            })
        end
    end
end

local function is_drop_node(waypoint, pos)
    return waypoint[2] < math.floor(pos[2] + 1e-3)
end

function next_waypoint()
    if not route or #route == 0 then
        return
    end
    if is_busy() then
        return
    end
    local waypoint = route[#route]
    local pos = tsf:get_pos()
    local cx = (waypoint[1] + 0.5) - pos[1]
    local cz = (waypoint[3] + 0.5) - pos[3]
    local dst = math.sqrt(cx * cx + cz * cz)

    local drop_pending = is_drop_node(waypoint, pos) and
        pos[2] > waypoint[2] + 0.5

    -- На финальном узле берём меньший допуск, чтобы моб дошёл ближе к центру
    local reach_tol = (#route == 1) and 0.35 or 0.85

    if body:is_grounded() and dst < reach_tol and not top_actions() and not drop_pending then
        table.remove(route, #route)
    end
    if is_busy() then
        return
    end
    return route[#route]
end

local function is_passed(waypoint, next_point, pos)
    if is_drop_node(waypoint, pos) and pos[2] > waypoint[2] + 0.5 then
        return false
    end
    local wx, wz = waypoint[1] + 0.5, waypoint[3] + 0.5
    local dx, dz = pos[1] - wx, pos[3] - wz
    if dx * dx + dz * dz > 2.25 then
        return false
    end
    return dx * (next_point[1] + 0.5 - wx) + dz * (next_point[3] + 0.5 - wz) > 0
end

local function drop_passed_waypoints(new_route)
    table.remove(new_route, #new_route)
    local pos = tsf:get_pos()
    while #new_route >= 2 do
        local node = new_route[#new_route]
        local has_actions = node and (node._actions or (new_route.actions and new_route.actions[#new_route]))
        if not has_actions and is_passed(node, new_route[#new_route - 1], pos) then
            table.remove(new_route, #new_route)
        else
            break
        end
    end
    return new_route
end

local function make_aligned_start_pos()
    local pos = tsf:get_pos()
    return {
        math.floor(pos[1]) + 0.5,
        math.floor(pos[2] + 1e-3),
        math.floor(pos[3]) + 0.5,
    }
end

function on_update()
    run_actions()

    if pending_route and body:is_grounded() and not is_busy() then
        route = drop_passed_waypoints(attach_node_actions(pending_route))
        pending_route = nil
    end

    if not started then
        frameid = frameid + 1
        if body:is_grounded() then
            if not active_task and target and not is_at_target() and
                (frameid % refresh_internal == 1 or not route) then
                apply_build_settings()
                pathfinding.make_route_async(agent, make_aligned_start_pos(), target)
                started = true
            end
        end
    else
        local new_route = pathfinding.pull_route(agent)
        if new_route then
            if body:is_grounded() and not is_busy() then
                route = drop_passed_waypoints(attach_node_actions(new_route))
            else
                pending_route = new_route
            end
            started = false
        end
    end
end

function on_despawn()
    pathfinding.remove_agent(agent)
end
