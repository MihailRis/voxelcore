local flow_queue = {}
local drain_queue = {}
local offsets = {{-1, 0}, {0, -1}, {1, 0}, {0, 1}}
local id = block.index("base:water")
local max_level = 15
local tickid = 0

local function is_good_for_water(x, y, z)
    local bid = block.get(x, y, z)
    return block.is_replaceable_at(x, y, z) and bid ~= id
end

local function level2bits(level)
    return max_level - level
end

local function compose_flow_bits(level)
    return bit.bor(level2bits(level), 0x10)
end

local function get_level(x, y, z)
    return level2bits(block.get_user_bits(x, y, z, 0, 4))
end

local function is_flowing(x, y, z)
    return block.get(x, y, z) == id and block.get_user_bits(x, y, z, 4, 1) == 1
end

local function can_flow_into(x, y, z, level)
    return is_good_for_water(x, y, z)
        or is_flowing(x, y, z) and get_level(x, y, z) < level
end

local function get_supply(x, y, z)
    if block.get(x, y + 1, z) == id then
        return max_level, false
    end
    local supply = -1
    local has_unloaded = false
    for _, offset in ipairs(offsets) do
        local nx, nz = x + offset[1], z + offset[2]
        local bid = block.get(nx, y, nz)
        if bid == -1 then
            has_unloaded = true
        elseif bid == id and not block.is_replaceable_at(nx, y - 1, nz) then
            supply = math.max(supply, get_level(nx, y, nz) - 1)
        end
    end
    return supply, has_unloaded
end

local function should_drain(x, y, z)
    if not is_flowing(x, y, z) then
        return false
    end
    local supply, has_unloaded = get_supply(x, y, z)
    return not has_unloaded and supply < get_level(x, y, z)
end

local function check_drain(x, y, z)
    if should_drain(x, y, z) then
        table.insert(drain_queue, {x, y, z})
        return true
    end
    return false
end

local function spread(x, y, z)
    local level = get_level(x, y, z)
    if can_flow_into(x, y - 1, z, max_level) then
        table.insert(flow_queue, {x, y - 1, z})
    elseif level > 0 and not block.is_replaceable_at(x, y - 1, z) then
        for _, offset in ipairs(offsets) do
            local nx, nz = x + offset[1], z + offset[2]
            if can_flow_into(nx, y, nz, level - 1) then
                table.insert(flow_queue, {nx, y, nz})
            end
        end
    end
end

function on_placed(x, y, z)
    spread(x, y, z)
end

function on_update(x, y, z)
    if check_drain(x, y, z) then
        return
    end
    if block.is_replaceable_at(x, y - 1, z) then
        for _, offset in ipairs(offsets) do
            check_drain(x + offset[1], y, z + offset[2])
        end
    end
    spread(x, y, z)
end

function on_blocks_tick()
    tickid = tickid + 1
    if tickid % 5 ~= 0 then
        return
    end

    local drains, flows = drain_queue, flow_queue
    drain_queue, flow_queue = {}, {}

    for _, pos in ipairs(drains) do
        local x, y, z = pos[1], pos[2], pos[3]
        if should_drain(x, y, z) then
            block.set(x, y, z, 0, 0)
        end
    end

    for _, pos in ipairs(flows) do
        local x, y, z = pos[1], pos[2], pos[3]
        local level = get_supply(x, y, z)
        if level >= 0 and can_flow_into(x, y, z, level) then
            block.set(x, y, z, id,
                block.compose_state({0, 0, compose_flow_bits(level)}))
            spread(x, y, z)
        end
    end
end
