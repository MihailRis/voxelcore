local queue = {}
local offsets = {{-1, 0}, {0, -1}, {1, 0}, {0, 1}}
local id = block.index("base:water")
local max_level = 15
local tickid = 0

local function is_good_for_water(x, y, z)
    local bid = block.get(x, y, z)
    return block.is_replaceable_at(x, y, z) and bid ~= id
end

local function update_water(x, y, z, level)
    if is_good_for_water(x, y-1, z) then
        table.insert(queue, {x, y-1, z, max_level})
    elseif level > 0 then
        for i, offset in ipairs(offsets) do
            if is_good_for_water(x + offset[1], y, z + offset[2])
                and not block.is_replaceable_at(x, y - 1, z) then
                table.insert(queue, {x + offset[1], y, z + offset[2], level - 1})
            end
        end
    end
end

local function level2bits(level)
    return max_level - level
end

function on_placed(x, y, z)
    update_water(x, y, z, max_level)
end

local function get_level(x, y, z)
    return level2bits(block.get_user_bits(x, y, z, 0, 4))
end

local function compose_flow_bits(level)
    return bit.bor(level2bits(level), 0x10)
end

function on_update(x, y, z)
    update_water(x, y, z, get_level(x, y, z) - 1)
end

function on_blocks_tick()
    tickid = tickid + 1
    if tickid % 5 ~= 0 then
        return
    end

    local prevqueue = queue
    queue = {}
    for i, entry in ipairs(prevqueue) do
        if is_good_for_water(entry[1], entry[2], entry[3]) then
            block.set(entry[1], entry[2], entry[3], id,
                block.compose_state({0, 0, compose_flow_bits(entry[4])}))
            update_water(entry[1], entry[2], entry[3], entry[4])
        end
    end
end
