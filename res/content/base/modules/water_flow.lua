-- Water keeps its block ID. The low four user bits distinguish sources
-- (including existing oceans), lateral distances 1..7 and falling columns.
local flow = {}
local SOURCE, RANGE, FALLING = 0, 7, 8
local BUDGET = 128
local CHUNK_SIZE = 16
local sides = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}}
local water, states
local queue, first, last, pending, waiting

local function key(x, y, z)
    return x .. ":" .. y .. ":" .. z
end

function flow.schedule(x, y, z)
    local id = key(x, y, z)
    if pending[id] then return end
    pending[id] = true
    last = last + 1
    queue[last] = {x, y, z}
end

-- Keep updates at unloaded borders dormant until the missing chunk arrives.
local function defer(x, y, z, missing_x, missing_z)
    local chunk = math.floor(missing_x / CHUNK_SIZE) .. ":" .. math.floor(missing_z / CHUNK_SIZE)
    waiting[chunk] = waiting[chunk] or {}
    waiting[chunk][key(x, y, z)] = {x, y, z}
end

function flow.resume(cx, cz)
    local chunk = cx .. ":" .. cz
    if not waiting[chunk] then return end
    for _, pos in pairs(waiting[chunk]) do
        flow.schedule(unpack(pos))
    end
    waiting[chunk] = nil
end

local function level(x, y, z)
    return block.get_user_bits(x, y, z, 0, 4)
end

-- Removing the floor changes horizontal supply even if this cell keeps
-- its own level. Wake its flowing neighbours as well as the cell itself.
function flow.changed(x, y, z)
    flow.schedule(x, y, z)
    for _, side in ipairs(sides) do
        local nx, nz = x + side[1], z + side[2]
        local id = block.get(nx, y, nz)
        if id == water and level(nx, y, nz) ~= SOURCE then
            flow.schedule(nx, y, nz)
        elseif id == -1 then
            defer(nx, y, nz, nx, nz)
        end
    end
end

local function can_spread(x, y, z)
    if y == 0 then return true end
    local below = block.get(x, y - 1, z)
    return below > 0 and (below ~= water or level(x, y - 1, z) == SOURCE)
end

-- Recompute supply instead of treating newly created cells as sources.
-- Unsupported loops weaken by one level per step and eventually dry out.
local function supply(x, y, z)
    if block.get(x, y + 1, z) == water then return FALLING end
    local best = RANGE + 1
    local unknown = false
    for _, side in ipairs(sides) do
        local nx, nz = x + side[1], z + side[2]
        local id = block.get(nx, y, nz)
        if id == -1 then
            defer(x, y, z, nx, nz)
            unknown = true
        elseif id == water and can_spread(nx, y, nz) then
            local distance = level(nx, y, nz)
            if distance == FALLING then distance = 0 end
            best = math.min(best, distance + 1)
        end
    end
    if best <= RANGE then return best end
    if unknown then return nil end
    return -1
end

local function fill(x, y, z, distance)
    block.set(x, y, z, water, states[distance])
    flow.schedule(x, y, z)
end

local function update(x, y, z)
    local id = block.get(x, y, z)
    if id == -1 then
        defer(x, y, z, x, z)
        return
    end
    if id ~= water then return end

    local distance = level(x, y, z)
    if distance ~= SOURCE then
        local new = supply(x, y, z)
        if not new then return end
        if new < 0 then
            block.set(x, y, z, 0, 0)
            return
        end
        if new ~= distance then
            fill(x, y, z, new)
            return
        end
    end

    if y > 0 and block.get(x, y - 1, z) == 0 then
        fill(x, y - 1, z, FALLING)
        return
    end
    if not can_spread(x, y, z) then return end
    if distance == FALLING then distance = 0 end
    if distance >= RANGE then return end
    for _, side in ipairs(sides) do
        local nx, nz = x + side[1], z + side[2]
        local target = block.get(nx, y, nz)
        if target == 0 then
            fill(nx, y, nz, distance + 1)
        elseif target == -1 then
            defer(x, y, z, nx, nz)
        end
    end
end

function flow.tick()
    -- New work waits for the next tick, even when the budget is not exhausted.
    local stop = math.min(last, first + BUDGET - 1)
    while first <= stop do
        local pos = queue[first]
        queue[first] = nil
        first = first + 1
        pending[key(unpack(pos))] = nil
        update(unpack(pos))
    end
    if first > last then first, last = 1, 0 end
end

local function path()
    return pack.data_file("base", "water-flow.json")
end

function flow.open()
    water = block.index("base:water")
    queue, first, last, pending, waiting = {}, 1, 0, {}, {}
    states = {}
    for i = 1, FALLING do
        states[i] = block.compose_state({0, 0, i})
    end
    local filename = path()
    if not file.exists(filename) then return end
    local ok, positions = pcall(json.parse, file.read(filename))
    if not ok or type(positions) ~= "table" then
        debug.warning("Ignoring invalid water flow queue")
        return
    end
    for _, pos in ipairs(positions) do
        if type(pos) == "table" and #pos == 3 and type(pos[1]) == "number"
            and type(pos[2]) == "number" and type(pos[3]) == "number" then
            flow.schedule(unpack(pos))
        end
    end
end

function flow.save()
    local positions = {}
    for i = first, last do positions[#positions + 1] = queue[i] end
    for _, chunk in pairs(waiting) do
        for _, pos in pairs(chunk) do positions[#positions + 1] = pos end
    end
    if #positions > 0 then
        file.write(path(), json.tostring(positions))
    elseif file.exists(path()) then
        file.remove(path())
    end
end

return flow
