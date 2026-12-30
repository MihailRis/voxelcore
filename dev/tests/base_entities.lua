local util = require "core:tests_util"

-- Create world and prepare settings
util.create_demo_world("core:default")
app.set_setting("chunks.load-distance", 3)
app.set_setting("chunks.load-speed", 1)

local base_util = require "base:util"

-- Create player
local pid = player.create("Xerxes")
player.set_spawnpoint(pid, 0, 100, 0)
player.set_pos(pid, 0, 100, 0)

-- Wait for chunk to load
app.sleep_until(function () return block.get(0, 0, 0) ~= -1 end)

-- Place a falling block
block.place(0, 2, 0, block.index("base:sand"), 0, pid)
app.tick()

-- Check if the block is falling
assert(block.get(0, 2, 0) == 0)

-- Wait for the block to fall
app.sleep_until(function () return block.get(0, 1, 0) == block.index("base:sand") end, 100)

local drop = base_util.drop({player.get_pos(pid)}, item.index("base:bazalt_breaker"), 11)
assert(drop ~= nil)
assert(drop.rigidbody ~= nil)

-- The scaled hitbox spans [-2, 2] x [99, 101] x [-1, 1].
drop.transform:set_pos({0, 100, 0})
drop.rigidbody:set_size({2, 2, 2})
drop.transform:set_size({2, 1, 1})
local function found(uids)
    for _, uid in ipairs(uids) do
        if uid == drop:get_uid() then return true end
    end
    return false
end

local box = entities.get_all_in_box
local sphere = entities.get_all_in_radius
local center = {0, 100, 0}
local corner = {2, 99, -1}
local size = {1, 2, 2}
assert(not found(box(corner, size)))
assert(found(box(corner, size, "intersects")))
assert(not found(box(corner, size, "contained")))
assert(found(box({-2, 99, -1}, {4, 2, 2}, "contained")))
assert(not found(box({3, 99, -1}, size, "intersects")))
assert(found(box(center, size, "position")))
assert(not found(box({-1, 99, -1}, size)))

assert(found(sphere(center, 0)))
assert(not found(sphere({3, 100, 0}, 1)))
assert(found(sphere({3, 100, 0}, 1, "intersects")))
assert(not found(sphere({3, 102, 0}, 1, "intersects")))
assert(not found(sphere(center, 2, "contained")))
assert(found(sphere(center, 2.5, "contained")))
assert(not pcall(sphere, center, 1, "invalid"))
