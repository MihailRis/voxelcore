local util = require "core:tests_util"
util.create_demo_world()
app.set_setting("chunks.load-distance", 3)
local pid = player.create("Builder")
player.set_pos(pid, 8, 100, 8)
app.sleep_until(function() return block.get(8, 90, 8) ~= -1 end, 100)

local water = block.index("base:water")
local dirt = block.index("base:dirt")
-- Enclosed trough with a vertical drop and a seven-block run.
for x = 1, 12 do
    block.set(x, 89, 8, dirt)
    block.set(x, 90, 7, dirt)
    block.set(x, 90, 9, dirt)
end
block.set(1, 90, 8, dirt)
block.set(12, 90, 8, dirt)
block.place(2, 94, 8, water, 0, pid)
app.sleep_until(function() return block.get(9, 90, 8) == water end, 150)
assert(block.get(2, 90, 8) == water)
assert(block.get_user_bits(2, 90, 8, 0, 4) == 8)
assert(block.get_user_bits(9, 90, 8, 0, 4) == 7)
assert(block.get(10, 90, 8) == 0)
assert(block.get(3, 92, 8) == 0)
assert(block.get(2, 90, 7) == dirt)

block.place(4, 90, 8, dirt, 0, pid)
app.sleep_until(function() return block.get(5, 90, 8) == 0 end, 150)
assert(block.get(3, 90, 8) == water)
block.destruct(4, 90, 8, pid)
app.sleep_until(function() return block.get(9, 90, 8) == water end, 150)
block.destruct(2, 94, 8, pid)
app.sleep_until(function() return block.get(3, 90, 8) == 0 end, 150)
assert(block.get(2, 90, 8) == 0)

-- Resume a pending waterfall after a save, spanning a chunk boundary.
app.sleep_until(function() return block.get(19, 90, 8) ~= -1 end, 150)
for x = 13, 20 do
    block.set(x, 89, 8, dirt)
    block.set(x, 90, 7, dirt)
    block.set(x, 90, 9, dirt)
end
block.set(20, 90, 8, dirt)
block.place(14, 96, 8, water, 0, pid)
app.close_world(true)
app.open_world("demo")
local builder = player.create("Reload")
player.set_pos(builder, 14, 100, 8)
app.sleep_until(function() return block.get(19, 90, 8) == water end, 250)
assert(block.get(19, 90, 8) == water, "flow did not resume")
assert(block.get_user_bits(19, 90, 8, 0, 4) == 5)
block.destruct(14, 96, 8, builder)
app.sleep_until(function() return block.get(14, 90, 8) == 0 end, 150)
assert(block.get(14, 90, 8) == 0)

-- An opened drain diverts the stream down and dries the old run.
block.set(14, 88, 8, dirt)
block.set(14, 89, 7, dirt)
block.set(14, 89, 9, dirt)
block.set(13, 89, 8, dirt)
block.set(15, 89, 8, dirt)
block.place(14, 90, 8, water, 0, builder)
app.sleep_until(function() return block.get(19, 90, 8) == water end, 100)
assert(block.get(19, 90, 8) == water)
app.sleep(1)
block.destruct(14, 89, 8, builder)
app.sleep_until(function() return block.get(15, 90, 8) == 0 end, 100)
assert(block.get(14, 89, 8) == water)
assert(block.get(15, 90, 8) == 0, "orphaned branch")

-- Two sources on a flat surface share a pool. Removing either must
-- preserve the other and leave no permanent source where they met.
for x = 0, 20 do
    for z = 0, 16 do
        block.set(x, 109, z, dirt, 0, true)
    end
end
block.place(8, 110, 8, water, 0, builder)
block.place(12, 110, 8, water, 0, builder)
app.sleep_until(function() return block.get(10, 110, 13) == water end, 200)
app.sleep(1)
assert(block.get(10, 110, 14) == 0)
assert(block.get_user_bits(10, 110, 8, 0, 4) == 2)
block.destruct(8, 110, 8, builder)
app.sleep(2)
assert(block.get(1, 110, 8) == 0)
assert(block.get_user_bits(8, 110, 8, 0, 4) == 4)
block.destruct(12, 110, 8, builder)
app.sleep(2)
for x = 0, 20 do
    for z = 0, 16 do
        assert(block.get(x, 110, z) == 0, "pool did not drain")
    end
end
