local util = require "core:tests_util"

util.create_demo_world("core:default")
app.set_setting("chunks.load-distance", 3)
app.set_setting("chunks.load-speed", 1)

local pid = player.create("Xerxes")
player.set_spawnpoint(pid, 0, 100, 0)
player.set_pos(pid, 0, 100, 0)
app.sleep_until(function() return block.get(0, 0, 0) ~= -1 end)

local loaded_data = world.get_chunk_data(0, 0)
assert(loaded_data ~= nil and #loaded_data > 0, "loaded chunk data missing")
assert(world.set_chunk_data(0, 0, loaded_data), "setting loaded chunk data failed")

world.save_chunk_data(100, 100, loaded_data)
local saved_data = world.get_chunk_data(100, 100)
assert(saved_data ~= nil and #saved_data > 0, "saved chunk data missing")
assert(world.set_chunk_data(0, 0, saved_data), "setting region chunk data failed")

local roundtrip_data = world.get_chunk_data(0, 0)
assert(roundtrip_data ~= nil and #roundtrip_data > 0, "chunk data roundtrip failed")

app.close_world(true)
app.delete_world("demo")
