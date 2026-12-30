local util = require "core:tests_util"
util.create_demo_world()
local pack = "world:content/support_test"
file.mkdirs(pack .. "/blocks")
file.write(pack .. "/package.json", '{"id":"support_test","title":"Support test"}')
file.write(pack .. "/content.json", '{"blocks":["panel"]}')
file.write(pack .. "/blocks/panel.json", [[{
    "rotation": "pane", "grounded": true, "ground-direction": "-z"
}]])
app.reconfig_packs({"support_test"}, {})
app.tick()

local pid = player.create("Builder")
player.set_pos(pid, 4, 100, 4)
app.sleep_until(function() return block.get(4, 90, 4) ~= -1 end, 100)
local solid = block.index("base:dirt")
local panel = block.index("support_test:panel")
assert(panel > 0)

for rotation = 0, 3 do
    local x, _, z = block.get_Z(panel, rotation)
    block.set(4 - x, 90, 4 - z, solid, 0)
    block.set(4, 89, 4, solid, 0)
    block.set(4, 90, 4, panel, block.compose_state({rotation, 0, 0}))
    block.destruct(4, 89, 4, pid)
    assert(block.get(4, 90, 4) == panel, "floor should not support panel")
    block.destruct(4 - x, 90, 4 - z, pid)
    assert(block.get(4, 90, 4) == 0, "panel survived wall removal")
end
