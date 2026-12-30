local flow = require "base:water_flow"

function on_placed(x, y, z)
    flow.schedule(x, y, z)
end

function on_update(x, y, z)
    flow.changed(x, y, z)
end
