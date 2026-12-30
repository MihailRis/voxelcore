-- Run with --debug-events to exercise the opt-in history.
local events, cursor = debug.events(0, 256)
if not events then
    debug.log("events disabled")
    assert(debug.events() == nil)
    return
end
while #events > 0 do
    events, cursor = debug.events(cursor, 256)
end
debug.log("first event")
debug.warning("second event")
local first, next_id, lost = debug.events(cursor, 1, "log")
assert(#first == 1 and lost == 0 and first[1].id == next_id)
assert(first[1].source == "lua-debug" and first[1].message == "first event")
local second, last_id = debug.events(next_id, 1)
assert(second[1].level == "warning" and second[1].time_us >= first[1].time_us)
local replay = debug.events(cursor, 2)
assert(#replay == 2 and replay[2].id == last_id)
local audio, skipped = debug.events(cursor, 2, "audio")
assert(#audio == 0 and skipped == last_id)
assert(not pcall(debug.events, 0, 257))
assert(not pcall(debug.events, -1))
assert(not pcall(debug.events, 0, 1, "invalid"))
