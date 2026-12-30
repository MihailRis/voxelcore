local name = "audio.night-mode"
local info = app.get_setting_info(name)
assert(info.min == 0 and info.max == 1 and info.def == 0)
local saved = app.get_setting(name)
for _, value in ipairs({0, 0.5, 1}) do
    app.set_setting(name, value)
    assert(app.get_setting(name) == value)
end
app.set_setting(name, saved)
