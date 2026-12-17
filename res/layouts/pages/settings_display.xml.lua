local tostring_overrides = {}
tostring_overrides["display.framerate"] = function(x)
    if x == -1 then
        return gui.str("V-Sync")
    elseif x == 0 then
        return gui.str("Unlimited")
    else
        return tostring(x)
    end
end

function create_trackbar_setting(id, name, step, postfix, tooltip, changeonrelease)
    local info = app.get_setting_info(id)
    postfix = postfix or ""
    tooltip = tooltip or ""
    changeonrelease = changeonrelease or ""
    document.root:add(gui.template("track_setting", {
        id=id,
        name=gui.str(name, "settings"),
        value=app.get_setting(id),
        min=info.min,
        max=info.max,
        step=step,
        postfix=postfix,
        tooltip=tooltip,
        changeonrelease=changeonrelease
    }))
    update_trackbar_label(app.get_setting(id), id, name, postfix)
end

function update_trackbar_label(x, id, name, postfix)
    local str
    local func = tostring_overrides[id]
    if func then
        str = func(x)
    else
        str = app.str_setting(id)
    end
    -- updating label
    document[id..".L"].text = string.format(
        "%s: %s%s",
        gui.str(name, "settings"),
        str,
        postfix
    )
end

function create_checkbox(id, name, tooltip)
    tooltip = tooltip or ''
    document.root:add(string.format(
        "<checkbox consumer='function(x) app.set_setting(\"%s\", x) end' checked='%s' tooltip='%s'>%s</checkbox>",
        id, app.str_setting(id), gui.str(tooltip, "settings"), gui.str(name, "settings")
    ))
end


function on_open()
    create_trackbar_setting("camera.fov", "FOV", 1, "°")
    create_trackbar_setting("display.framerate", "Framerate", 1, "", "", true)

    document.root:add(string.format(
        "<select context='settings' onselect='function(opt) app.set_setting(\"display.window-mode\", tonumber(opt)) end' selected='%s'>"..
            "<option value='0'>@Windowed</option>"..
            "<option value='1'>@Fullscreen</option>"..
            "<option value='2'>@Borderless</option>"..
        "</select>", app.get_setting("display.window-mode"))
    )

    document.root:add(string.format(
        "<label>%s (%s)</label>",
        gui.str("Renderer", "settings"),
        gui.str("Restart required", "settings")
    ))
    document.root:add(string.format(
        "<select context='settings' onselect='function(opt) app.set_setting(\"display.renderer\", opt) end' selected='%s'>"..
            "<option value='opengl'>OpenGL</option>"..
            "<option value='vulkan'>Vulkan</option>"..
            "<option value='direct3d12'>DirectX 12</option>"..
        "</select>", app.get_setting("display.renderer"))
    )

    create_checkbox("camera.shaking", "Camera Shaking")
    create_checkbox("camera.inertia", "Camera Inertia")
    create_checkbox("camera.fov-effects", "Camera FOV Effects")
    create_checkbox("display.limit-fps-iconified", "Limit Background FPS")
    create_trackbar_setting("graphics.gamma", "Gamma", 0.05, "", "graphics.gamma.tooltip")
end
