do
    local response_received = false

    network.get("https://api.github.com/repos/MihailRis/voxelcore/releases/latest", function (s)
        print(json.parse(s).name)
        response_received = true
    end, function (code)
        print("respond with code", code)
        response_received = true
    end)

    app.sleep_until(function () return response_received end, nil, 5)
end

do
    local response_received = false

    network.get_binary("https://github.com/MihailRis/voxelcore/blob/main/res/textures/gui/block.png?raw=true", function (bytes)
        local expected = Canvas.decode(file.read_bytes("res:textures/gui/block.png"), "png")
        local fact = Canvas.decode(bytes, "png")
        asserts.equals(expected, fact)
        response_received = true
    end, function (code)
        print("respond with code", code)
        response_received = true
    end)

    app.sleep_until(function () return response_received end, nil, 5)
end
