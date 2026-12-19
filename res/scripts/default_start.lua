if vc.is_client() then
    app.tick()
    app.sleep_until(function () return gui.root.root.exists end)
end
app.tick()
