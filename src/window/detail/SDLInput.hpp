#pragma once

#include "window/Window.hpp"
#include "window/input.hpp"

class SDLWindow;

class SDLInput final : public Input {
public:
    inline static constexpr short MOUSE_KEYS_OFFSET = 512;
    inline static constexpr short KEYS_BUFFER_SIZE =
        MOUSE_KEYS_OFFSET + std::size(MOUSECODES_ALL);

    SDLInput(SDLWindow& window);

    void pollEvents(bool waitForRefresh) override;

    const char* getClipboardText() const override;
    void setClipboardText(const char* str) override;

    void startTextInput() override;
    void stopTextInput() override;

    int getScroll() override;

    bool pressed(Keycode keycode) const override;
    bool jpressed(Keycode keycode) const override;

    bool clicked(Mousecode mousecode) const override;
    bool jclicked(Mousecode mousecode) const override;

    void simulateKey(Keycode key, bool pressed) override;
    void simulateClick(int button, bool pressed) override;
    void simulateCursorPos(double xpos, double ypos) override;
    void simulateCodepoint(uint codepoint) override;

    CursorState getCursor() const override;

    bool isCursorLocked() const override;
    void toggleCursor() override;

    Bindings& getBindings() override;

    const Bindings& getBindings() const override;

    ObserverHandler addKeyCallback(Keycode key, InputCallback callback) override;
    ObserverHandler addMouseCallback(Mousecode button, InputCallback callback) override;

    const std::vector<Keycode>& getPressedKeys() const override;
    const std::vector<std::uint32_t>& getCodepoints() const override;

private:
    glm::vec2 delta;
    glm::vec2 cursor;
    std::int32_t scroll = 0;
    std::uint32_t currentFrame = 0;
    std::uint32_t frames[KEYS_BUFFER_SIZE] {};
    bool keys[KEYS_BUFFER_SIZE] {};
    bool cursorLocked = false;
    bool cursorDrag = false;
    Bindings bindings;
    std::vector<std::uint32_t> codepoints;
    std::vector<Keycode> pressedKeys;
    std::unordered_map<Keycode, util::HandlersList<>> keyCallbacks;

    SDLWindow& window;
};