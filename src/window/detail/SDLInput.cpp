#include "window/detail/SDLInput.hpp"

#include <SDL3/SDL.h>
#include <SDL3/SDL_clipboard.h>
#include <SDL3/SDL_events.h>
#include <SDL3/SDL_keyboard.h>
#include <SDL3/SDL_keycode.h>
#include <SDL3/SDL_mouse.h>
#include <SDL3/SDL_video.h>

#include <string>

#include "debug/Logger.hpp"
#include "util/stringutil.hpp"
#include "window/detail/SDLWindow.hpp"
#include "window/input.hpp"

SDLInput::SDLInput(SDLWindow& window) : window(window) {
    input_util::initialize();
}

void SDLInput::pollEvents(bool waitForRefresh) {
    delta.x = 0.0f;
    delta.y = 0.0f;
    scroll = 0;
    currentFrame++;
    codepoints.clear();
    pressedKeys.clear();

    std::string text {};
    uint size {};

    bool prevPressed = false;

    static SDL_Event event;
    while (SDL_PollEvent(&event)) {
        switch (event.type) {
            case SDL_EVENT_QUIT:
                window.setShouldClose(true);
                break;
            case SDL_EVENT_KEY_DOWN:
                prevPressed = keys[event.key.scancode];
                keys[event.key.scancode] = true;
                frames[event.key.scancode] = currentFrame;
                if (!prevPressed) {
                    const auto& callbacks = keyCallbacks.find(static_cast<Keycode>(event.key.scancode));
                    if (callbacks != keyCallbacks.end()) {
                        callbacks->second.notify();
                    }
                }
                pressedKeys.push_back(static_cast<Keycode>(event.key.scancode));
                break;
            case SDL_EVENT_KEY_UP:
                keys[event.key.scancode] = false;
                frames[event.key.scancode] = currentFrame;
                break;
            case SDL_EVENT_MOUSE_BUTTON_DOWN:
                prevPressed = keys[event.button.button + MOUSE_KEYS_OFFSET];
                keys[event.button.button + MOUSE_KEYS_OFFSET] = true;
                frames[event.button.button + MOUSE_KEYS_OFFSET] = currentFrame;
                if (!prevPressed) {
                    const auto& callbacks = keyCallbacks.find(static_cast<Keycode>(event.button.button + MOUSE_KEYS_OFFSET));
                    if (callbacks != keyCallbacks.end()) {
                        callbacks->second.notify();
                    }
                }
                break;
            case SDL_EVENT_MOUSE_BUTTON_UP:
                keys[event.button.button + MOUSE_KEYS_OFFSET] = false;
                frames[event.button.button + MOUSE_KEYS_OFFSET] = currentFrame;
                break;
            case SDL_EVENT_MOUSE_MOTION:
                if (cursorDrag) {
                    delta += glm::vec2 {event.motion.xrel, event.motion.yrel};
                } else {
                    cursorDrag = true;
                }
                cursor = {event.motion.x, event.motion.y};
                break;
            case SDL_EVENT_MOUSE_WHEEL:
                scroll += event.wheel.integer_y;
                break;
            case SDL_EVENT_WINDOW_RESIZED:
                window.setSize(event.window.data1, event.window.data2);
                break;
            case SDL_EVENT_TEXT_INPUT:
                text += event.text.text;
            default: break;
        }
    }
    if (!text.empty()) {
        codepoints.push_back(util::decode_utf8(size, text.c_str()));
    }

    for (auto& [_, binding] : bindings.getAll()) {
        if (!binding.enabled) {
            binding.state = false;
            continue;
        }
        binding.justChanged = false;

        bool newstate = false;
        switch (binding.type) {
            case InputType::KEYBOARD:
                newstate = pressed(static_cast<Keycode>(binding.code));
                break;
            case InputType::MOUSE:
                newstate = clicked(static_cast<Mousecode>(binding.code));
                break;
        }
        if (newstate) {
            if (!binding.state) {
                binding.state = true;
                binding.justChanged = true;
                binding.onactived.notify();
            }
        } else {
            if (binding.state) {
                binding.state = false;
                binding.justChanged = true;
            }
        }
    }
}

const char* SDLInput::getClipboardText() const {
    return SDL_GetClipboardText();
}

void SDLInput::setClipboardText(const char* text) {
    SDL_SetClipboardText(text);
}

void SDLInput::startTextInput() {
    SDL_StartTextInput(window.getSdlWindow());
}

void SDLInput::stopTextInput() {
    SDL_StopTextInput(window.getSdlWindow());
}

int SDLInput::getScroll() {
    return scroll;
}

bool SDLInput::pressed(Keycode key) const {
    int keycode = static_cast<int>(key);
    if (keycode < 0 || keycode >= KEYS_BUFFER_SIZE) {
        return false;
    }
    return keys[keycode];
}
bool SDLInput::jpressed(Keycode keycode) const {
    return pressed(keycode) &&
           frames[static_cast<int>(keycode)] == currentFrame;
}

bool SDLInput::clicked(Mousecode code) const {
    return pressed(
        static_cast<Keycode>(MOUSE_KEYS_OFFSET + static_cast<int>(code))
    );
}
bool SDLInput::jclicked(Mousecode code) const {
    return clicked(code) &&
           frames[static_cast<int>(code) + MOUSE_KEYS_OFFSET] == currentFrame;
}

void SDLInput::simulateKey(Keycode key, bool pressed)
{
    int keycode = static_cast<int>(key);

    SDL_Event event {};

    event.type = pressed ? SDL_EVENT_KEY_DOWN : SDL_EVENT_KEY_UP;
    event.key.timestamp = SDL_GetTicks();
    event.key.windowID = SDL_GetWindowID(window.getSdlWindow());
    event.key.which = 0;
    event.key.repeat = false;
    event.key.scancode = SDL_GetScancodeFromKey(keys[keycode], nullptr);
    event.key.key = static_cast<SDL_Keycode>(key);
    event.key.mod = SDL_GetModState();

    SDL_PushEvent(&event);
}

void SDLInput::simulateClick(int button, bool pressed)
{
    SDL_Event event {};

    event.type = pressed ? SDL_EVENT_MOUSE_BUTTON_DOWN : SDL_EVENT_MOUSE_BUTTON_UP;
    event.button.timestamp = SDL_GetTicks();
    event.button.windowID = SDL_GetWindowID(window.getSdlWindow());
    event.button.which = 0;
    event.button.button = static_cast<uint8_t>(button);
    event.button.down = pressed;
    event.button.clicks = 1;

    SDL_PushEvent(&event);
}

void SDLInput::simulateCursorPos(double xpos, double ypos)
{
    SDL_Event event{};

    event.type = SDL_EVENT_MOUSE_MOTION;
    event.motion.timestamp = SDL_GetTicks();
    event.motion.windowID = SDL_GetWindowID(window.getSdlWindow());
    event.motion.which = 0;
    event.motion.state = SDL_GetMouseState(nullptr, nullptr);
    event.motion.x = static_cast<float>(xpos);
    event.motion.y = static_cast<float>(ypos);

    float currentX, currentY;
    SDL_GetMouseState(&currentX, &currentY);

    event.motion.xrel = static_cast<float>(xpos) - currentX;
    event.motion.yrel = static_cast<float>(ypos) - currentY;

    SDL_PushEvent(&event);
}

void SDLInput::simulateCodepoint(uint codepoint)
{
    codepoints.push_back(codepoint);
}

CursorState SDLInput::getCursor() const {
    return {isCursorLocked(), cursor, delta};
}

bool SDLInput::isCursorLocked() const {
    return cursorLocked;
}

void SDLInput::toggleCursor() {
    cursorDrag = false;
    cursorLocked = !cursorLocked;
    SDL_SetWindowRelativeMouseMode(window.getSdlWindow(), cursorLocked);
}

Bindings& SDLInput::getBindings() {
    return bindings;
}

const Bindings& SDLInput::getBindings() const {
    return bindings;
}

ObserverHandler SDLInput::addKeyCallback(Keycode key, InputCallback callback) {
    return keyCallbacks[key].add(std::move(callback));
}

ObserverHandler SDLInput::addMouseCallback(Mousecode button, InputCallback callback) {
    return addKeyCallback(
            static_cast<Keycode>(MOUSE_KEYS_OFFSET + static_cast<int>(button)),
            std::move(callback)
        );
}

const std::vector<Keycode>& SDLInput::getPressedKeys() const {
    return pressedKeys;
}

const std::vector<std::uint32_t>& SDLInput::getCodepoints() const {
    return codepoints;
}
