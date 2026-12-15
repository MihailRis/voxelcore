#include "input.hpp"

#include "debug/Logger.hpp"
#include "util/stringutil.hpp"
#include "data/dv.hpp"
#include "detail/sdl_keycodes.hpp"

#include <SDL3/SDL_keyboard.h>
#include <SDL3/SDL_stdinc.h>

#include <unordered_map>

static debug::Logger logger("input");

template <typename T>
static constexpr int to_int(T code) {
    return static_cast<int>(code);
}

static std::unordered_map<std::string, int> keycodes {
    {"enter", to_int(Keycode::ENTER)},
    {"space", to_int(Keycode::SPACE)},
    {"backspace", to_int(Keycode::BACKSPACE)},
    {"caps-lock", to_int(Keycode::CAPS_LOCK)},
    {"escape", to_int(Keycode::ESCAPE)},
    {"delete", to_int(Keycode::DELETE)},
    {"home", to_int(Keycode::HOME)},
    {"end", to_int(Keycode::END)},
    {"tab", to_int(Keycode::TAB)},
    {"insert", to_int(Keycode::INSERT)},
    {"page-down", to_int(Keycode::PAGE_DOWN)},
    {"page-up", to_int(Keycode::PAGE_UP)},
    {"left-shift", to_int(Keycode::LEFT_SHIFT)},
    {"right-shift", to_int(Keycode::RIGHT_SHIFT)},
    {"left-ctrl", to_int(Keycode::LEFT_CONTROL)},
    {"right-ctrl", to_int(Keycode::RIGHT_CONTROL)},
    {"left-alt", to_int(Keycode::LEFT_ALT)},
    {"right-alt", to_int(Keycode::RIGHT_ALT)},
    {"left-super", to_int(Keycode::LEFT_SUPER)},
    {"right-super", to_int(Keycode::RIGHT_SUPER)},
    {"grave-accent", to_int(Keycode::GRAVE_ACCENT)},
    {"minus", to_int(Keycode::MINUS)},
    {"equal", to_int(Keycode::EQUAL)},
    {"left-bracket", to_int(Keycode::LEFT_BRACKET)},
    {"right-bracket", to_int(Keycode::RIGHT_BRACKET)},
    {"backslash", to_int(Keycode::BACKSLASH)},
    {"semicolon", to_int(Keycode::SEMICOLON)},
    {"apostrophe", to_int(Keycode::APOSTROPHE)},
    {"comma", to_int(Keycode::COMMA)},
    {"period", to_int(Keycode::PERIOD)},
    {"slash", to_int(Keycode::SLASH)},
    {"left", to_int(Keycode::LEFT)},
    {"right", to_int(Keycode::RIGHT)},
    {"down", to_int(Keycode::DOWN)},
    {"up", to_int(Keycode::UP)},
    {"num-lock", to_int(Keycode::NUM_LOCK)},
    {"print-screen", to_int(Keycode::PRINT_SCREEN)},
    {"num-add", to_int(Keycode::KP_ADD)},
    {"num-multiply", to_int(Keycode::KP_MULTIPLY)},
    {"num-divide", to_int(Keycode::KP_DIVIDE)},
    {"num-subtract", to_int(Keycode::KP_SUBTRACT)},
    {"num-enter", to_int(Keycode::KP_ENTER)},
    {"num-equal", to_int(Keycode::KP_EQUAL)},
    {"num-decimal", to_int(Keycode::KP_DECIMAL)},
};

static std::unordered_map<std::string, int> mousecodes {
    {"left", to_int(Mousecode::BUTTON_1)},
    {"right", to_int(Mousecode::BUTTON_2)},
    {"middle", to_int(Mousecode::BUTTON_3)},
    {"side1", to_int(Mousecode::BUTTON_4)},
    {"side2", to_int(Mousecode::BUTTON_5)},
    {"side3", to_int(Mousecode::BUTTON_6)},
    {"side4", to_int(Mousecode::BUTTON_7)},
    {"side5", to_int(Mousecode::BUTTON_8)},
};

static std::unordered_map<int, std::string> keynames {};
static std::unordered_map<int, std::string> buttonsnames{};

std::string input_util::get_name(Mousecode code) {
    const auto found = buttonsnames.find(static_cast<int>(code));
    if (found == buttonsnames.end()) {
        return "unknown";
    }
    return found->second;
}

std::string input_util::get_name(Keycode code) {
    const auto found = keynames.find(static_cast<int>(code));
    if (found == keynames.end()) {
        return "unknown";
    }
    return found->second;
}

void Binding::reset(InputType type, int code) {
    this->type = type;
    this->code = code;
}

void Binding::reset(Keycode code) {
    reset(InputType::KEYBOARD, static_cast<int>(code));
}

void Binding::reset(Mousecode code) {
    reset(InputType::MOUSE, static_cast<int>(code));
}

void input_util::initialize() {
    for (int i = 0; i <= 9; i++) {
        keycodes[std::to_string(i)] = to_int(Keycode::NUM_0) + i;
    }
    for (int i = 0; i < 25; i++) {
        keycodes["f" + std::to_string(i + 1)] = to_int(Keycode::F1) + i;
    }
    for (char i = 'a'; i <= 'z'; i++) {
        keycodes[std::string({i})] = to_int(Keycode::A) - 'a' + i;
    }
    for (int i = 0; i <= 9; i++) {
        keycodes["num-" + std::to_string(i)] = to_int(Keycode::KP_0) + i;
    }
    for (const auto& entry : keycodes) {
        keynames[entry.second] = entry.first;
    }
    for (const auto& entry : mousecodes) {
        buttonsnames[entry.second] = entry.first;
    }
}

Keycode input_util::keycode_from(const std::string& name) {
    const auto& found = keycodes.find(name);
    if (found == keycodes.end()) {
        return Keycode::UNKNOWN;
    }
    return static_cast<Keycode>(found->second);
}

Mousecode input_util::mousecode_from(const std::string& name) {
    const auto& found = mousecodes.find(name);
    if (found == mousecodes.end()) {
        return Mousecode::UNKNOWN;
    }
    return static_cast<Mousecode>(found->second);
}

static const char* numpad_key_names[] {
    "Num 0",
    "Num 1",
    "Num 2",
    "Num 3",
    "Num 4",
    "Num 5",
    "Num 6",
    "Num 7",
    "Num 8",
    "Num 9",
    "Num .",
    "Num /",
    "Num *",
    "Num -",
    "Num +",
    "Num Enter",
    "Num =",
};

/// @return Layout-dependent name of a printable key or empty string
static std::string get_printable_name(Keycode code) {
    const auto scancode = sdl_keycodes::to_scancode(code);
    const SDL_Keycode symbol =
        SDL_GetKeyFromScancode(scancode, SDL_KMOD_NONE, false);
    // other SDL keycodes are unicode codepoints
    if ((symbol & (SDLK_SCANCODE_MASK | SDLK_EXTENDED_MASK)) ||
        symbol <= SDLK_SPACE || symbol == SDLK_DELETE) {
        return "";
    }
    char buffer[5] {};
    SDL_UCS4ToUTF8(symbol, buffer);
    return buffer;
}

std::string input_util::to_string(Keycode code) {
    int icode_repr = static_cast<int>(code);
    if (icode_repr == -1) {
        return "Unknown";
    }
    if (icode_repr >= to_int(Keycode::KP_0) && icode_repr <= to_int(Keycode::KP_EQUAL)) {
        return numpad_key_names[icode_repr - to_int(Keycode::KP_0)];
    }
    const std::string name = get_printable_name(code);
    if (name.empty()) {
        switch (code) {
            case Keycode::TAB:
                return "Tab";
            case Keycode::LEFT_CONTROL:
                return "Left Ctrl";
            case Keycode::RIGHT_CONTROL:
                return "Right Ctrl";
            case Keycode::LEFT_ALT:
                return "Left Alt";
            case Keycode::RIGHT_ALT:
                return "Right Alt";
            case Keycode::LEFT_SHIFT:
                return "Left Shift";
            case Keycode::RIGHT_SHIFT:
                return "Right Shift";
            case Keycode::CAPS_LOCK:
                return "Caps-Lock";
            case Keycode::SPACE:
                return "Space";
            case Keycode::ESCAPE:
                return "Esc";
            case Keycode::ENTER:
                return "Enter";
            case Keycode::UP:
                return "Up";
            case Keycode::DOWN:
                return "Down";
            case Keycode::LEFT:
                return "Left";
            case Keycode::RIGHT:
                return "Right";
            case Keycode::BACKSPACE:
                return "Backspace";
            case Keycode::F1:
                return "F1";
            case Keycode::F2:
                return "F2";
            case Keycode::F3:
                return "F3";
            case Keycode::F4:
                return "F4";
            case Keycode::F5:
                return "F5";
            case Keycode::F6:
                return "F6";
            case Keycode::F7:
                return "F7";
            case Keycode::F8:
                return "F8";
            case Keycode::F9:
                return "F9";
            case Keycode::F10:
                return "F10";
            case Keycode::F11:
                return "F11";
            case Keycode::F12:
                return "F12";
            case Keycode::DELETE:
                return "Delete";
            case Keycode::HOME:
                return "Home";
            case Keycode::END:
                return "End";
            case Keycode::LEFT_SUPER:
                return "Left Super";
            case Keycode::RIGHT_SUPER:
                return "Right Super";
            case Keycode::PAGE_UP:
                return "Page Up";
            case Keycode::PAGE_DOWN:
                return "Page Down";
            case Keycode::INSERT:
                return "Insert";
            case Keycode::PRINT_SCREEN:
                return "Print Screen";
            case Keycode::NUM_LOCK:
                return "Num Lock";
            case Keycode::MENU:
                return "Menu";
            case Keycode::PAUSE:
                return "Pause";
            default:
                return "Unknown";
        }
    }
    return name;
}

std::string input_util::to_string(Mousecode code) {
    switch (code) {
        case Mousecode::BUTTON_1:
            return "LMB";
        case Mousecode::BUTTON_2:
            return "RMB";
        case Mousecode::BUTTON_3:
            return "MMB";
        case Mousecode::BUTTON_4:
        case Mousecode::BUTTON_5:
        case Mousecode::BUTTON_6:
        case Mousecode::BUTTON_7:
        case Mousecode::BUTTON_8:
            return "XButton " + std::to_string(static_cast<int>(code) - 
                static_cast<int>(Mousecode::BUTTON_3));
        default:
            return "unknown button";
    }
}

const Binding& Bindings::require(const std::string& name) const {
    if (const auto found = get(name)) {
        return *found;
    }
    throw std::runtime_error("binding '" + name + "' does not exist");
}

Binding& Bindings::require(const std::string& name) {
    if (const auto found = get(name)) {
        return *found;
    }
    throw std::runtime_error("binding '" + name + "' does not exist");
}

void Bindings::read(const dv::value& map, BindType bindType) {
    for (auto& [sectionName, section] : map.asObject()) {
        for (auto& [name, value] : section.asObject()) {
            auto key = sectionName + "." + name;
            auto [prefix, codename] = util::split_at(value.asString(), ':');
            InputType type;
            int code;
            if (prefix == "key") {
                type = InputType::KEYBOARD;
                code = static_cast<int>(input_util::keycode_from(codename));
            } else if (prefix == "mouse") {
                type = InputType::MOUSE;
                code = static_cast<int>(input_util::mousecode_from(codename));
            } else {
                logger.error()
                    << "unknown input type: " << prefix << " (binding "
                    << util::quote(key) << ")";
                continue;
            }
            if (bindType == BindType::BIND) {
                bind(key, type, code);
            } else if (bindType == BindType::REBIND) {
                rebind(key, type, code);
            }
        }
    }
}

#include "coders/toml.hpp"

std::string Bindings::write() const {
    auto obj = dv::object();
    for (auto& entry : bindings) {
        const auto& binding = entry.second;
        std::string value;
        switch (binding.type) {
            case InputType::KEYBOARD:
                value =
                    "key:" +
                    input_util::get_name(static_cast<Keycode>(binding.code));
                break;
            case InputType::MOUSE:
                value =
                    "mouse:" +
                    input_util::get_name(static_cast<Mousecode>(binding.code));
                break;
            default:
                throw std::runtime_error("unsupported control type");
        }
        obj[entry.first] = std::move(value);
    }
    return toml::stringify(obj);
}
