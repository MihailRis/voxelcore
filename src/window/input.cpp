#include "input.hpp"

#include "debug/Logger.hpp"
#include "util/stringutil.hpp"
#include "data/dv.hpp"

#include <unordered_map>
#include <SDL3/SDL_keyboard.h>
#include <SDL3/SDL_mouse.h>
#include <SDL3/SDL_scancode.h>

#ifdef _WIN32
#include <windows.h>
#endif  // _WIN32

static debug::Logger logger("input");

static std::unordered_map<std::string, int> keycodes {
    {"enter", SDL_SCANCODE_RETURN},
    {"space", SDL_SCANCODE_SPACE},
    {"backspace", SDL_SCANCODE_BACKSPACE},
    {"caps-lock", SDL_SCANCODE_CAPSLOCK},
    {"escape", SDL_SCANCODE_ESCAPE},
    {"delete", SDL_SCANCODE_DELETE},
    {"home", SDL_SCANCODE_HOME},
    {"end", SDL_SCANCODE_END},
    {"tab", SDL_SCANCODE_TAB},
    {"insert", SDL_SCANCODE_INSERT},
    {"page-down", SDL_SCANCODE_PAGEDOWN},
    {"page-up", SDL_SCANCODE_PAGEUP},
    {"left-shift", SDL_SCANCODE_LSHIFT},
    {"right-shift", SDL_SCANCODE_RSHIFT},
    {"left-ctrl", SDL_SCANCODE_LCTRL},
    {"right-ctrl", SDL_SCANCODE_RCTRL},
    {"left-alt", SDL_SCANCODE_LALT},
    {"right-alt", SDL_SCANCODE_RALT},
    {"left-super", SDL_SCANCODE_LGUI},
    {"right-super", SDL_SCANCODE_RGUI},
    {"grave-accent", SDL_SCANCODE_GRAVE},
    {"left", SDL_SCANCODE_LEFT},
    {"right", SDL_SCANCODE_RIGHT},
    {"down", SDL_SCANCODE_DOWN},
    {"up", SDL_SCANCODE_UP},
};

static std::unordered_map<std::string, int> mousecodes {
    {"left", SDL_BUTTON_LEFT},
    {"right", SDL_BUTTON_RIGHT},
    {"middle", SDL_BUTTON_MIDDLE},
    {"side1", SDL_BUTTON_X1},
    {"side2", SDL_BUTTON_X2},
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
        keycodes[std::to_string(i)] = SDL_SCANCODE_0 + i;
    }
    for (int i = 0; i < 25; i++) {
        keycodes["f" + std::to_string(i + 1)] = SDL_SCANCODE_F1 + i;
    }
    for (char i = 'a'; i <= 'z'; i++) {
        keycodes[std::string({i})] = SDL_SCANCODE_A - 'a' + i;
    }
    for (int i = 0; i <= 9; i++) {
        keycodes["num-" + std::to_string(i)] = SDL_SCANCODE_KP_0 + i;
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

std::string input_util::to_string(Keycode code) {
    auto icode_repr = static_cast<SDL_Scancode>(code);
    const char* name = SDL_GetKeyName(
        SDL_GetKeyFromScancode(icode_repr, SDL_KMOD_NONE, false)
    );
    return std::string(name);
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
