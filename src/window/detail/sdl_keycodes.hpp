#pragma once

#include <SDL3/SDL_scancode.h>

#include "window/input.hpp"

/// @brief Conversion between engine key codes and SDL scancodes.
/// Engine key codes are based on physical key positions (US layout),
/// so they are mapped to scancodes, not to the layout-dependent SDL keycodes.
namespace sdl_keycodes {
    /// @return Keycode::UNKNOWN if there is no matching engine key code
    Keycode from_scancode(SDL_Scancode scancode);

    /// @return SDL_SCANCODE_UNKNOWN if there is no matching scancode
    SDL_Scancode to_scancode(Keycode keycode);
}
