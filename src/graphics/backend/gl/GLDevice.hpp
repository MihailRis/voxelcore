#pragma once

#include <memory>

struct SDL_Window;

namespace gfx {
    class Device;
}

namespace gfx::gl {
    /// @brief Set OpenGL attributes.
    /// Must be called before creation of a window with SDL_WINDOW_OPENGL flag
    void setup_attributes(int samples);

    /// @brief Create OpenGL context and device for the window
    /// @return nullptr on failure
    std::unique_ptr<Device> create_device(SDL_Window* window);
}
