#pragma once

#include <memory>
#include <string>

struct SDL_Window;

namespace gfx {
    class Device;
}

/// @brief Device implementation using SDL_GPU (Vulkan, Direct3D 12)
namespace gfx::sdlgpu {
    /// @param driver SDL_GPU driver name: "vulkan" or "direct3d12"
    /// @return nullptr if the driver is not available
    std::unique_ptr<Device> create_device(
        SDL_Window* window, const std::string& driver
    );
}
