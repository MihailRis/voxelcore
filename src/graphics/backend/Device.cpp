#include "Device.hpp"

#include <stdexcept>

static std::unique_ptr<gfx::Device> current_device;

gfx::Device& gfx::device() {
    if (current_device == nullptr) {
        throw std::runtime_error("graphics device is not initialized");
    }
    return *current_device;
}

void gfx::set_device(std::unique_ptr<Device> device) {
    current_device = std::move(device);
}
