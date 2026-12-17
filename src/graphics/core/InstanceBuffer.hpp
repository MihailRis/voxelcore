#pragma once

#include <cstddef>

#include "MeshData.hpp"
#include "graphics/backend/Device.hpp"

template <typename InstanceStructure>
class InstanceBuffer {
    uint id;
public:
    InstanceBuffer();
    ~InstanceBuffer();

    void reload(const InstanceStructure* instances, size_t count);

    gfx::InstancesView view(size_t first, size_t count) const;
};

#include "graphics/core/InstanceBuffer.inl"
