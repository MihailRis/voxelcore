#pragma once

template <typename InstanceStructure>
InstanceBuffer<InstanceStructure>::InstanceBuffer()
    : id(gfx::device().createInstanceBuffer()) {
    static_assert(
        calc_size(InstanceStructure::ATTRIBUTES) == sizeof(InstanceStructure)
    );
}

template <typename InstanceStructure>
InstanceBuffer<InstanceStructure>::~InstanceBuffer() {
    gfx::device().destroyInstanceBuffer(id);
}

template <typename InstanceStructure>
void InstanceBuffer<InstanceStructure>::reload(
    const InstanceStructure* instances, size_t count
) {
    gfx::device().reloadInstanceBuffer(
        id, instances, count * sizeof(InstanceStructure)
    );
}

template <typename InstanceStructure>
gfx::InstancesView InstanceBuffer<InstanceStructure>::view(
    size_t first, size_t count
) const {
    return {
        id, InstanceStructure::ATTRIBUTES, sizeof(InstanceStructure), first, count
    };
}
