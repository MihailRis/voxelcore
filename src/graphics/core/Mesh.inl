#pragma once

#include "MeshData.hpp"
#include "graphics/backend/Device.hpp"

template <typename VertexStructure>
inline std::vector<IndexBufferData> convert_to_ibd(const MeshData<VertexStructure>& data) {
    std::vector<IndexBufferData> indices;
    for (const auto& buffer : data.indices) {
        indices.push_back(IndexBufferData {buffer.data(), buffer.size()});
    }
    return indices;
}

template <typename VertexStructure>
Mesh<VertexStructure>::Mesh(const MeshData<VertexStructure>& data)
    : Mesh(
          data.vertices.data(),
          data.vertices.size(),
          convert_to_ibd<VertexStructure>(data)
      ) {
}

template <typename VertexStructure>
Mesh<VertexStructure>::Mesh(
    const VertexStructure* vertexBuffer,
    size_t vertices,
    std::vector<IndexBufferData> indices
)
    : vertexCount(0) {
    static_assert(
        calc_size(VertexStructure::ATTRIBUTES) == sizeof(VertexStructure)
    );
    MeshStats::meshesCount++;

    id = gfx::device().createMesh(
        VertexStructure::ATTRIBUTES, sizeof(VertexStructure)
    );
    reload(vertexBuffer, vertices, indices, false);
}

template <typename VertexStructure>
Mesh<VertexStructure>::~Mesh() {
    MeshStats::meshesCount--;
    gfx::device().destroyMesh(id);
}

template <typename VertexStructure>
void Mesh<VertexStructure>::reload(
    const VertexStructure* vertexBuffer,
    size_t vertexCount,
    const std::vector<IndexBufferData>& indices,
    bool streaming
) {
    this->vertexCount = vertexCount;
    const bool empty = vertexBuffer == nullptr || vertexCount == 0;
    gfx::device().reloadMesh(
        id,
        empty ? nullptr : vertexBuffer,
        empty ? 0 : vertexCount * sizeof(VertexStructure),
        indices,
        streaming
    );
    indexCounts.clear();
    for (const auto& indexBuffer : indices) {
        indexCounts.push_back(indexBuffer.indicesCount);
    }
}

template <typename VertexStructure>
void Mesh<VertexStructure>::draw(DrawPrimitive primitive, int iboIndex) const {
    MeshStats::drawCalls++;
    
    if (!indexCounts.empty()) {
        if (iboIndex < indexCounts.size()) {
            gfx::device().drawIndexed(id, primitive, iboIndex);
            MeshStats::vertices += indexCounts[iboIndex];
        }
    } else if (vertexCount > 0) {
        gfx::device().draw(id, primitive, vertexCount);
        MeshStats::vertices += vertexCount;
    }
}

template <typename VertexStructure>
void Mesh<VertexStructure>::draw() const {
    draw(DrawPrimitive::triangle);
}

template <typename VertexStructure>
template <typename InstanceStructure>
void Mesh<VertexStructure>::drawInstanced(
    const InstanceBuffer<InstanceStructure>& instances,
    size_t first,
    size_t count
) const {
    if (vertexCount == 0 || count == 0) {
        return;
    }
    MeshStats::drawCalls++;

    gfx::device().drawInstanced(id, vertexCount, instances.view(first, count));
    MeshStats::vertices += vertexCount * count;
}
