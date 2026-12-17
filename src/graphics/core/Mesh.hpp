#pragma once

#include <vector>

#include "MeshData.hpp"
#include "InstanceBuffer.hpp"
#include "commons.hpp"

struct MeshStats {
    static int meshesCount;
    static int drawCalls;
    static int vertices;
};

template <typename VertexStructure>
class Mesh {
    /// @brief Device mesh id
    unsigned int id;
    /// @brief Indices count for each index buffer
    std::vector<size_t> indexCounts;
    size_t vertexCount;
public:
    explicit Mesh(const MeshData<VertexStructure>& data);

    Mesh(
        const VertexStructure* vertexBuffer,
        size_t vertices,
        std::vector<IndexBufferData> indices
    );

    Mesh(const VertexStructure* vertexBuffer, size_t vertices)
        : Mesh<VertexStructure>(vertexBuffer, vertices, {}) {};

    ~Mesh();

    /// @brief Update vertex and index buffers data
    /// @param vertexBuffer vertex data buffer
    /// @param vertexCount number of vertices in new buffer
    /// @param indices indices buffer
    void reload(
        const VertexStructure* vertexBuffer,
        size_t vertexCount,
        const std::vector<IndexBufferData>& indices,
        bool streaming
    );

    void reload(
        const VertexStructure* vertexBuffer, size_t vertexCount, bool streaming
    ) {
        static const std::vector<IndexBufferData> indices {};
        reload(vertexBuffer, vertexCount, indices, streaming);
    }

    /// @brief Draw mesh with specified primitives type
    /// @param iboIndex index of used element buffer
    void draw(DrawPrimitive primitive, int iboIndex = 0) const;

    /// @brief Draw mesh as triangles
    void draw() const;

    template <typename InstanceStructure>
    void drawInstanced(
        const InstanceBuffer<InstanceStructure>& instances,
        size_t first,
        size_t count
    ) const;
private:
    
};

#include "graphics/core/Mesh.inl"
