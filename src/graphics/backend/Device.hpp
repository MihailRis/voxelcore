#pragma once

#include <cstdint>
#include <glm/vec2.hpp>
#include <glm/vec4.hpp>
#include <memory>
#include <string>
#include <vector>

#include "graphics/core/ImageData.hpp"
#include "graphics/core/MeshData.hpp"
#include "graphics/core/commons.hpp"
#include "typedefs.hpp"

/// @brief Graphics API abstraction.
/// @details All the graphics API calls must be made through gfx::Device.
/// Resources are referenced by non-zero numeric ids. Drawing commands use the
/// device current state: bound framebuffer, shader program, textures, etc.
namespace gfx {
    enum class TextureType { TEXTURE_2D, CUBEMAP };

    enum class TextureFormat {
        RGB8,
        RGBA8,
        R8,
        R16F,
        RGB16F,
        RGBA16F,
        DEPTH24,
    };

    enum class TextureFilter { NEAREST, LINEAR, LINEAR_MIPMAP_NEAREST };

    enum class TextureWrap {
        REPEAT,
        CLAMP_TO_EDGE,
        /// @brief Texels outside of the texture are ones (white)
        CLAMP_TO_WHITE_BORDER,
    };

    struct TextureDesc {
        TextureType type = TextureType::TEXTURE_2D;
        TextureFormat format = TextureFormat::RGBA8;
        uint width = 0;
        uint height = 0;
        TextureFilter minFilter = TextureFilter::NEAREST;
        TextureFilter magFilter = TextureFilter::NEAREST;
        TextureWrap wrap = TextureWrap::CLAMP_TO_EDGE;
        /// @brief Texture has one additional mip level
        bool mipmaps = false;
        /// @brief Texture is sampled with depth comparison (shadow map)
        bool depthCompare = false;
    };

    struct FramebufferDesc {
        /// @brief Color attachments textures
        std::vector<uint> colors;
        /// @brief Depth attachment texture (0 - no depth attachment)
        uint depth = 0;
    };

    enum class UniformType { INT, IVEC2, FLOAT, VEC2, VEC3, VEC4, MAT3, MAT4 };

    struct ShaderSource {
        std::string file;
        std::string code;
    };

    struct InstancesView {
        uint buffer;
        /// @brief Null-terminated attributes array
        const VertexAttribute* attributes;
        size_t stride;
        size_t first;
        size_t count;
    };

    class Device {
    public:
        virtual ~Device() = default;

        /// @brief Destroy graphics context.
        /// Must be called before the window destruction
        virtual void shutdown() = 0;

        virtual void present() = 0;
        virtual void setVSync(bool flag) = 0;

        // Textures

        /// @param data pixels data or nullptr. Float channels are expected for
        /// floating-point formats, unsigned bytes are for others.
        virtual uint createTexture(
            const TextureDesc& desc, const void* data = nullptr
        ) = 0;
        virtual void destroyTexture(uint texture) = 0;

        /// @brief Re-create texture storage preserving id and parameters.
        /// The same data is used for all faces if texture is a cubemap.
        virtual void reloadTexture(
            uint texture, uint width, uint height, const void* data
        ) = 0;
        virtual void updateTexture(
            uint texture, uint x, uint y, uint w, uint h, const void* data
        ) = 0;
        virtual void setTextureFilter(
            uint texture, TextureFilter min, TextureFilter mag
        ) = 0;
        virtual void generateMipmaps(uint texture) = 0;
        /// @param dst destination buffer of width * height * channels bytes
        virtual void readTexture(
            uint texture, ImageFormat format, ubyte* dst
        ) = 0;
        /// @brief Copy color texture region to another texture
        virtual void copyTextureRegion(
            uint src,
            uint dst,
            const glm::ivec2& srcPos,
            const glm::ivec2& dstPos,
            const glm::ivec2& size
        ) = 0;

        /// @brief Select texture unit used by following bindTexture calls
        virtual void setTextureUnit(uint unit) = 0;
        /// @param texture texture id or 0 to unbind
        virtual void bindTexture(TextureType type, uint texture) = 0;

        // Framebuffers

        virtual uint createFramebuffer(const FramebufferDesc& desc) = 0;
        virtual void destroyFramebuffer(uint framebuffer) = 0;
        /// @param framebuffer framebuffer id or 0 to use the window
        virtual void bindFramebuffer(uint framebuffer) = 0;
        /// @brief Set cubemap face as color attachment of the bound framebuffer
        virtual void attachCubemapFace(uint cubemap, uint face) = 0;
        /// @brief Copy depth between framebuffers and bind the destination one
        virtual void copyDepth(uint src, uint dst, uint width, uint height) = 0;
        /// @brief Read pixels of the window framebuffer (RGB888)
        virtual void readScreen(uint width, uint height, ubyte* dst) = 0;

        virtual void clear(bool color, bool depth) = 0;
        /// @brief Clear color attachment ignoring the current clear color
        virtual void clearColor(const glm::vec4& color) = 0;
        virtual void setClearColor(const glm::vec4& color) = 0;
        virtual glm::vec4 getClearColor() const = 0;

        // State

        virtual void setViewport(uint width, uint height) = 0;
        virtual glm::uvec2 getViewport() const = 0;
        virtual void setScissorTest(bool flag) = 0;
        virtual void setScissor(int x, int y, int width, int height) = 0;
        virtual void setDepthMask(bool flag) = 0;
        virtual void setDepthTest(bool flag) = 0;
        virtual void setCullFace(bool flag) = 0;
        virtual void setBlendMode(BlendMode mode) = 0;
        /// @brief Set width of lines drawn by LineBatch (pixels)
        virtual void setLineWidth(float width) = 0;
        virtual float getLineWidth() const = 0;

        // Meshes

        /// @param attributes null-terminated attributes array
        virtual uint createMesh(
            const VertexAttribute* attributes, size_t stride
        ) = 0;
        virtual void destroyMesh(uint mesh) = 0;
        /// @brief Replace vertex and index buffers data
        /// @param size vertices data size in bytes
        virtual void reloadMesh(
            uint mesh,
            const void* vertices,
            size_t size,
            const std::vector<IndexBufferData>& indices,
            bool streaming
        ) = 0;
        virtual void draw(
            uint mesh, DrawPrimitive primitive, size_t vertexCount
        ) = 0;
        virtual void drawIndexed(
            uint mesh, DrawPrimitive primitive, size_t indexBuffer
        ) = 0;
        /// @brief Draw mesh triangles multiple times.
        /// Instance attributes are placed after the mesh ones.
        virtual void drawInstanced(
            uint mesh, size_t vertexCount, const InstancesView& instances
        ) = 0;

        virtual uint createInstanceBuffer() = 0;
        virtual void destroyInstanceBuffer(uint buffer) = 0;
        /// @param size data size in bytes
        virtual void reloadInstanceBuffer(
            uint buffer, const void* data, size_t size
        ) = 0;

        // Shaders

        /// @param vertex preprocessed vertex shader source
        /// @param fragment preprocessed fragment shader source
        /// @throws std::runtime_error on compilation error
        virtual uint createProgram(
            const ShaderSource& vertex, const ShaderSource& fragment
        ) = 0;
        virtual void destroyProgram(uint program) = 0;
        virtual void useProgram(uint program) = 0;
        /// @return -1 if there is no active uniform with specified name
        virtual int getUniformLocation(
            uint program, const std::string& name
        ) = 0;
        /// @brief Set uniform value of the program in use
        virtual void setUniform(
            int location, UniformType type, int count, const void* value
        ) = 0;
    };

    /// @return current graphics device
    /// @throws std::runtime_error if device is not initialized
    Device& device();

    void set_device(std::unique_ptr<Device> device);
}
