#include "GPUDevice.hpp"

#include <SDL3/SDL.h>

#include <algorithm>
#include <array>
#include <cstring>
#include <functional>
#include <glm/gtc/packing.hpp>
#include <stdexcept>
#include <unordered_map>

#include "ShaderCompiler.hpp"
#include "debug/Logger.hpp"
#include "graphics/backend/Device.hpp"
#include "graphics/core/Texture.hpp"

using namespace gfx;
using namespace gfx::sdlgpu;

static debug::Logger logger("gpu-device");

static constexpr uint32_t MAX_TEXTURE_UNITS = 32;
static constexpr uint32_t MAX_COLOR_TARGETS = 8;
static constexpr uint32_t TRANSFER_CHUNK_SIZE = 32 * 1024 * 1024;
static constexpr uint32_t TEXTURE_TRANSFER_ALIGNMENT = 512;
static constexpr uint32_t BUFFER_ALIGNMENT = 16;

static uint32_t align_up(uint32_t value, uint32_t alignment) {
    return (value + alignment - 1) / alignment * alignment;
}

static bool is_depth(TextureFormat format) {
    return format == TextureFormat::DEPTH24;
}

/// @brief Texel size in the device storage
static uint32_t texel_size(TextureFormat format) {
    switch (format) {
        case TextureFormat::RGB8:
        case TextureFormat::RGBA8:
            return 4;
        case TextureFormat::R8:
            return 1;
        case TextureFormat::R16F:
            return 2;
        case TextureFormat::RGB16F:
        case TextureFormat::RGBA16F:
            return 8;
        case TextureFormat::DEPTH24:
            return 4;
    }
    return 4;
}

/// @brief Convert user pixels data to the device storage format
static void convert_pixels(
    TextureFormat format, const void* src, uint8_t* dst, size_t count
) {
    const auto bytes = static_cast<const uint8_t*>(src);
    const auto floats = static_cast<const float*>(src);
    const auto halves = reinterpret_cast<uint16_t*>(dst);
    switch (format) {
        case TextureFormat::RGB8:
            for (size_t i = 0; i < count; i++) {
                dst[i * 4 + 0] = bytes[i * 3 + 0];
                dst[i * 4 + 1] = bytes[i * 3 + 1];
                dst[i * 4 + 2] = bytes[i * 3 + 2];
                dst[i * 4 + 3] = 255;
            }
            break;
        case TextureFormat::RGBA8:
        case TextureFormat::R8:
        case TextureFormat::DEPTH24:
            std::memcpy(dst, src, count * texel_size(format));
            break;
        case TextureFormat::R16F:
            for (size_t i = 0; i < count; i++) {
                halves[i] = glm::packHalf1x16(floats[i]);
            }
            break;
        case TextureFormat::RGB16F:
            for (size_t i = 0; i < count; i++) {
                halves[i * 4 + 0] = glm::packHalf1x16(floats[i * 3 + 0]);
                halves[i * 4 + 1] = glm::packHalf1x16(floats[i * 3 + 1]);
                halves[i * 4 + 2] = glm::packHalf1x16(floats[i * 3 + 2]);
                halves[i * 4 + 3] = glm::packHalf1x16(1.0f);
            }
            break;
        case TextureFormat::RGBA16F:
            for (size_t i = 0; i < count * 4; i++) {
                halves[i] = glm::packHalf1x16(floats[i]);
            }
            break;
    }
}

static SDL_GPUVertexElementFormat to_sdl(const VertexAttribute& attr) {
    using Type = VertexAttribute::Type;
    const int n = attr.count;
    switch (attr.type) {
        case Type::FLOAT:
            switch (n) {
                case 1: return SDL_GPU_VERTEXELEMENTFORMAT_FLOAT;
                case 2: return SDL_GPU_VERTEXELEMENTFORMAT_FLOAT2;
                case 3: return SDL_GPU_VERTEXELEMENTFORMAT_FLOAT3;
                case 4: return SDL_GPU_VERTEXELEMENTFORMAT_FLOAT4;
            }
            break;
        case Type::INT:
            switch (n) {
                case 1: return SDL_GPU_VERTEXELEMENTFORMAT_INT;
                case 2: return SDL_GPU_VERTEXELEMENTFORMAT_INT2;
                case 3: return SDL_GPU_VERTEXELEMENTFORMAT_INT3;
                case 4: return SDL_GPU_VERTEXELEMENTFORMAT_INT4;
            }
            break;
        case Type::UNSIGNED_INT:
            switch (n) {
                case 1: return SDL_GPU_VERTEXELEMENTFORMAT_UINT;
                case 2: return SDL_GPU_VERTEXELEMENTFORMAT_UINT2;
                case 3: return SDL_GPU_VERTEXELEMENTFORMAT_UINT3;
                case 4: return SDL_GPU_VERTEXELEMENTFORMAT_UINT4;
            }
            break;
        case Type::SHORT:
            if (n == 2) {
                return attr.normalized ? SDL_GPU_VERTEXELEMENTFORMAT_SHORT2_NORM
                                       : SDL_GPU_VERTEXELEMENTFORMAT_SHORT2;
            } else if (n == 4) {
                return attr.normalized ? SDL_GPU_VERTEXELEMENTFORMAT_SHORT4_NORM
                                       : SDL_GPU_VERTEXELEMENTFORMAT_SHORT4;
            }
            break;
        case Type::UNSIGNED_SHORT:
            if (n == 2) {
                return attr.normalized
                           ? SDL_GPU_VERTEXELEMENTFORMAT_USHORT2_NORM
                           : SDL_GPU_VERTEXELEMENTFORMAT_USHORT2;
            } else if (n == 4) {
                return attr.normalized
                           ? SDL_GPU_VERTEXELEMENTFORMAT_USHORT4_NORM
                           : SDL_GPU_VERTEXELEMENTFORMAT_USHORT4;
            }
            break;
        case Type::BYTE:
            if (n == 2) {
                return attr.normalized ? SDL_GPU_VERTEXELEMENTFORMAT_BYTE2_NORM
                                       : SDL_GPU_VERTEXELEMENTFORMAT_BYTE2;
            } else if (n == 4) {
                return attr.normalized ? SDL_GPU_VERTEXELEMENTFORMAT_BYTE4_NORM
                                       : SDL_GPU_VERTEXELEMENTFORMAT_BYTE4;
            }
            break;
        case Type::UNSIGNED_BYTE:
            if (n == 2) {
                return attr.normalized ? SDL_GPU_VERTEXELEMENTFORMAT_UBYTE2_NORM
                                       : SDL_GPU_VERTEXELEMENTFORMAT_UBYTE2;
            } else if (n == 4) {
                return attr.normalized ? SDL_GPU_VERTEXELEMENTFORMAT_UBYTE4_NORM
                                       : SDL_GPU_VERTEXELEMENTFORMAT_UBYTE4;
            }
            break;
    }
    throw std::runtime_error("unsupported vertex attribute format");
}

static SDL_GPUPrimitiveType to_sdl(DrawPrimitive primitive) {
    switch (primitive) {
        case DrawPrimitive::point:
            return SDL_GPU_PRIMITIVETYPE_POINTLIST;
        case DrawPrimitive::line:
            return SDL_GPU_PRIMITIVETYPE_LINELIST;
        case DrawPrimitive::triangle:
            return SDL_GPU_PRIMITIVETYPE_TRIANGLELIST;
    }
    return SDL_GPU_PRIMITIVETYPE_TRIANGLELIST;
}

static SDL_GPUColorTargetBlendState to_sdl(BlendMode mode) {
    SDL_GPUColorTargetBlendState state {};
    state.enable_blend = true;
    state.color_blend_op = SDL_GPU_BLENDOP_ADD;
    state.alpha_blend_op = SDL_GPU_BLENDOP_ADD;
    SDL_GPUBlendFactor src = SDL_GPU_BLENDFACTOR_SRC_ALPHA;
    SDL_GPUBlendFactor dst = SDL_GPU_BLENDFACTOR_ONE_MINUS_SRC_ALPHA;
    SDL_GPUBlendFactor srcAlpha;
    SDL_GPUBlendFactor dstAlpha;
    switch (mode) {
        case BlendMode::normal:
            break;
        case BlendMode::addition:
            dst = SDL_GPU_BLENDFACTOR_ONE;
            break;
        case BlendMode::inversion:
            src = SDL_GPU_BLENDFACTOR_ONE_MINUS_DST_COLOR;
            break;
        case BlendMode::coverage:
            break;
        case BlendMode::premultiplied:
            src = SDL_GPU_BLENDFACTOR_ONE;
            break;
    }
    srcAlpha = src;
    dstAlpha = dst;
    if (mode == BlendMode::coverage) {
        srcAlpha = SDL_GPU_BLENDFACTOR_ONE;
    }
    state.src_color_blendfactor = src;
    state.dst_color_blendfactor = dst;
    state.src_alpha_blendfactor = srcAlpha;
    state.dst_alpha_blendfactor = dstAlpha;
    return state;
}

static uint32_t uniform_size(UniformType type) {
    switch (type) {
        case UniformType::INT:
        case UniformType::FLOAT:
            return 4;
        case UniformType::IVEC2:
        case UniformType::VEC2:
            return 8;
        case UniformType::VEC3:
            return 12;
        case UniformType::VEC4:
            return 16;
        case UniformType::MAT3:
            return 36;
        case UniformType::MAT4:
            return 64;
    }
    return 4;
}

static void write_uniform(
    std::vector<uint8_t>& data,
    const UniformInfo& uniform,
    uint32_t element,
    UniformType type,
    int count,
    const void* value
) {
    const auto src = static_cast<const uint8_t*>(value);
    const uint32_t size = uniform_size(type);
    for (uint32_t i = 0; i < static_cast<uint32_t>(count); i++) {
        if (element + i >= uniform.arraySize) {
            break;
        }
        const size_t offset =
            uniform.offset + (element + i) * uniform.arrayStride;
        const uint8_t* elementSrc = src + i * size;
        if (type == UniformType::MAT3 || type == UniformType::MAT4) {
            const uint32_t columns = type == UniformType::MAT3 ? 3 : 4;
            const uint32_t columnSize = columns * sizeof(float);
            for (uint32_t c = 0; c < columns; c++) {
                const size_t columnOffset = offset + c * uniform.matrixStride;
                if (columnOffset + columnSize > data.size()) {
                    return;
                }
                std::memcpy(
                    data.data() + columnOffset,
                    elementSrc + c * columnSize,
                    columnSize
                );
            }
        } else {
            if (offset + size > data.size()) {
                return;
            }
            std::memcpy(data.data() + offset, elementSrc, size);
        }
    }
}

namespace {
    struct TextureRes {
        SDL_GPUTexture* texture = nullptr;
        TextureDesc desc;
        SDL_GPUTextureFormat format;
        uint32_t levels = 1;
        uint64_t passUse = 0;
    };

    /// @brief GPU buffer with linear allocation within frame
    struct BufferRes {
        SDL_GPUBuffer* buffer = nullptr;
        uint32_t capacity = 0;
        uint32_t cursor = 0;
        uint64_t frame = UINT64_MAX;
        uint64_t passUse = 0;
        /// @brief Direct3D 12 tracks a single default state per buffer, so
        /// vertex and index data must not share one buffer
        SDL_GPUBufferUsageFlags usage = SDL_GPU_BUFFERUSAGE_VERTEX;
    };

    struct MeshRes {
        std::vector<VertexAttribute> attributes;
        uint32_t stride;
        BufferRes buffer;
        BufferRes indexBuffer {
            nullptr, 0, 0, UINT64_MAX, 0, SDL_GPU_BUFFERUSAGE_INDEX
        };
        uint32_t vertexOffset = 0;
        bool hasVertices = false;
        /// @brief Index buffers offsets and sizes
        std::vector<std::pair<uint32_t, uint32_t>> indices;
    };

    struct InstanceRes {
        BufferRes buffer;
        uint32_t offset = 0;
    };

    struct FramebufferRes {
        std::vector<uint> colors;
        std::vector<uint32_t> layers;
        uint depth = 0;
    };

    struct UniformLocation {
        int vertex = -1;
        int fragment = -1;
        uint32_t element = 0;
        int vertexSampler = -1;
        int fragmentSampler = -1;
    };

    struct ProgramRes {
        std::string name;
        SDL_GPUShader* vertex = nullptr;
        SDL_GPUShader* fragment = nullptr;
        StageInfo vertexInfo;
        StageInfo fragmentInfo;
        std::vector<uint8_t> vertexData;
        std::vector<uint8_t> fragmentData;
        std::vector<uint32_t> vertexUnits;
        std::vector<uint32_t> fragmentUnits;
        std::unordered_map<std::string, int> locationIds;
        std::vector<UniformLocation> locations;
        uint64_t version = 1;
    };

    struct PipelineRes {
        uint program;
        SDL_GPUGraphicsPipeline* pipeline;
    };

    struct DrawCmd {
        SDL_GPUGraphicsPipeline* pipeline;
        SDL_GPUBufferBinding buffers[3];
        uint32_t buffersCount;
        SDL_GPUBufferBinding index;
        bool indexed;
        uint32_t count;
        uint32_t instances;
        int64_t vertexUniforms;
        uint32_t vertexUniformsSize;
        int64_t fragmentUniforms;
        uint32_t fragmentUniformsSize;
        uint32_t samplersOffset;
        uint32_t vertexSamplers;
        uint32_t fragmentSamplers;
        SDL_GPUViewport viewport;
        SDL_Rect scissor;
    };

    struct PassState {
        uint framebuffer = 0;
        std::vector<DrawCmd> draws;
        std::vector<uint8_t> uniforms;
        std::vector<SDL_GPUTextureSamplerBinding> samplers;
        uint32_t clearMask = 0;
        std::array<glm::vec4, MAX_COLOR_TARGETS> clearValues {};
        bool clearDepth = false;
        uint lastProgram = 0;
        uint64_t lastVersion = 0;

        bool hasWork() const {
            return !draws.empty() || clearMask || clearDepth;
        }
    };

    /// @brief Operation executed before the current render pass
    struct PendingOp {
        /// @brief Operation must be executed in a copy pass
        bool copyPass;
        std::function<void(SDL_GPUCommandBuffer*, SDL_GPUCopyPass*)> run;
    };

    struct TransferChunk {
        SDL_GPUTransferBuffer* buffer;
        uint32_t size;
        uint32_t used = 0;
        uint64_t frame = UINT64_MAX;
        uint8_t* mapped = nullptr;
    };

    struct TransferAlloc {
        SDL_GPUTransferBuffer* buffer;
        uint32_t offset;
        uint8_t* data;
    };
}

/// @details Drawing commands are recorded and executed when the render pass
/// ends (framebuffer change, copy operation, frame end). Uploads are executed
/// in a copy pass before the render pass, unless the pass already uses the
/// destination resource.
class GPUDevice : public Device {
    SDL_Window* window;
    SDL_GPUDevice* device;
    ShaderTarget shaderTarget;
    SDL_GPUTextureFormat depthFormat;
    SDL_GPUFrontFace frontFace = SDL_GPU_FRONTFACE_CLOCKWISE;

    SDL_GPUCommandBuffer* commands = nullptr;
    uint64_t frameIndex = 0;
    uint64_t passSerial = 1;
    uint nextId = 1;

    std::unordered_map<uint, TextureRes> textures;
    std::unordered_map<uint, MeshRes> meshes;
    std::unordered_map<uint, InstanceRes> instanceBuffers;
    std::unordered_map<uint, FramebufferRes> framebuffers;
    std::unordered_map<uint, std::unique_ptr<ProgramRes>> programs;
    std::unordered_map<std::string, PipelineRes> pipelines;
    std::unordered_map<uint32_t, SDL_GPUSampler*> samplers;
    std::vector<TransferChunk> transferChunks;
    std::vector<PendingOp> pending;
    std::vector<std::function<void()>> graveyard;
    PassState pass;

    /// @brief Source of shader inputs missing in the mesh
    SDL_GPUBuffer* zeroBuffer = nullptr;
    uint backColor = 0;
    uint backDepth = 0;
    uint dummyTexture = 0;
    uint dummyCubemap = 0;
    uint dummyDepth = 0;

    // state
    uint currentProgram = 0;
    uint textureUnit = 0;
    std::array<uint, MAX_TEXTURE_UNITS> bound2D {};
    std::array<uint, MAX_TEXTURE_UNITS> boundCubemaps {};
    glm::vec4 clearColorValue {0.0f, 0.0f, 0.0f, 1.0f};
    glm::uvec2 viewport {1, 1};
    bool scissorTest = false;
    SDL_Rect scissor {0, 0, 0, 0};
    bool depthMask = true;
    bool depthTest = false;
    bool cullFace = false;
    BlendMode blendMode = BlendMode::normal;
    bool alive = true;
    float lineWidth = 1.0f;

    /// @brief SDL_GPU Direct3D 12 uniform buffer size
    static constexpr uint32_t UNIFORM_PAGE_SIZE = 32768;
    /// @brief Bytes written to the current SDL uniform buffers
    /// (vertex, fragment)
    uint32_t uniformOffsets[2] {};

    /// @brief Push uniform data working around SDL bug (3.2.x, Direct3D 12):
    /// the first push into a new uniform buffer does not advance its write
    /// position, so the next push overwrites the data of the previous draw.
    /// Pushing the same data again fixes it.
    void pushUniforms(
        SDL_GPUCommandBuffer* cmd,
        bool fragment,
        const void* data,
        uint32_t size
    ) {
        auto push = fragment ? SDL_PushGPUFragmentUniformData
                             : SDL_PushGPUVertexUniformData;
        push(cmd, 0, data, size);
        if (shaderTarget != ShaderTarget::DXBC) {
            return;
        }
        const uint32_t block = align_up(size, 256);
        auto& offset = uniformOffsets[fragment];
        if (offset + block >= UNIFORM_PAGE_SIZE) {
            push(cmd, 0, data, size);
            offset = 0;
        }
        offset += block;
    }

    /// @brief Account fragment uniforms pushed by SDL blits (one block each)
    void reserveBlitUniforms(SDL_GPUCommandBuffer* cmd, uint32_t blits) {
        if (shaderTarget != ShaderTarget::DXBC) {
            return;
        }
        const uint32_t size = blits * 256;
        if (uniformOffsets[1] + size >= UNIFORM_PAGE_SIZE) {
            // switch to a new buffer before the blits
            const std::vector<uint8_t> padding(
                UNIFORM_PAGE_SIZE - uniformOffsets[1]
            );
            pushUniforms(cmd, true, padding.data(), padding.size());
            uniformOffsets[1] = 0;
        }
        uniformOffsets[1] += size;
    }

    SDL_GPUCommandBuffer* commandBuffer() {
        if (commands == nullptr) {
            uniformOffsets[0] = uniformOffsets[1] = 0;
            commands = SDL_AcquireGPUCommandBuffer(device);
            if (commands == nullptr) {
                throw std::runtime_error(
                    std::string("could not acquire command buffer: ") +
                    SDL_GetError()
                );
            }
        }
        return commands;
    }

    void bury(std::function<void()> release) {
        graveyard.push_back(std::move(release));
    }

    void releaseBuried() {
        for (auto& release : graveyard) {
            release();
        }
        graveyard.clear();
    }

    // Transfer buffers

    TransferAlloc allocTransfer(uint32_t size) {
        for (auto& chunk : transferChunks) {
            const bool fresh = chunk.frame != frameIndex;
            const uint32_t offset =
                fresh ? 0 : align_up(chunk.used, TEXTURE_TRANSFER_ALIGNMENT);
            if (offset + size > chunk.size) {
                continue;
            }
            if (chunk.mapped == nullptr) {
                chunk.mapped = static_cast<uint8_t*>(
                    SDL_MapGPUTransferBuffer(device, chunk.buffer, fresh)
                );
                if (chunk.mapped == nullptr) {
                    throw std::runtime_error(SDL_GetError());
                }
            }
            chunk.frame = frameIndex;
            chunk.used = offset + size;
            return {chunk.buffer, offset, chunk.mapped + offset};
        }
        TransferChunk chunk {};
        chunk.size = std::max(TRANSFER_CHUNK_SIZE, align_up(size, 4096));
        SDL_GPUTransferBufferCreateInfo info {};
        info.usage = SDL_GPU_TRANSFERBUFFERUSAGE_UPLOAD;
        info.size = chunk.size;
        chunk.buffer = SDL_CreateGPUTransferBuffer(device, &info);
        if (chunk.buffer == nullptr) {
            throw std::runtime_error(SDL_GetError());
        }
        transferChunks.push_back(chunk);
        return allocTransfer(size);
    }

    void unmapTransfers() {
        for (auto& chunk : transferChunks) {
            if (chunk.mapped) {
                SDL_UnmapGPUTransferBuffer(device, chunk.buffer);
                chunk.mapped = nullptr;
            }
        }
    }

    void executePending() {
        if (pending.empty()) {
            return;
        }
        unmapTransfers();
        auto cmd = commandBuffer();
        SDL_GPUCopyPass* copyPass = nullptr;
        for (auto& op : pending) {
            if (op.copyPass) {
                if (copyPass == nullptr) {
                    copyPass = SDL_BeginGPUCopyPass(cmd);
                }
            } else if (copyPass) {
                SDL_EndGPUCopyPass(copyPass);
                copyPass = nullptr;
            }
            op.run(cmd, copyPass);
        }
        if (copyPass) {
            SDL_EndGPUCopyPass(copyPass);
        }
        pending.clear();
    }

    // Passes

    const FramebufferRes& getFramebuffer(uint id) const {
        return framebuffers.at(id);
    }

    glm::uvec2 targetSize(const FramebufferRes& fb) const {
        uint texture = fb.colors.empty() ? fb.depth : fb.colors[0];
        if (texture == 0) {
            return {1, 1};
        }
        const auto& desc = textures.at(texture).desc;
        return {desc.width, desc.height};
    }

    void markTargetsUsed() {
        const auto& fb = getFramebuffer(pass.framebuffer);
        for (uint color : fb.colors) {
            textures.at(color).passUse = passSerial;
        }
        if (fb.depth) {
            textures.at(fb.depth).passUse = passSerial;
        }
    }

    void flushPass() {
        if (!pass.hasWork()) {
            return;
        }
        executePending();
        auto cmd = commandBuffer();

        const auto& fb = getFramebuffer(pass.framebuffer);
        std::array<SDL_GPUColorTargetInfo, MAX_COLOR_TARGETS> colors {};
        const uint32_t colorsCount =
            std::min<uint32_t>(fb.colors.size(), MAX_COLOR_TARGETS);
        for (uint32_t i = 0; i < colorsCount; i++) {
            auto& info = colors[i];
            info.texture = textures.at(fb.colors[i]).texture;
            info.layer_or_depth_plane = fb.layers[i];
            const bool clear = pass.clearMask & (1U << i);
            info.load_op = clear ? SDL_GPU_LOADOP_CLEAR : SDL_GPU_LOADOP_LOAD;
            const auto& c = pass.clearValues[i];
            info.clear_color = SDL_FColor {c.r, c.g, c.b, c.a};
            info.store_op = SDL_GPU_STOREOP_STORE;
        }
        SDL_GPUDepthStencilTargetInfo depth {};
        if (fb.depth) {
            depth.texture = textures.at(fb.depth).texture;
            depth.clear_depth = 1.0f;
            depth.load_op =
                pass.clearDepth ? SDL_GPU_LOADOP_CLEAR : SDL_GPU_LOADOP_LOAD;
            depth.store_op = SDL_GPU_STOREOP_STORE;
            depth.stencil_load_op = SDL_GPU_LOADOP_DONT_CARE;
            depth.stencil_store_op = SDL_GPU_STOREOP_DONT_CARE;
        }
        auto renderPass = SDL_BeginGPURenderPass(
            cmd, colors.data(), colorsCount, fb.depth ? &depth : nullptr
        );
        if (renderPass == nullptr) {
            logger.error() << "could not begin render pass: " << SDL_GetError();
        } else {
            replay(cmd, renderPass);
            SDL_EndGPURenderPass(renderPass);
        }
        pass.draws.clear();
        pass.uniforms.clear();
        pass.samplers.clear();
        pass.clearMask = 0;
        pass.clearDepth = false;
        pass.lastProgram = 0;
        passSerial++;
    }

    void replay(SDL_GPUCommandBuffer* cmd, SDL_GPURenderPass* renderPass) {
        SDL_GPUGraphicsPipeline* pipeline = nullptr;
        for (const auto& draw : pass.draws) {
            if (draw.pipeline != pipeline) {
                pipeline = draw.pipeline;
                SDL_BindGPUGraphicsPipeline(renderPass, pipeline);
            }
            SDL_SetGPUViewport(renderPass, &draw.viewport);
            SDL_SetGPUScissor(renderPass, &draw.scissor);
            SDL_BindGPUVertexBuffers(
                renderPass, 0, draw.buffers, draw.buffersCount
            );
            if (draw.indexed) {
                SDL_BindGPUIndexBuffer(
                    renderPass, &draw.index, SDL_GPU_INDEXELEMENTSIZE_32BIT
                );
            }
            if (draw.vertexSamplers) {
                SDL_BindGPUVertexSamplers(
                    renderPass,
                    0,
                    pass.samplers.data() + draw.samplersOffset,
                    draw.vertexSamplers
                );
            }
            if (draw.fragmentSamplers) {
                SDL_BindGPUFragmentSamplers(
                    renderPass,
                    0,
                    pass.samplers.data() + draw.samplersOffset +
                        draw.vertexSamplers,
                    draw.fragmentSamplers
                );
            }
            if (draw.vertexUniforms >= 0) {
                pushUniforms(
                    cmd,
                    false,
                    pass.uniforms.data() + draw.vertexUniforms,
                    draw.vertexUniformsSize
                );
            }
            if (draw.fragmentUniforms >= 0) {
                pushUniforms(
                    cmd,
                    true,
                    pass.uniforms.data() + draw.fragmentUniforms,
                    draw.fragmentUniformsSize
                );
            }
            if (draw.indexed) {
                SDL_DrawGPUIndexedPrimitives(
                    renderPass, draw.count, draw.instances, 0, 0, 0
                );
            } else {
                SDL_DrawGPUPrimitives(
                    renderPass, draw.count, draw.instances, 0, 0
                );
            }
        }
    }

    /// @brief Flush the pass if it uses the resource being modified
    void beforeWrite(uint64_t passUse) {
        if (passUse == passSerial && pass.hasWork()) {
            flushPass();
        }
    }

    // Textures

    SDL_GPUTextureFormat toSdl(TextureFormat format) const {
        switch (format) {
            case TextureFormat::RGB8:
            case TextureFormat::RGBA8:
                return SDL_GPU_TEXTUREFORMAT_R8G8B8A8_UNORM;
            case TextureFormat::R8:
                return SDL_GPU_TEXTUREFORMAT_R8_UNORM;
            case TextureFormat::R16F:
                return SDL_GPU_TEXTUREFORMAT_R16_FLOAT;
            case TextureFormat::RGB16F:
            case TextureFormat::RGBA16F:
                return SDL_GPU_TEXTUREFORMAT_R16G16B16A16_FLOAT;
            case TextureFormat::DEPTH24:
                return depthFormat;
        }
        return SDL_GPU_TEXTUREFORMAT_R8G8B8A8_UNORM;
    }

    void allocateTexture(TextureRes& res) {
        const auto& desc = res.desc;
        SDL_GPUTextureCreateInfo info {};
        const bool cubemap = desc.type == TextureType::CUBEMAP;
        info.type = cubemap ? SDL_GPU_TEXTURETYPE_CUBE : SDL_GPU_TEXTURETYPE_2D;
        info.format = res.format;
        info.usage = is_depth(desc.format)
                         ? SDL_GPU_TEXTUREUSAGE_DEPTH_STENCIL_TARGET |
                               SDL_GPU_TEXTUREUSAGE_SAMPLER
                         : SDL_GPU_TEXTUREUSAGE_COLOR_TARGET |
                               SDL_GPU_TEXTUREUSAGE_SAMPLER;
        info.width = std::max(desc.width, 1U);
        info.height = std::max(desc.height, 1U);
        info.layer_count_or_depth = cubemap ? 6 : 1;
        // same as GL_TEXTURE_MAX_LEVEL 1; a 1x1 texture has no second level
        res.levels =
            desc.mipmaps && std::max(info.width, info.height) > 1 ? 2 : 1;
        info.num_levels = res.levels;
        info.sample_count = SDL_GPU_SAMPLECOUNT_1;
        res.texture = SDL_CreateGPUTexture(device, &info);
        if (res.texture == nullptr) {
            throw std::runtime_error(
                std::string("could not create texture: ") + SDL_GetError()
            );
        }
    }

    void uploadTexture(
        TextureRes& res,
        uint32_t layer,
        uint x,
        uint y,
        uint w,
        uint h,
        const void* data
    ) {
        if (w == 0 || h == 0) {
            return;
        }
        beforeWrite(res.passUse);
        const auto alloc =
            allocTransfer(w * h * texel_size(res.desc.format));
        convert_pixels(res.desc.format, data, alloc.data, w * h);
        SDL_GPUTexture* texture = res.texture;
        pending.push_back(PendingOp {
            true, [=](SDL_GPUCommandBuffer*, SDL_GPUCopyPass* copyPass) {
                SDL_GPUTextureTransferInfo src {};
                src.transfer_buffer = alloc.buffer;
                src.offset = alloc.offset;
                src.pixels_per_row = w;
                src.rows_per_layer = h;
                SDL_GPUTextureRegion dst {};
                dst.texture = texture;
                dst.layer = layer;
                dst.x = x;
                dst.y = y;
                dst.w = w;
                dst.h = h;
                dst.d = 1;
                SDL_UploadToGPUTexture(copyPass, &src, &dst, false);
            }});
    }

    void uploadAllLayers(TextureRes& res, const void* data) {
        const uint32_t layers =
            res.desc.type == TextureType::CUBEMAP ? 6 : 1;
        for (uint32_t layer = 0; layer < layers; layer++) {
            uploadTexture(
                res, layer, 0, 0, res.desc.width, res.desc.height, data
            );
        }
    }

    SDL_GPUSampler* getSampler(const TextureDesc& desc) {
        const uint32_t key = static_cast<uint32_t>(desc.minFilter) |
                             static_cast<uint32_t>(desc.magFilter) << 4 |
                             static_cast<uint32_t>(desc.wrap) << 8 |
                             static_cast<uint32_t>(desc.depthCompare) << 12;
        const auto found = samplers.find(key);
        if (found != samplers.end()) {
            return found->second;
        }
        SDL_GPUSamplerCreateInfo info {};
        info.min_filter = desc.minFilter == TextureFilter::NEAREST
                              ? SDL_GPU_FILTER_NEAREST
                              : SDL_GPU_FILTER_LINEAR;
        info.mag_filter = desc.magFilter == TextureFilter::NEAREST
                              ? SDL_GPU_FILTER_NEAREST
                              : SDL_GPU_FILTER_LINEAR;
        info.mipmap_mode = SDL_GPU_SAMPLERMIPMAPMODE_NEAREST;
        const auto address = desc.wrap == TextureWrap::REPEAT
                                 ? SDL_GPU_SAMPLERADDRESSMODE_REPEAT
                                 : SDL_GPU_SAMPLERADDRESSMODE_CLAMP_TO_EDGE;
        info.address_mode_u = address;
        info.address_mode_v = address;
        info.address_mode_w = address;
        info.min_lod = 0.0f;
        info.max_lod = desc.minFilter == TextureFilter::LINEAR_MIPMAP_NEAREST
                           ? 1000.0f
                           : 0.0f;
        info.enable_compare = desc.depthCompare;
        info.compare_op = SDL_GPU_COMPAREOP_LESS_OR_EQUAL;
        auto sampler = SDL_CreateGPUSampler(device, &info);
        if (sampler == nullptr) {
            throw std::runtime_error(
                std::string("could not create sampler: ") + SDL_GetError()
            );
        }
        samplers[key] = sampler;
        return sampler;
    }

    std::vector<uint8_t> download(
        TextureRes& res, uint32_t layer, uint w, uint h
    ) {
        flushPass();
        executePending();
        const uint32_t size = w * h * texel_size(res.desc.format);
        SDL_GPUTransferBufferCreateInfo info {};
        info.usage = SDL_GPU_TRANSFERBUFFERUSAGE_DOWNLOAD;
        info.size = size;
        auto transfer = SDL_CreateGPUTransferBuffer(device, &info);

        auto cmd = commandBuffer();
        auto copyPass = SDL_BeginGPUCopyPass(cmd);
        SDL_GPUTextureRegion src {};
        src.texture = res.texture;
        src.layer = layer;
        src.w = w;
        src.h = h;
        src.d = 1;
        SDL_GPUTextureTransferInfo dst {};
        dst.transfer_buffer = transfer;
        SDL_DownloadFromGPUTexture(copyPass, &src, &dst);
        SDL_EndGPUCopyPass(copyPass);
        auto fence = SDL_SubmitGPUCommandBufferAndAcquireFence(cmd);
        commands = nullptr;
        if (fence) {
            SDL_WaitForGPUFences(device, true, &fence, 1);
            SDL_ReleaseGPUFence(device, fence);
        }
        releaseBuried();

        std::vector<uint8_t> bytes(size);
        auto mapped = SDL_MapGPUTransferBuffer(device, transfer, false);
        if (mapped) {
            std::memcpy(bytes.data(), mapped, size);
            SDL_UnmapGPUTransferBuffer(device, transfer);
        }
        SDL_ReleaseGPUTransferBuffer(device, transfer);
        return bytes;
    }

    // Buffers

    /// @return offset of the written data
    uint32_t writeBuffer(
        BufferRes& res,
        uint32_t size,
        bool streaming,
        const std::function<void(uint8_t*)>& fill
    ) {
        size = align_up(size, BUFFER_ALIGNMENT);
        if (res.frame != frameIndex) {
            beforeWrite(res.passUse);
            res.cursor = 0;
            res.frame = frameIndex;
        }
        if (res.buffer == nullptr || res.cursor + size > res.capacity) {
            if (res.buffer) {
                auto buffer = res.buffer;
                bury([this, buffer]() { SDL_ReleaseGPUBuffer(device, buffer); });
            }
            res.capacity =
                streaming ? std::max({size, res.capacity * 2, 16384U}) : size;
            SDL_GPUBufferCreateInfo info {};
            info.usage = res.usage;
            info.size = res.capacity;
            res.buffer = SDL_CreateGPUBuffer(device, &info);
            if (res.buffer == nullptr) {
                throw std::runtime_error(
                    std::string("could not create buffer: ") + SDL_GetError()
                );
            }
            res.cursor = 0;
        }
        const uint32_t offset = res.cursor;
        res.cursor += size;

        const auto alloc = allocTransfer(size);
        fill(alloc.data);
        SDL_GPUBuffer* buffer = res.buffer;
        pending.push_back(PendingOp {
            true, [=](SDL_GPUCommandBuffer*, SDL_GPUCopyPass* copyPass) {
                SDL_GPUTransferBufferLocation src {alloc.buffer, alloc.offset};
                SDL_GPUBufferRegion dst {buffer, offset, size};
                SDL_UploadToGPUBuffer(copyPass, &src, &dst, false);
            }});
        return offset;
    }

    // Drawing

    SDL_GPUShader* createShader(
        const StageInfo& info, SDL_GPUShaderStage stage
    ) {
        SDL_GPUShaderCreateInfo create {};
        create.code = info.code.data();
        create.code_size = info.code.size();
        create.entrypoint = "main";
        create.format = shaderTarget == ShaderTarget::SPIRV
                            ? SDL_GPU_SHADERFORMAT_SPIRV
                            : SDL_GPU_SHADERFORMAT_DXBC;
        create.stage = stage;
        create.num_samplers = info.samplers.size();
        create.num_uniform_buffers = info.uniformBlockSize ? 1 : 0;
        auto shader = SDL_CreateGPUShader(device, &create);
        if (shader == nullptr) {
            throw std::runtime_error(
                std::string("could not create shader: ") + SDL_GetError()
            );
        }
        return shader;
    }

    SDL_GPUGraphicsPipeline* getPipeline(
        uint programId,
        const ProgramRes& program,
        const MeshRes& mesh,
        const InstancesView* instances,
        DrawPrimitive primitive,
        const FramebufferRes& fb
    ) {
        std::string key;
        auto put = [&key](uint32_t value) {
            key.append(reinterpret_cast<const char*>(&value), sizeof(value));
        };
        put(programId);
        put(static_cast<uint32_t>(primitive));
        put(static_cast<uint32_t>(blendMode));
        put(static_cast<uint32_t>(depthTest) | static_cast<uint32_t>(depthMask) << 1 |
            static_cast<uint32_t>(cullFace) << 2);
        put(mesh.stride);
        for (const auto& attr : mesh.attributes) {
            put(static_cast<uint32_t>(attr.type) | attr.normalized << 8 |
                attr.count << 16);
        }
        if (instances) {
            put(0xFFFFFFFF);
            put(instances->stride);
            for (int i = 0; instances->attributes[i].count; i++) {
                const auto& attr = instances->attributes[i];
                put(static_cast<uint32_t>(attr.type) | attr.normalized << 8 |
                    attr.count << 16);
            }
        }
        put(0xFFFFFFFE);
        for (uint color : fb.colors) {
            put(textures.at(color).format);
        }
        put(fb.depth ? textures.at(fb.depth).format : 0xFFFFFFFF);

        const auto found = pipelines.find(key);
        if (found != pipelines.end()) {
            return found->second.pipeline;
        }

        std::vector<SDL_GPUVertexBufferDescription> buffers;
        std::vector<SDL_GPUVertexAttribute> attributes;
        SDL_GPUVertexBufferDescription vertexBuffer {};
        vertexBuffer.slot = 0;
        vertexBuffer.pitch = mesh.stride;
        vertexBuffer.input_rate = SDL_GPU_VERTEXINPUTRATE_VERTEX;
        buffers.push_back(vertexBuffer);
        uint32_t offset = 0;
        for (const auto& attr : mesh.attributes) {
            SDL_GPUVertexAttribute attribute {};
            attribute.location = attributes.size();
            attribute.buffer_slot = 0;
            attribute.format = to_sdl(attr);
            attribute.offset = offset;
            attributes.push_back(attribute);
            offset += attr.size();
        }
        if (instances) {
            SDL_GPUVertexBufferDescription instanceBuffer {};
            instanceBuffer.slot = 1;
            instanceBuffer.pitch = instances->stride;
            instanceBuffer.input_rate = SDL_GPU_VERTEXINPUTRATE_INSTANCE;
            buffers.push_back(instanceBuffer);
            offset = 0;
            for (int i = 0; instances->attributes[i].count; i++) {
                const auto& attr = instances->attributes[i];
                SDL_GPUVertexAttribute attribute {};
                attribute.location = attributes.size();
                attribute.buffer_slot = 1;
                attribute.format = to_sdl(attr);
                attribute.offset = offset;
                attributes.push_back(attribute);
                offset += attr.size();
            }
        }

        // inputs not provided by the mesh read zeros
        bool zeroInputs = false;
        for (const auto& input : program.vertexInfo.inputs) {
            if (input.location < attributes.size()) {
                continue;
            }
            static const SDL_GPUVertexElementFormat floats[] {
                SDL_GPU_VERTEXELEMENTFORMAT_FLOAT,
                SDL_GPU_VERTEXELEMENTFORMAT_FLOAT2,
                SDL_GPU_VERTEXELEMENTFORMAT_FLOAT3,
                SDL_GPU_VERTEXELEMENTFORMAT_FLOAT4};
            static const SDL_GPUVertexElementFormat ints[] {
                SDL_GPU_VERTEXELEMENTFORMAT_INT,
                SDL_GPU_VERTEXELEMENTFORMAT_INT2,
                SDL_GPU_VERTEXELEMENTFORMAT_INT3,
                SDL_GPU_VERTEXELEMENTFORMAT_INT4};
            const uint32_t components =
                std::clamp<uint32_t>(input.components, 1, 4) - 1;
            SDL_GPUVertexAttribute attribute {};
            attribute.location = input.location;
            attribute.buffer_slot = 2;
            attribute.format =
                input.integer ? ints[components] : floats[components];
            attributes.push_back(attribute);
            zeroInputs = true;
        }
        if (zeroInputs) {
            SDL_GPUVertexBufferDescription zeros {};
            zeros.slot = 2;
            zeros.pitch = 0;
            zeros.input_rate = SDL_GPU_VERTEXINPUTRATE_VERTEX;
            buffers.push_back(zeros);
        }

        std::vector<SDL_GPUColorTargetDescription> targets;
        for (uint color : fb.colors) {
            SDL_GPUColorTargetDescription target {};
            target.format = textures.at(color).format;
            target.blend_state = to_sdl(blendMode);
            targets.push_back(target);
        }

        SDL_GPUGraphicsPipelineCreateInfo info {};
        info.vertex_shader = program.vertex;
        info.fragment_shader = program.fragment;
        info.vertex_input_state.vertex_buffer_descriptions = buffers.data();
        info.vertex_input_state.num_vertex_buffers = buffers.size();
        info.vertex_input_state.vertex_attributes = attributes.data();
        info.vertex_input_state.num_vertex_attributes = attributes.size();
        info.primitive_type = to_sdl(primitive);
        info.rasterizer_state.fill_mode = SDL_GPU_FILLMODE_FILL;
        info.rasterizer_state.cull_mode =
            cullFace ? SDL_GPU_CULLMODE_BACK : SDL_GPU_CULLMODE_NONE;
        info.rasterizer_state.front_face = frontFace;
        info.rasterizer_state.enable_depth_clip = true;
        info.multisample_state.sample_count = SDL_GPU_SAMPLECOUNT_1;
        info.depth_stencil_state.compare_op = SDL_GPU_COMPAREOP_LESS;
        info.depth_stencil_state.enable_depth_test = fb.depth && depthTest;
        info.depth_stencil_state.enable_depth_write =
            fb.depth && depthTest && depthMask;
        info.target_info.color_target_descriptions = targets.data();
        info.target_info.num_color_targets = targets.size();
        info.target_info.has_depth_stencil_target = fb.depth != 0;
        info.target_info.depth_stencil_format =
            fb.depth ? textures.at(fb.depth).format
                     : SDL_GPU_TEXTUREFORMAT_INVALID;

        auto pipeline = SDL_CreateGPUGraphicsPipeline(device, &info);
        if (pipeline == nullptr) {
            throw std::runtime_error(
                std::string("could not create pipeline: ") + SDL_GetError()
            );
        }
        pipelines[key] = PipelineRes {programId, pipeline};
        return pipeline;
    }

    SDL_GPUTextureSamplerBinding samplerBinding(
        const SamplerInfo& sampler, uint32_t unit
    ) {
        uint id = 0;
        if (unit < MAX_TEXTURE_UNITS) {
            id = sampler.cubemap ? boundCubemaps[unit] : bound2D[unit];
        }
        auto found = textures.find(id);
        if (id == 0 || found == textures.end()) {
            found = textures.find(
                sampler.shadow
                    ? dummyDepth
                    : (sampler.cubemap ? dummyCubemap : dummyTexture)
            );
        }
        auto& texture = found->second;
        texture.passUse = passSerial;
        auto desc = texture.desc;
        desc.depthCompare = sampler.shadow;
        return SDL_GPUTextureSamplerBinding {
            texture.texture, getSampler(desc)};
    }

    void recordDraw(
        const MeshRes& mesh,
        DrawPrimitive primitive,
        DrawCmd& draw,
        const InstancesView* instances
    ) {
        if (currentProgram == 0 || draw.count == 0) {
            return;
        }
        auto& program = *programs.at(currentProgram);
        const auto& fb = getFramebuffer(pass.framebuffer);
        const auto size = targetSize(fb);

        draw.viewport = SDL_GPUViewport {
            0.0f,
            0.0f,
            static_cast<float>(viewport.x),
            static_cast<float>(viewport.y),
            0.0f,
            1.0f};
        if (scissorTest) {
            const int x0 = std::max(scissor.x, 0);
            const int y0 = std::max(scissor.y, 0);
            const int x1 = std::min<int>(scissor.x + scissor.w, size.x);
            const int y1 = std::min<int>(scissor.y + scissor.h, size.y);
            if (x1 <= x0 || y1 <= y0) {
                return;
            }
            draw.scissor = SDL_Rect {x0, y0, x1 - x0, y1 - y0};
        } else {
            draw.scissor = SDL_Rect {
                0, 0, static_cast<int>(size.x), static_cast<int>(size.y)};
        }

        try {
            draw.pipeline = getPipeline(
                currentProgram, program, mesh, instances, primitive, fb
            );
        } catch (const std::runtime_error& err) {
            logger.error() << err.what() << " (" << program.name << ")";
            return;
        }

        draw.vertexUniforms = -1;
        draw.fragmentUniforms = -1;
        draw.vertexUniformsSize = 0;
        draw.fragmentUniformsSize = 0;
        if (pass.lastProgram != currentProgram ||
            pass.lastVersion != program.version) {
            pass.lastProgram = currentProgram;
            pass.lastVersion = program.version;
            auto snapshot = [this](const std::vector<uint8_t>& data) {
                const int64_t offset = pass.uniforms.size();
                pass.uniforms.insert(
                    pass.uniforms.end(), data.begin(), data.end()
                );
                return offset;
            };
            if (!program.vertexData.empty()) {
                draw.vertexUniforms = snapshot(program.vertexData);
                draw.vertexUniformsSize = program.vertexData.size();
            }
            if (!program.fragmentData.empty()) {
                draw.fragmentUniforms = snapshot(program.fragmentData);
                draw.fragmentUniformsSize = program.fragmentData.size();
            }
        }

        if (draw.buffersCount < 2) {
            draw.buffers[1] = {zeroBuffer, 0};
        }
        draw.buffers[2] = {zeroBuffer, 0};
        draw.buffersCount = 3;

        draw.samplersOffset = pass.samplers.size();
        draw.vertexSamplers = program.vertexInfo.samplers.size();
        draw.fragmentSamplers = program.fragmentInfo.samplers.size();
        for (const auto& sampler : program.vertexInfo.samplers) {
            pass.samplers.push_back(
                samplerBinding(sampler, program.vertexUnits[sampler.binding])
            );
        }
        for (const auto& sampler : program.fragmentInfo.samplers) {
            pass.samplers.push_back(samplerBinding(
                sampler, program.fragmentUnits[sampler.binding]
            ));
        }
        markTargetsUsed();
        pass.draws.push_back(draw);
    }
public:
    GPUDevice(SDL_Window* window, SDL_GPUDevice* device, ShaderTarget target)
        : window(window), device(device), shaderTarget(target) {
        const auto usage = SDL_GPU_TEXTUREUSAGE_DEPTH_STENCIL_TARGET |
                           SDL_GPU_TEXTUREUSAGE_SAMPLER;
        depthFormat = SDL_GPUTextureSupportsFormat(
                          device,
                          SDL_GPU_TEXTUREFORMAT_D24_UNORM,
                          SDL_GPU_TEXTURETYPE_2D,
                          usage
                      )
                          ? SDL_GPU_TEXTUREFORMAT_D24_UNORM
                          : SDL_GPU_TEXTUREFORMAT_D32_FLOAT;
        Texture::MAX_RESOLUTION = 16384;
        logger.info() << "GPU driver: " << SDL_GetGPUDeviceDriver(device);

        int width = 1;
        int height = 1;
        SDL_GetWindowSizeInPixels(window, &width, &height);
        TextureDesc desc {};
        desc.width = std::max(width, 1);
        desc.height = std::max(height, 1);
        backColor = createTexture(desc, nullptr);
        desc.format = TextureFormat::DEPTH24;
        backDepth = createTexture(desc, nullptr);
        framebuffers[0] = FramebufferRes {{backColor}, {0}, backDepth};
        viewport = {desc.width, desc.height};

        SDL_GPUBufferCreateInfo zeroInfo {};
        zeroInfo.usage = SDL_GPU_BUFFERUSAGE_VERTEX;
        zeroInfo.size = 64;
        zeroBuffer = SDL_CreateGPUBuffer(device, &zeroInfo);
        const auto zeroAlloc = allocTransfer(zeroInfo.size);
        std::memset(zeroAlloc.data, 0, zeroInfo.size);
        SDL_GPUBuffer* zeroTarget = zeroBuffer;
        pending.push_back(PendingOp {
            true, [=](SDL_GPUCommandBuffer*, SDL_GPUCopyPass* copyPass) {
                SDL_GPUTransferBufferLocation src {zeroAlloc.buffer, zeroAlloc.offset};
                SDL_GPUBufferRegion dst {zeroTarget, 0, 64};
                SDL_UploadToGPUBuffer(copyPass, &src, &dst, false);
            }});

        const uint8_t black[4] {0, 0, 0, 255};
        TextureDesc dummy {};
        dummy.width = 1;
        dummy.height = 1;
        dummyTexture = createTexture(dummy, black);
        dummy.type = TextureType::CUBEMAP;
        dummyCubemap = createTexture(dummy, black);
        dummy.type = TextureType::TEXTURE_2D;
        dummy.format = TextureFormat::DEPTH24;
        dummyDepth = createTexture(dummy, nullptr);
        uint dummyFbo = createFramebuffer({{}, dummyDepth});
        bindFramebuffer(dummyFbo);
        bool mask = depthMask;
        depthMask = true;
        clear(false, true);
        depthMask = mask;
        bindFramebuffer(0);
        destroyFramebuffer(dummyFbo);
        setVSync(true);
    }

    ~GPUDevice() override {
        shutdown();
    }

    void shutdown() override {
        if (!alive) {
            return;
        }
        try {
            flushPass();
            executePending();
        } catch (const std::exception& err) {
            logger.error() << err.what();
        }
        if (commands) {
            SDL_SubmitGPUCommandBuffer(commands);
            commands = nullptr;
        }
        SDL_WaitForGPUIdle(device);
        unmapTransfers();
        releaseBuried();
        for (auto& [_, texture] : textures) {
            SDL_ReleaseGPUTexture(device, texture.texture);
        }
        for (auto& [_, mesh] : meshes) {
            SDL_ReleaseGPUBuffer(device, mesh.buffer.buffer);
            SDL_ReleaseGPUBuffer(device, mesh.indexBuffer.buffer);
        }
        for (auto& [_, buffer] : instanceBuffers) {
            SDL_ReleaseGPUBuffer(device, buffer.buffer.buffer);
        }
        for (auto& [_, pipeline] : pipelines) {
            SDL_ReleaseGPUGraphicsPipeline(device, pipeline.pipeline);
        }
        for (auto& [_, program] : programs) {
            SDL_ReleaseGPUShader(device, program->vertex);
            SDL_ReleaseGPUShader(device, program->fragment);
        }
        for (auto& [_, sampler] : samplers) {
            SDL_ReleaseGPUSampler(device, sampler);
        }
        SDL_ReleaseGPUBuffer(device, zeroBuffer);
        for (auto& chunk : transferChunks) {
            SDL_ReleaseGPUTransferBuffer(device, chunk.buffer);
        }
        textures.clear();
        meshes.clear();
        instanceBuffers.clear();
        pipelines.clear();
        programs.clear();
        samplers.clear();
        transferChunks.clear();
        SDL_ReleaseWindowFromGPUDevice(device, window);
        SDL_DestroyGPUDevice(device);
        device = nullptr;
        alive = false;
    }

    void present() override {
        flushPass();
        executePending();
        auto cmd = commandBuffer();
        SDL_GPUTexture* swapchain = nullptr;
        Uint32 width = 0;
        Uint32 height = 0;
        if (SDL_WaitAndAcquireGPUSwapchainTexture(
                cmd, window, &swapchain, &width, &height
            ) &&
            swapchain) {
            const auto& back = textures.at(backColor);
            SDL_GPUBlitInfo blit {};
            blit.source.texture = back.texture;
            blit.source.w = back.desc.width;
            blit.source.h = back.desc.height;
            blit.destination.texture = swapchain;
            blit.destination.w = width;
            blit.destination.h = height;
            blit.load_op = SDL_GPU_LOADOP_DONT_CARE;
            blit.flip_mode = SDL_FLIP_VERTICAL;
            blit.filter = SDL_GPU_FILTER_NEAREST;
            SDL_BlitGPUTexture(cmd, &blit);
        }
        SDL_SubmitGPUCommandBuffer(cmd);
        commands = nullptr;
        releaseBuried();
        frameIndex++;

        int w = 1;
        int h = 1;
        SDL_GetWindowSizeInPixels(window, &w, &h);
        w = std::max(w, 1);
        h = std::max(h, 1);
        const auto& back = textures.at(backColor).desc;
        if (back.width != static_cast<uint>(w) ||
            back.height != static_cast<uint>(h)) {
            reloadTexture(backColor, w, h, nullptr);
            reloadTexture(backDepth, w, h, nullptr);
        }
    }

    void setVSync(bool flag) override {
        SDL_GPUPresentMode mode = SDL_GPU_PRESENTMODE_VSYNC;
        if (!flag) {
            if (SDL_WindowSupportsGPUPresentMode(
                    device, window, SDL_GPU_PRESENTMODE_IMMEDIATE
                )) {
                mode = SDL_GPU_PRESENTMODE_IMMEDIATE;
            } else if (SDL_WindowSupportsGPUPresentMode(
                           device, window, SDL_GPU_PRESENTMODE_MAILBOX
                       )) {
                mode = SDL_GPU_PRESENTMODE_MAILBOX;
            }
        }
        SDL_SetGPUSwapchainParameters(
            device, window, SDL_GPU_SWAPCHAINCOMPOSITION_SDR, mode
        );
    }

    uint createTexture(const TextureDesc& desc, const void* data) override {
        TextureRes res {};
        res.desc = desc;
        res.format = toSdl(desc.format);
        allocateTexture(res);
        const uint id = nextId++;
        auto& stored = textures[id] = res;
        if (data) {
            uploadAllLayers(stored, data);
            if (desc.mipmaps) {
                generateMipmaps(id);
            }
        }
        return id;
    }

    void destroyTexture(uint texture) override {
        if (!alive) {
            return;
        }
        const auto found = textures.find(texture);
        if (found == textures.end()) {
            return;
        }
        auto sdlTexture = found->second.texture;
        bury([this, sdlTexture]() { SDL_ReleaseGPUTexture(device, sdlTexture); });
        textures.erase(found);
    }

    void reloadTexture(
        uint texture, uint width, uint height, const void* data
    ) override {
        auto& res = textures.at(texture);
        beforeWrite(res.passUse);
        auto old = res.texture;
        bury([this, old]() { SDL_ReleaseGPUTexture(device, old); });
        res.desc.width = width;
        res.desc.height = height;
        allocateTexture(res);
        if (data) {
            uploadAllLayers(res, data);
            if (res.desc.mipmaps) {
                generateMipmaps(texture);
            }
        }
    }

    void updateTexture(
        uint texture, uint x, uint y, uint w, uint h, const void* data
    ) override {
        uploadTexture(textures.at(texture), 0, x, y, w, h, data);
    }

    void setTextureFilter(
        uint texture, TextureFilter min, TextureFilter mag
    ) override {
        auto& desc = textures.at(texture).desc;
        desc.minFilter = min;
        desc.magFilter = mag;
    }

    void generateMipmaps(uint texture) override {
        auto& res = textures.at(texture);
        if (res.levels < 2) {
            return;
        }
        beforeWrite(res.passUse);
        SDL_GPUTexture* sdlTexture = res.texture;
        const uint32_t blits = (res.levels - 1) *
                               (res.desc.type == TextureType::CUBEMAP ? 6 : 1);
        pending.push_back(PendingOp {
            false,
            [this, sdlTexture, blits](
                SDL_GPUCommandBuffer* cmd, SDL_GPUCopyPass*
            ) {
                reserveBlitUniforms(cmd, blits);
                SDL_GenerateMipmapsForGPUTexture(cmd, sdlTexture);
            }});
    }

    void readTexture(uint texture, ImageFormat format, ubyte* dst) override {
        auto& res = textures.at(texture);
        const uint w = res.desc.width;
        const uint h = res.desc.height;
        const auto bytes = download(res, 0, w, h);
        const bool rgba = format == ImageFormat::RGBA8888;
        if (texel_size(res.desc.format) != 4) {
            return;
        }
        for (size_t i = 0; i < static_cast<size_t>(w) * h; i++) {
            const uint8_t* src = bytes.data() + i * 4;
            if (rgba) {
                std::memcpy(dst + i * 4, src, 4);
            } else {
                std::memcpy(dst + i * 3, src, 3);
            }
        }
    }

    void copyTextureRegion(
        uint src,
        uint dst,
        const glm::ivec2& srcPos,
        const glm::ivec2& dstPos,
        const glm::ivec2& size
    ) override {
        auto& srcRes = textures.at(src);
        auto& dstRes = textures.at(dst);
        beforeWrite(srcRes.passUse);
        beforeWrite(dstRes.passUse);
        SDL_GPUTexture* srcTexture = srcRes.texture;
        SDL_GPUTexture* dstTexture = dstRes.texture;
        pending.push_back(PendingOp {
            true, [=](SDL_GPUCommandBuffer*, SDL_GPUCopyPass* copyPass) {
                SDL_GPUTextureLocation from {};
                from.texture = srcTexture;
                from.x = srcPos.x;
                from.y = srcPos.y;
                SDL_GPUTextureLocation to {};
                to.texture = dstTexture;
                to.x = dstPos.x;
                to.y = dstPos.y;
                SDL_CopyGPUTextureToTexture(
                    copyPass, &from, &to, size.x, size.y, 1, false
                );
            }});
    }

    void setTextureUnit(uint unit) override {
        textureUnit = std::min(unit, MAX_TEXTURE_UNITS - 1);
    }

    void bindTexture(TextureType type, uint texture) override {
        if (type == TextureType::CUBEMAP) {
            boundCubemaps[textureUnit] = texture;
        } else {
            bound2D[textureUnit] = texture;
        }
    }

    uint createFramebuffer(const FramebufferDesc& desc) override {
        const uint id = nextId++;
        FramebufferRes res {};
        res.colors = desc.colors;
        res.layers.resize(desc.colors.size(), 0);
        res.depth = desc.depth;
        framebuffers[id] = std::move(res);
        return id;
    }

    void destroyFramebuffer(uint framebuffer) override {
        if (!alive || framebuffer == 0) {
            return;
        }
        if (pass.framebuffer == framebuffer) {
            flushPass();
            pass.framebuffer = 0;
        }
        framebuffers.erase(framebuffer);
    }

    void bindFramebuffer(uint framebuffer) override {
        if (pass.framebuffer == framebuffer) {
            return;
        }
        flushPass();
        pass.framebuffer = framebuffer;
    }

    void attachCubemapFace(uint cubemap, uint face) override {
        flushPass();
        auto& fb = framebuffers.at(pass.framebuffer);
        if (fb.colors.empty()) {
            fb.colors.push_back(cubemap);
            fb.layers.push_back(face);
        } else {
            fb.colors[0] = cubemap;
            fb.layers[0] = face;
        }
    }

    void copyDepth(uint src, uint dst, uint width, uint height) override {
        flushPass();
        const uint srcDepth = getFramebuffer(src).depth;
        const uint dstDepth = getFramebuffer(dst).depth;
        if (srcDepth && dstDepth) {
            SDL_GPUTexture* from = textures.at(srcDepth).texture;
            SDL_GPUTexture* to = textures.at(dstDepth).texture;
            pending.push_back(PendingOp {
                true, [=](SDL_GPUCommandBuffer*, SDL_GPUCopyPass* copyPass) {
                    SDL_GPUTextureLocation srcLocation {};
                    srcLocation.texture = from;
                    SDL_GPUTextureLocation dstLocation {};
                    dstLocation.texture = to;
                    SDL_CopyGPUTextureToTexture(
                        copyPass,
                        &srcLocation,
                        &dstLocation,
                        width,
                        height,
                        1,
                        false
                    );
                }});
        }
        pass.framebuffer = dst;
    }

    void readScreen(uint width, uint height, ubyte* dst) override {
        auto& res = textures.at(backColor);
        width = std::min(width, res.desc.width);
        height = std::min(height, res.desc.height);
        const auto bytes = download(res, 0, width, height);
        for (size_t i = 0; i < static_cast<size_t>(width) * height; i++) {
            std::memcpy(dst + i * 3, bytes.data() + i * 4, 3);
        }
    }

    void clear(bool color, bool depth) override {
        depth = depth && depthMask;
        if (!color && !depth) {
            return;
        }
        if (!pass.draws.empty()) {
            flushPass();
        }
        const auto& fb = getFramebuffer(pass.framebuffer);
        if (color) {
            for (size_t i = 0; i < fb.colors.size(); i++) {
                pass.clearMask |= 1U << i;
                pass.clearValues[i] = clearColorValue;
            }
        }
        if (depth && fb.depth) {
            pass.clearDepth = true;
        }
        markTargetsUsed();
    }

    void clearColor(const glm::vec4& color) override {
        if (!pass.draws.empty()) {
            flushPass();
        }
        if (getFramebuffer(pass.framebuffer).colors.empty()) {
            return;
        }
        pass.clearMask |= 1;
        pass.clearValues[0] = color;
        markTargetsUsed();
    }

    void setClearColor(const glm::vec4& color) override {
        clearColorValue = color;
    }

    glm::vec4 getClearColor() const override {
        return clearColorValue;
    }

    void setViewport(uint width, uint height) override {
        viewport = {std::max(width, 1U), std::max(height, 1U)};
    }

    glm::uvec2 getViewport() const override {
        return viewport;
    }

    void setScissorTest(bool flag) override {
        scissorTest = flag;
    }

    void setScissor(int x, int y, int width, int height) override {
        scissor = SDL_Rect {x, y, width, height};
    }

    void setDepthMask(bool flag) override {
        depthMask = flag;
    }

    void setDepthTest(bool flag) override {
        depthTest = flag;
    }

    void setCullFace(bool flag) override {
        cullFace = flag;
    }

    void setBlendMode(BlendMode mode) override {
        blendMode = mode;
    }

    void setLineWidth(float width) override {
        lineWidth = width;
    }

    float getLineWidth() const override {
        return lineWidth;
    }

    uint createMesh(const VertexAttribute* attributes, size_t stride) override {
        const uint id = nextId++;
        auto& mesh = meshes[id];
        for (int i = 0; attributes[i].count; i++) {
            mesh.attributes.push_back(attributes[i]);
        }
        mesh.stride = stride;
        return id;
    }

    void destroyMesh(uint mesh) override {
        if (!alive) {
            return;
        }
        const auto found = meshes.find(mesh);
        if (found == meshes.end()) {
            return;
        }
        for (auto buffer :
             {found->second.buffer.buffer, found->second.indexBuffer.buffer}) {
            if (buffer) {
                bury([this, buffer]() { SDL_ReleaseGPUBuffer(device, buffer); });
            }
        }
        meshes.erase(found);
    }

    void reloadMesh(
        uint mesh,
        const void* vertices,
        size_t size,
        const std::vector<IndexBufferData>& indices,
        bool streaming
    ) override {
        auto& res = meshes.at(mesh);
        res.indices.clear();
        res.hasVertices = size != 0;
        if (size == 0) {
            return;
        }
        res.vertexOffset =
            writeBuffer(res.buffer, size, streaming, [&](uint8_t* dst) {
                std::memcpy(dst, vertices, size);
            });

        uint32_t indicesSize = 0;
        for (const auto& buffer : indices) {
            indicesSize += align_up(
                buffer.indicesCount * sizeof(uint32_t), BUFFER_ALIGNMENT
            );
        }
        if (indicesSize == 0) {
            for (size_t i = 0; i < indices.size(); i++) {
                res.indices.emplace_back(0, 0);
            }
            return;
        }
        const uint32_t offset = writeBuffer(
            res.indexBuffer, indicesSize, streaming, [&](uint8_t* dst) {
                uint32_t position = 0;
                for (const auto& buffer : indices) {
                    const uint32_t bytes =
                        buffer.indicesCount * sizeof(uint32_t);
                    if (bytes) {
                        std::memcpy(dst + position, buffer.indices, bytes);
                    }
                    position += align_up(bytes, BUFFER_ALIGNMENT);
                }
            }
        );
        uint32_t position = offset;
        for (const auto& buffer : indices) {
            const uint32_t bytes = buffer.indicesCount * sizeof(uint32_t);
            res.indices.emplace_back(position, buffer.indicesCount);
            position += align_up(bytes, BUFFER_ALIGNMENT);
        }
    }

    void draw(uint mesh, DrawPrimitive primitive, size_t vertexCount) override {
        auto& res = meshes.at(mesh);
        if (!res.hasVertices) {
            return;
        }
        res.buffer.passUse = passSerial;
        DrawCmd draw {};
        draw.buffers[0] = {res.buffer.buffer, res.vertexOffset};
        draw.buffersCount = 1;
        draw.count = vertexCount;
        draw.instances = 1;
        recordDraw(res, primitive, draw, nullptr);
    }

    void drawIndexed(
        uint mesh, DrawPrimitive primitive, size_t indexBuffer
    ) override {
        auto& res = meshes.at(mesh);
        if (!res.hasVertices || indexBuffer >= res.indices.size() ||
            res.indices[indexBuffer].second == 0) {
            return;
        }
        res.buffer.passUse = passSerial;
        res.indexBuffer.passUse = passSerial;
        DrawCmd draw {};
        draw.buffers[0] = {res.buffer.buffer, res.vertexOffset};
        draw.buffersCount = 1;
        draw.indexed = true;
        draw.index = {res.indexBuffer.buffer, res.indices[indexBuffer].first};
        draw.count = res.indices[indexBuffer].second;
        draw.instances = 1;
        recordDraw(res, primitive, draw, nullptr);
    }

    void drawInstanced(
        uint mesh, size_t vertexCount, const InstancesView& instances
    ) override {
        auto& res = meshes.at(mesh);
        auto& instanceRes = instanceBuffers.at(instances.buffer);
        if (!res.hasVertices ||
            instanceRes.buffer.buffer == nullptr || instances.count == 0) {
            return;
        }
        res.buffer.passUse = passSerial;
        instanceRes.buffer.passUse = passSerial;
        DrawCmd draw {};
        draw.buffers[0] = {res.buffer.buffer, res.vertexOffset};
        draw.buffers[1] = {
            instanceRes.buffer.buffer,
            static_cast<Uint32>(
                instanceRes.offset + instances.first * instances.stride
            )};
        draw.buffersCount = 2;
        draw.count = vertexCount;
        draw.instances = instances.count;
        recordDraw(res, DrawPrimitive::triangle, draw, &instances);
    }

    uint createInstanceBuffer() override {
        const uint id = nextId++;
        instanceBuffers[id] = InstanceRes {};
        return id;
    }

    void destroyInstanceBuffer(uint buffer) override {
        if (!alive) {
            return;
        }
        const auto found = instanceBuffers.find(buffer);
        if (found == instanceBuffers.end()) {
            return;
        }
        if (auto sdlBuffer = found->second.buffer.buffer) {
            bury([this, sdlBuffer]() { SDL_ReleaseGPUBuffer(device, sdlBuffer); });
        }
        instanceBuffers.erase(found);
    }

    void reloadInstanceBuffer(
        uint buffer, const void* data, size_t size
    ) override {
        if (size == 0) {
            return;
        }
        auto& res = instanceBuffers.at(buffer);
        res.offset = writeBuffer(res.buffer, size, true, [&](uint8_t* dst) {
            std::memcpy(dst, data, size);
        });
    }

    uint createProgram(
        const ShaderSource& vertex, const ShaderSource& fragment
    ) override {
        auto compiled = compile_program(vertex, fragment, shaderTarget);
        auto program = std::make_unique<ProgramRes>();
        program->name = vertex.file;
        program->vertex =
            createShader(compiled.vertex, SDL_GPU_SHADERSTAGE_VERTEX);
        try {
            program->fragment =
                createShader(compiled.fragment, SDL_GPU_SHADERSTAGE_FRAGMENT);
        } catch (...) {
            SDL_ReleaseGPUShader(device, program->vertex);
            throw;
        }
        compiled.vertex.code.clear();
        compiled.fragment.code.clear();
        program->vertexInfo = std::move(compiled.vertex);
        program->fragmentInfo = std::move(compiled.fragment);
        program->vertexData.resize(program->vertexInfo.uniformBlockSize);
        program->fragmentData.resize(program->fragmentInfo.uniformBlockSize);
        program->vertexUnits.resize(program->vertexInfo.samplers.size());
        program->fragmentUnits.resize(program->fragmentInfo.samplers.size());
        const uint id = nextId++;
        programs[id] = std::move(program);
        return id;
    }

    void destroyProgram(uint program) override {
        if (!alive) {
            return;
        }
        const auto found = programs.find(program);
        if (found == programs.end()) {
            return;
        }
        auto vertex = found->second->vertex;
        auto fragment = found->second->fragment;
        bury([this, vertex, fragment]() {
            SDL_ReleaseGPUShader(device, vertex);
            SDL_ReleaseGPUShader(device, fragment);
        });
        for (auto it = pipelines.begin(); it != pipelines.end();) {
            if (it->second.program == program) {
                auto pipeline = it->second.pipeline;
                bury([this, pipeline]() {
                    SDL_ReleaseGPUGraphicsPipeline(device, pipeline);
                });
                it = pipelines.erase(it);
            } else {
                ++it;
            }
        }
        programs.erase(found);
        if (currentProgram == program) {
            currentProgram = 0;
        }
        if (pass.lastProgram == program) {
            pass.lastProgram = 0;
        }
    }

    void useProgram(uint program) override {
        currentProgram = programs.count(program) ? program : 0;
    }

    int getUniformLocation(uint programId, const std::string& name) override {
        auto& program = *programs.at(programId);
        const auto found = program.locationIds.find(name);
        if (found != program.locationIds.end()) {
            return found->second;
        }
        std::string baseName = name;
        uint32_t element = 0;
        const size_t bracket = name.find('[');
        if (bracket != std::string::npos) {
            baseName = name.substr(0, bracket);
            element = std::strtoul(name.c_str() + bracket + 1, nullptr, 10);
        }
        UniformLocation location {};
        location.element = element;
        auto findUniform = [&](const StageInfo& stage) {
            for (size_t i = 0; i < stage.uniforms.size(); i++) {
                if (stage.uniforms[i].name == baseName) {
                    return static_cast<int>(i);
                }
            }
            return -1;
        };
        // samplers arrays are split by the shader compiler
        const std::string samplerName =
            bracket == std::string::npos
                ? baseName
                : baseName + "_vc" + std::to_string(element);
        auto findSampler = [&](const StageInfo& stage) {
            for (const auto& sampler : stage.samplers) {
                if (sampler.name == samplerName) {
                    return static_cast<int>(sampler.binding);
                }
            }
            return -1;
        };
        location.vertex = findUniform(program.vertexInfo);
        location.fragment = findUniform(program.fragmentInfo);
        location.vertexSampler = findSampler(program.vertexInfo);
        location.fragmentSampler = findSampler(program.fragmentInfo);
        int id = -1;
        if (location.vertex >= 0 || location.fragment >= 0 ||
            location.vertexSampler >= 0 || location.fragmentSampler >= 0) {
            id = program.locations.size();
            program.locations.push_back(location);
        }
        program.locationIds[name] = id;
        return id;
    }

    void setUniform(
        int location, UniformType type, int count, const void* value
    ) override {
        if (location < 0 || currentProgram == 0) {
            return;
        }
        auto& program = *programs.at(currentProgram);
        if (static_cast<size_t>(location) >= program.locations.size()) {
            return;
        }
        const auto& loc = program.locations[location];
        if (loc.vertex >= 0) {
            write_uniform(
                program.vertexData,
                program.vertexInfo.uniforms[loc.vertex],
                loc.element,
                type,
                count,
                value
            );
        }
        if (loc.fragment >= 0) {
            write_uniform(
                program.fragmentData,
                program.fragmentInfo.uniforms[loc.fragment],
                loc.element,
                type,
                count,
                value
            );
        }
        if (type == UniformType::INT) {
            const int unit = *static_cast<const int*>(value);
            if (loc.vertexSampler >= 0) {
                program.vertexUnits[loc.vertexSampler] = unit;
            }
            if (loc.fragmentSampler >= 0) {
                program.fragmentUnits[loc.fragmentSampler] = unit;
            }
        }
        program.version++;
    }
};

std::unique_ptr<Device> gfx::sdlgpu::create_device(
    SDL_Window* window, const std::string& driver
) {
    const bool debug = SDL_getenv("VC_GPU_DEBUG") != nullptr;
    if (debug) {
        // validation messages are reported through SDL log
        SDL_SetLogPriority(SDL_LOG_CATEGORY_GPU, SDL_LOG_PRIORITY_VERBOSE);
        SDL_SetLogOutputFunction(
            [](void*, int, SDL_LogPriority priority, const char* message) {
                if (priority >= SDL_LOG_PRIORITY_WARN) {
                    logger.warning() << message;
                } else {
                    logger.info() << message;
                }
            },
            nullptr
        );
    }
    auto device = SDL_CreateGPUDevice(
        SDL_GPU_SHADERFORMAT_SPIRV | SDL_GPU_SHADERFORMAT_DXBC,
        debug,
        driver.c_str()
    );
    if (device == nullptr) {
        logger.error() << "could not create GPU device (" << driver
                       << "): " << SDL_GetError();
        return nullptr;
    }
    if (!SDL_ClaimWindowForGPUDevice(device, window)) {
        logger.error() << "could not claim window: " << SDL_GetError();
        SDL_DestroyGPUDevice(device);
        return nullptr;
    }
    const auto formats = SDL_GetGPUShaderFormats(device);
    const auto target = (formats & SDL_GPU_SHADERFORMAT_SPIRV)
                            ? ShaderTarget::SPIRV
                            : ShaderTarget::DXBC;
    try {
        return std::make_unique<GPUDevice>(window, device, target);
    } catch (const std::exception& err) {
        logger.error() << err.what();
        SDL_ReleaseWindowFromGPUDevice(device, window);
        SDL_DestroyGPUDevice(device);
        return nullptr;
    }
}
