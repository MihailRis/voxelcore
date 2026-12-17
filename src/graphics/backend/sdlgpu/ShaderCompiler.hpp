#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "graphics/backend/Device.hpp"

/// @brief Run-time translation of the engine GLSL shaders to formats
/// supported by SDL_GPU backends.
/// @details Shaders are compiled with Vulkan relaxed rules, so loose uniforms
/// are gathered into a single uniform block per stage. Descriptor sets and
/// bindings are remapped to the SDL_GPU layout, varyings locations are matched
/// by names. Clip space is converted to the [0, 1] depth range, vertical axis
/// is flipped so render targets have the same rows order as in OpenGL.
namespace gfx::sdlgpu {
    enum class ShaderTarget {
        /// @brief SPIR-V for Vulkan
        SPIRV,
        /// @brief Shader Model 5.1 bytecode for Direct3D 12
        DXBC,
    };

    struct UniformInfo {
        /// @brief Name without array index
        std::string name;
        UniformType type;
        uint32_t offset;
        /// @brief Array elements count (1 for non-arrays)
        uint32_t arraySize;
        uint32_t arrayStride;
        /// @brief Matrix column stride (0 for non-matrices)
        uint32_t matrixStride;
    };

    struct SamplerInfo {
        std::string name;
        uint32_t binding;
        bool cubemap;
        /// @brief Sampler with depth comparison
        bool shadow;
    };

    struct InputInfo {
        uint32_t location;
        uint32_t components;
        bool integer;
    };

    struct StageInfo {
        std::vector<uint8_t> code;
        std::vector<SamplerInfo> samplers;
        std::vector<UniformInfo> uniforms;
        /// @brief Vertex shader inputs
        std::vector<InputInfo> inputs;
        /// @brief Uniform block size in bytes (0 if there is no uniforms)
        uint32_t uniformBlockSize = 0;
    };

    struct CompiledProgram {
        StageInfo vertex;
        StageInfo fragment;
    };

    /// @throws std::runtime_error on compilation error
    CompiledProgram compile_program(
        const ShaderSource& vertex,
        const ShaderSource& fragment,
        ShaderTarget target
    );
}
