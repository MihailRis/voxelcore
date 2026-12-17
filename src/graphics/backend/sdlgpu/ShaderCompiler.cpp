#include "ShaderCompiler.hpp"

#include <SDL3/SDL.h>
#include <glslang/Public/ResourceLimits.h>
#include <glslang/Public/ShaderLang.h>
#include <glslang/SPIRV/GlslangToSpv.h>

#include <spirv_cross/spirv_cross.hpp>
#include <spirv_cross/spirv_hlsl.hpp>

#include <mutex>
#include <regex>
#include <stdexcept>
#include <unordered_map>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <d3dcompiler.h>
#endif

#include "debug/Logger.hpp"

using namespace gfx;
using namespace gfx::sdlgpu;

static debug::Logger logger("shader-compiler");

/// @brief Uniform block name used for loose uniforms
static constexpr const char* UNIFORM_BLOCK_NAME = "vc_Uniforms";

// SDL_GPU descriptor sets layout
static constexpr uint32_t VERTEX_SAMPLERS_SET = 0;
static constexpr uint32_t VERTEX_UNIFORMS_SET = 1;
static constexpr uint32_t FRAGMENT_SAMPLERS_SET = 2;
static constexpr uint32_t FRAGMENT_UNIFORMS_SET = 3;

static void init_glslang() {
    static std::once_flag flag;
    std::call_once(flag, []() { glslang::InitializeProcess(); });
}

/// @brief Replace samplers arrays with separate samplers named
/// <name>_vc<index> (SDL_GPU does not support arrays of samplers).
/// Only constant indices are supported.
static std::string split_sampler_arrays(const std::string& code) {
    static const std::regex declaration(
        R"(uniform\s+(\w*sampler\w*)\s+(\w+)\s*\[\s*(\d+)\s*\]\s*;)"
    );
    std::string result = code;
    std::smatch match;
    std::vector<std::string> names;
    while (std::regex_search(result, match, declaration)) {
        const std::string type = match[1];
        const std::string name = match[2];
        const int size = std::stoi(match[3]);
        std::string replacement;
        for (int i = 0; i < size; i++) {
            replacement += "uniform " + type + " " + name + "_vc" +
                           std::to_string(i) + ";";
        }
        result = match.prefix().str() + replacement + match.suffix().str();
        names.push_back(name);
    }
    for (const auto& name : names) {
        const std::regex usage("\\b" + name + R"(\s*\[\s*(\d+)\s*\])");
        result = std::regex_replace(result, usage, name + "_vc$1");
    }
    return result;
}

/// @brief Convert source to Vulkan GLSL with OpenGL-compatible clip space
static std::string prepare_source(const std::string& code, bool vertex) {
    std::string body = split_sampler_arrays(code);
    size_t versionPos = body.find("#version");
    if (versionPos != std::string::npos) {
        size_t end = body.find('\n', versionPos);
        body.erase(versionPos, end == std::string::npos ? end : end - versionPos);
    }
    std::string result = "#version 450\n";
    if (!vertex) {
        return result + body;
    }
    // user main is wrapped to transform the output position
    result += "#define main vc_user_main\n";
    result += body;
    result += "\n#undef main\nvoid main() {\n    vc_user_main();\n";
    result += "    gl_Position.y = -gl_Position.y;\n";
    result += "    gl_Position.z = (gl_Position.z + gl_Position.w) * 0.5;\n";
    if (code.find("gl_PointSize") == std::string::npos) {
        result += "    gl_PointSize = 1.0;\n";
    }
    result += "}\n";
    return result;
}

static std::vector<uint32_t> compile_spirv(
    const ShaderSource& source, bool vertex
) {
    init_glslang();

    const EShLanguage stage = vertex ? EShLangVertex : EShLangFragment;
    const std::string code = prepare_source(source.code, vertex);
    const char* strings[] {code.c_str()};
    const char* names[] {source.file.c_str()};

    glslang::TShader shader(stage);
    shader.setStringsWithLengthsAndNames(strings, nullptr, names, 1);
    shader.setEnvInput(
        glslang::EShSourceGlsl, stage, glslang::EShClientVulkan, 100
    );
    shader.setEnvClient(glslang::EShClientVulkan, glslang::EShTargetVulkan_1_0);
    shader.setEnvTarget(glslang::EShTargetSpv, glslang::EShTargetSpv_1_0);
    shader.setEnvInputVulkanRulesRelaxed();
    shader.setGlobalUniformBlockName(UNIFORM_BLOCK_NAME);
    shader.setGlobalUniformSet(
        vertex ? VERTEX_UNIFORMS_SET : FRAGMENT_UNIFORMS_SET
    );
    shader.setGlobalUniformBinding(0);
    shader.setAutoMapBindings(true);
    shader.setAutoMapLocations(true);

    const auto messages =
        static_cast<EShMessages>(EShMsgSpvRules | EShMsgVulkanRules);
    if (!shader.parse(GetDefaultResources(), 450, false, messages)) {
        throw std::runtime_error(
            std::string(vertex ? "vertex" : "fragment") +
            " shader compilation failed (" + source.file + "):\n" +
            shader.getInfoLog()
        );
    }
    glslang::TProgram program;
    program.addShader(&shader);
    if (!program.link(messages) || !program.mapIO()) {
        throw std::runtime_error(
            "shader linking failed (" + source.file + "):\n" +
            program.getInfoLog()
        );
    }
    std::vector<uint32_t> spirv;
    glslang::SpvOptions options {};
    options.disableOptimizer = false;
    glslang::GlslangToSpv(*program.getIntermediate(stage), spirv, &options);
    return spirv;
}

static void patch_decoration(
    std::vector<uint32_t>& spirv,
    const spirv_cross::Compiler& compiler,
    uint32_t id,
    spv::Decoration decoration,
    uint32_t value
) {
    uint32_t offset;
    if (!compiler.get_binary_offset_for_decoration(id, decoration, offset)) {
        throw std::runtime_error(
            "missing decoration of '" + compiler.get_name(id) + "'"
        );
    }
    spirv[offset] = value;
}

static bool to_uniform_type(const spirv_cross::SPIRType& type, UniformType& out) {
    using BaseType = spirv_cross::SPIRType::BaseType;
    switch (type.basetype) {
        case BaseType::Float:
            if (type.columns == 3 && type.vecsize == 3) {
                out = UniformType::MAT3;
                return true;
            } else if (type.columns == 4 && type.vecsize == 4) {
                out = UniformType::MAT4;
                return true;
            } else if (type.columns != 1) {
                return false;
            }
            switch (type.vecsize) {
                case 1: out = UniformType::FLOAT; return true;
                case 2: out = UniformType::VEC2; return true;
                case 3: out = UniformType::VEC3; return true;
                case 4: out = UniformType::VEC4; return true;
            }
            return false;
        case BaseType::Int:
        case BaseType::UInt:
        case BaseType::Boolean:
            if (type.columns != 1) {
                return false;
            }
            switch (type.vecsize) {
                case 1: out = UniformType::INT; return true;
                case 2: out = UniformType::IVEC2; return true;
            }
            return false;
        default:
            return false;
    }
}

/// @brief Number of locations used by interface variable
static uint32_t count_locations(const spirv_cross::SPIRType& type) {
    uint32_t count = type.columns;
    for (uint32_t size : type.array) {
        count *= std::max(size, 1U);
    }
    return std::max(count, 1U);
}

/// @brief Remap resources and collect reflection info
static void process_stage(
    std::vector<uint32_t>& spirv,
    bool vertex,
    std::unordered_map<std::string, uint32_t>& varyings,
    StageInfo& info
) {
    spirv_cross::Compiler compiler(spirv);
    const auto resources = compiler.get_shader_resources();

    const uint32_t samplersSet =
        vertex ? VERTEX_SAMPLERS_SET : FRAGMENT_SAMPLERS_SET;
    uint32_t binding = 0;
    for (const auto& resource : resources.sampled_images) {
        const auto& type = compiler.get_type(resource.type_id);
        if (!type.array.empty()) {
            throw std::runtime_error(
                "samplers arrays are not supported (" + resource.name + ")"
            );
        }
        patch_decoration(
            spirv, compiler, resource.id, spv::DecorationDescriptorSet, samplersSet
        );
        patch_decoration(
            spirv, compiler, resource.id, spv::DecorationBinding, binding
        );
        info.samplers.push_back(SamplerInfo {
            resource.name,
            binding,
            type.image.dim == spv::DimCube,
            type.image.depth});
        binding++;
    }

    for (const auto& resource : resources.uniform_buffers) {
        const auto& type = compiler.get_type(resource.base_type_id);
        info.uniformBlockSize = compiler.get_declared_struct_size(type);
        for (uint32_t i = 0; i < type.member_types.size(); i++) {
            const auto& memberType = compiler.get_type(type.member_types[i]);
            UniformInfo uniform {};
            uniform.name = compiler.get_member_name(resource.base_type_id, i);
            if (!to_uniform_type(memberType, uniform.type)) {
                logger.warning() << "unsupported uniform type: "
                                 << uniform.name;
                continue;
            }
            uniform.offset = compiler.type_struct_member_offset(type, i);
            uniform.arraySize = 1;
            if (!memberType.array.empty()) {
                uniform.arraySize = memberType.array[0];
                uniform.arrayStride =
                    compiler.type_struct_member_array_stride(type, i);
            }
            if (memberType.columns > 1) {
                uniform.matrixStride =
                    compiler.type_struct_member_matrix_stride(type, i);
            }
            info.uniforms.push_back(std::move(uniform));
        }
    }

    // Varyings are matched by names. Vertex shader outputs define locations
    if (vertex) {
        for (const auto& resource : resources.stage_inputs) {
            const auto& type = compiler.get_type(resource.type_id);
            using BaseType = spirv_cross::SPIRType::BaseType;
            info.inputs.push_back(InputInfo {
                compiler.get_decoration(resource.id, spv::DecorationLocation),
                type.vecsize,
                type.basetype == BaseType::Int ||
                    type.basetype == BaseType::UInt});
        }
        uint32_t location = 0;
        for (const auto& resource : resources.stage_outputs) {
            patch_decoration(
                spirv, compiler, resource.id, spv::DecorationLocation, location
            );
            varyings[resource.name] = location;
            location += count_locations(compiler.get_type(resource.type_id));
        }
    } else {
        uint32_t unused = 64;
        for (const auto& resource : resources.stage_inputs) {
            const auto found = varyings.find(resource.name);
            uint32_t location;
            if (found == varyings.end()) {
                location = unused;
                unused += count_locations(compiler.get_type(resource.type_id));
            } else {
                location = found->second;
            }
            patch_decoration(
                spirv, compiler, resource.id, spv::DecorationLocation, location
            );
        }
    }
}

#ifdef _WIN32
static pD3DCompile load_d3d_compiler() {
    static pD3DCompile function = []() -> pD3DCompile {
        auto library = SDL_LoadObject("d3dcompiler_47.dll");
        if (library == nullptr) {
            return nullptr;
        }
        return reinterpret_cast<pD3DCompile>(
            SDL_LoadFunction(library, "D3DCompile")
        );
    }();
    return function;
}

static std::vector<uint8_t> compile_dxbc(
    const std::vector<uint32_t>& spirv, bool vertex, const std::string& file
) {
    spirv_cross::CompilerHLSL compiler(spirv);
    auto options = compiler.get_hlsl_options();
    options.shader_model = 51;
    options.point_size_compat = true;
    options.flatten_matrix_vertex_input_semantics = true;
    compiler.set_hlsl_options(options);
    const std::string hlsl = compiler.compile();

    auto d3dCompile = load_d3d_compiler();
    if (d3dCompile == nullptr) {
        throw std::runtime_error("d3dcompiler_47.dll is not available");
    }
    ID3DBlob* blob = nullptr;
    ID3DBlob* errors = nullptr;
    HRESULT result = d3dCompile(
        hlsl.data(),
        hlsl.size(),
        file.c_str(),
        nullptr,
        nullptr,
        "main",
        vertex ? "vs_5_1" : "ps_5_1",
        D3DCOMPILE_OPTIMIZATION_LEVEL3 | D3DCOMPILE_IEEE_STRICTNESS,
        0,
        &blob,
        &errors
    );
    std::string message;
    if (errors) {
        message.assign(
            static_cast<const char*>(errors->GetBufferPointer()),
            errors->GetBufferSize()
        );
        errors->Release();
    }
    if (FAILED(result) || blob == nullptr) {
        if (blob) {
            blob->Release();
        }
        throw std::runtime_error(
            "HLSL compilation failed (" + file + "):\n" + message +
            "\nsource:\n" + hlsl
        );
    }
    const auto data = static_cast<const uint8_t*>(blob->GetBufferPointer());
    std::vector<uint8_t> bytes(data, data + blob->GetBufferSize());
    blob->Release();
    return bytes;
}
#endif

static std::vector<uint8_t> to_bytes(const std::vector<uint32_t>& words) {
    const auto data = reinterpret_cast<const uint8_t*>(words.data());
    return std::vector<uint8_t>(data, data + words.size() * sizeof(uint32_t));
}

CompiledProgram gfx::sdlgpu::compile_program(
    const ShaderSource& vertex,
    const ShaderSource& fragment,
    ShaderTarget target
) {
    auto vertexSpirv = compile_spirv(vertex, true);
    auto fragmentSpirv = compile_spirv(fragment, false);

    CompiledProgram program;
    std::unordered_map<std::string, uint32_t> varyings;
    try {
        process_stage(vertexSpirv, true, varyings, program.vertex);
        process_stage(fragmentSpirv, false, varyings, program.fragment);
    } catch (const spirv_cross::CompilerError& err) {
        throw std::runtime_error(
            "shader reflection failed (" + vertex.file + "): " + err.what()
        );
    }

    switch (target) {
        case ShaderTarget::SPIRV:
            program.vertex.code = to_bytes(vertexSpirv);
            program.fragment.code = to_bytes(fragmentSpirv);
            break;
        case ShaderTarget::DXBC:
#ifdef _WIN32
            try {
                program.vertex.code =
                    compile_dxbc(vertexSpirv, true, vertex.file);
                program.fragment.code =
                    compile_dxbc(fragmentSpirv, false, fragment.file);
            } catch (const spirv_cross::CompilerError& err) {
                throw std::runtime_error(
                    "HLSL translation failed (" + vertex.file + "): " +
                    err.what()
                );
            }
            break;
#else
            throw std::runtime_error("DXBC is not supported on this platform");
#endif
    }
    return program;
}
