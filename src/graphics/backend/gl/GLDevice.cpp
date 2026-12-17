#include "GLDevice.hpp"

#include <GL/glew.h>
#include <SDL3/SDL.h>

#include <algorithm>
#include <stdexcept>
#include <unordered_map>
#include <unordered_set>

#include "constants.hpp"
#include "debug/Logger.hpp"
#include "graphics/backend/Device.hpp"
#include "graphics/core/Texture.hpp"

using namespace gfx;

static debug::Logger logger("gl-device");

static std::unordered_set<std::string> supported_gl_extensions;

static void init_gl_extensions_list() {
    GLint numExtensions = 0;
    glGetIntegerv(GL_NUM_EXTENSIONS, &numExtensions);

    for (GLint i = 0; i < numExtensions; ++i) {
        const char *ext = reinterpret_cast<const char *>(glGetStringi(GL_EXTENSIONS, i));
        if (ext) {
            supported_gl_extensions.insert(ext);
        }
    }
}

[[maybe_unused]]
static bool is_gl_extension_supported(const char *extension) {
    if (!extension || !*extension) {
        return false;
    }
    return supported_gl_extensions.find(extension) != supported_gl_extensions.end();
}

#ifndef __APPLE__
static const char* gl_error_name(int error) {
    switch (error) {
        case GL_DEBUG_TYPE_ERROR: return "ERROR";
        case GL_DEBUG_TYPE_DEPRECATED_BEHAVIOR: return "DEPRECATED_BEHAVIOR";
        case GL_DEBUG_TYPE_UNDEFINED_BEHAVIOR: return "UNDEFINED_BEHAVIOR";
        case GL_DEBUG_TYPE_PORTABILITY: return "PORTABILITY";
        case GL_DEBUG_TYPE_PERFORMANCE: return "PERFORMANCE";
        case GL_DEBUG_TYPE_OTHER: return "OTHER";
    }
    return "UNKNOWN";
}

static const char* gl_severity_name(int severity) {
    switch (severity) {
        case GL_DEBUG_SEVERITY_LOW: return "LOW";
        case GL_DEBUG_SEVERITY_MEDIUM: return "MEDIUM";
        case GL_DEBUG_SEVERITY_HIGH: return "HIGH";
        case GL_DEBUG_SEVERITY_NOTIFICATION: return "NOTIFICATION";
    }
    return "UNKNOWN";
}

static void GLAPIENTRY gl_message_callback(
    GLenum source,
    GLenum type,
    GLuint id,
    GLenum severity,
    GLsizei length,
    const GLchar* message,
    const void* userParam
) {
    if (severity == GL_DEBUG_SEVERITY_NOTIFICATION) {
        return;
    }
    if (!ENGINE_DEBUG_BUILD && severity != GL_DEBUG_SEVERITY_HIGH) {
        return;
    }
    logger.warning() << "GL:" << gl_error_name(type) << ":"
              << gl_severity_name(severity) << ": " << message;
}
#endif

namespace {
    struct PixelFormat {
        GLint internal;
        GLenum format;
        GLenum type;
    };
}

static PixelFormat to_gl(TextureFormat format) {
    switch (format) {
        case TextureFormat::RGB8:
            return {GL_RGB, GL_RGB, GL_UNSIGNED_BYTE};
        case TextureFormat::RGBA8:
            return {GL_RGBA, GL_RGBA, GL_UNSIGNED_BYTE};
        case TextureFormat::R8:
            return {GL_R8, GL_RED, GL_UNSIGNED_BYTE};
        case TextureFormat::R16F:
            return {GL_R16F, GL_RED, GL_FLOAT};
        case TextureFormat::RGB16F:
            return {GL_RGB16F, GL_RGB, GL_FLOAT};
        case TextureFormat::RGBA16F:
            return {GL_RGBA16F, GL_RGBA, GL_FLOAT};
        case TextureFormat::DEPTH24:
            return {GL_DEPTH_COMPONENT24, GL_DEPTH_COMPONENT, GL_UNSIGNED_INT};
    }
    throw std::runtime_error("unsupported texture format");
}

static GLenum to_gl(TextureType type) {
    return type == TextureType::CUBEMAP ? GL_TEXTURE_CUBE_MAP : GL_TEXTURE_2D;
}

static GLint to_gl(TextureFilter filter) {
    switch (filter) {
        case TextureFilter::NEAREST:
            return GL_NEAREST;
        case TextureFilter::LINEAR:
            return GL_LINEAR;
        case TextureFilter::LINEAR_MIPMAP_NEAREST:
            return GL_LINEAR_MIPMAP_NEAREST;
    }
    return GL_NEAREST;
}

static GLint to_gl(TextureWrap wrap) {
    switch (wrap) {
        case TextureWrap::REPEAT:
            return GL_REPEAT;
        case TextureWrap::CLAMP_TO_EDGE:
            return GL_CLAMP_TO_EDGE;
        case TextureWrap::CLAMP_TO_WHITE_BORDER:
            return GL_CLAMP_TO_BORDER;
    }
    return GL_REPEAT;
}

static GLenum to_gl(DrawPrimitive primitive) {
    switch (primitive) {
        case DrawPrimitive::point:
            return GL_POINTS;
        case DrawPrimitive::line:
            return GL_LINES;
        case DrawPrimitive::triangle:
            return GL_TRIANGLES;
    }
    return GL_TRIANGLES;
}

static GLenum to_gl(VertexAttribute::Type type) {
    using Type = VertexAttribute::Type;
    switch (type) {
        case Type::FLOAT:
            return GL_FLOAT;
        case Type::UNSIGNED_INT:
            return GL_UNSIGNED_INT;
        case Type::INT:
            return GL_INT;
        case Type::UNSIGNED_SHORT:
            return GL_UNSIGNED_SHORT;
        case Type::SHORT:
            return GL_SHORT;
        case Type::UNSIGNED_BYTE:
            return GL_UNSIGNED_BYTE;
        case Type::BYTE:
            return GL_BYTE;
    }
    return GL_FLOAT;
}

static void set_enabled(GLenum capability, bool flag) {
    if (flag) {
        glEnable(capability);
    } else {
        glDisable(capability);
    }
}

static GLuint compile_shader(GLenum type, const ShaderSource& source) {
    const GLchar* code = source.code.c_str();
    GLint success;
    GLuint shader = glCreateShader(type);
    glShaderSource(shader, 1, &code, nullptr);
    glCompileShader(shader);
    glGetShaderiv(shader, GL_COMPILE_STATUS, &success);
    if (!success) {
        GLint length = 0;
        glGetShaderiv(shader, GL_INFO_LOG_LENGTH, &length);
        std::string infoLog(length, '\0');
        glGetShaderInfoLog(shader, length, nullptr, infoLog.data());
        glDeleteShader(shader);
        throw std::runtime_error(
            std::string(type == GL_VERTEX_SHADER ? "vertex" : "fragment") +
            " shader compilation failed (" + source.file + "):\n" + infoLog
        );
    }
    return shader;
}

/// @brief Set attributes pointers for the bound array buffer
/// @param location first attribute location
static void setup_attributes_pointers(
    const VertexAttribute* attributes,
    size_t stride,
    size_t offset,
    int location,
    bool instanced
) {
    for (int i = 0; attributes[i].count; i++) {
        const VertexAttribute& attr = attributes[i];
        glVertexAttribPointer(
            location + i,
            attr.count,
            to_gl(attr.type),
            attr.normalized,
            stride,
            reinterpret_cast<const GLvoid*>(offset)
        );
        if (instanced) {
            glVertexAttribDivisor(location + i, 1);
        }
        glEnableVertexAttribArray(location + i);
        offset += attr.size();
    }
}

class GLDevice : public Device {
    struct MeshInfo {
        GLuint vbo;
        int attributesCount;
        std::vector<GLuint> ibos;
        std::vector<size_t> indexCounts;
    };

    SDL_Window* window;
    SDL_GLContext context;
    std::unordered_map<uint, TextureDesc> textures;
    /// @brief Meshes by vertex array object id
    std::unordered_map<uint, MeshInfo> meshes;
    /// @brief Instance buffers capacity
    std::unordered_map<uint, size_t> instanceBuffers;
    glm::vec4 clearColorValue {0.0f, 0.0f, 0.0f, 1.0f};
    glm::uvec2 viewport {1, 1};
    float lineWidth = 1.0f;
    /// @brief Framebuffers used to copy textures
    GLuint copyReadFbo = 0;
    GLuint copyDrawFbo = 0;

    void allocateTexture(const TextureDesc& desc, const void* data) {
        const auto pixelFormat = to_gl(desc.format);
        const bool cubemap = desc.type == TextureType::CUBEMAP;
        const GLenum target =
            cubemap ? GL_TEXTURE_CUBE_MAP_POSITIVE_X : GL_TEXTURE_2D;
        for (int face = 0; face < (cubemap ? 6 : 1); face++) {
            glTexImage2D(
                target + face,
                0,
                pixelFormat.internal,
                desc.width,
                desc.height,
                0,
                pixelFormat.format,
                pixelFormat.type,
                data
            );
        }
    }

    void deleteIndexBuffers(MeshInfo& mesh) {
        glDeleteBuffers(mesh.ibos.size(), mesh.ibos.data());
        mesh.ibos.clear();
        mesh.indexCounts.clear();
    }
public:
    GLDevice(SDL_Window* window, SDL_GLContext context)
        : window(window), context(context) {
    }

    bool initialize() {
        glewExperimental = GL_TRUE;

        GLenum glewErr = glewInit();
        if (glewErr != GLEW_OK) {
            if (glewErr == GLEW_ERROR_NO_GLX_DISPLAY) {
                // see issue #240
                logger.warning()
                    << "glewInit() returned GLEW_ERROR_NO_GLX_DISPLAY; ignored";
            } else {
                logger.error() << "failed to initialize GLEW:\n"
                               << glewGetErrorString(glewErr);
                return false;
            }
        }

        init_gl_extensions_list();

#ifndef __APPLE__
        if (is_gl_extension_supported("GL_KHR_debug")) {
            glEnable(GL_DEBUG_OUTPUT);
            glDebugMessageCallback(gl_message_callback, nullptr);
        }
#endif
        setClearColor(clearColorValue);
        glEnable(GL_BLEND);
        setBlendMode(BlendMode::normal);
        glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
        glPixelStorei(GL_PACK_ALIGNMENT, 1);

        GLint maxTextureSize = 0;
        glGetIntegerv(GL_MAX_TEXTURE_SIZE, &maxTextureSize);
        if (maxTextureSize > 0) {
            Texture::MAX_RESOLUTION = maxTextureSize;
            logger.info() << "max texture size is " << Texture::MAX_RESOLUTION;
        }
        logger.info() << "GL Vendor: "
                      << reinterpret_cast<const char*>(glGetString(GL_VENDOR));
        logger.info() << "GL Renderer: "
                      << reinterpret_cast<const char*>(glGetString(GL_RENDERER));

        glGenFramebuffers(1, &copyReadFbo);
        glGenFramebuffers(1, &copyDrawFbo);
        return true;
    }

    void shutdown() override {
        glDeleteFramebuffers(1, &copyReadFbo);
        glDeleteFramebuffers(1, &copyDrawFbo);
        SDL_GL_DestroyContext(context);
        context = nullptr;
    }

    void present() override {
        SDL_GL_SwapWindow(window);
    }

    void setVSync(bool flag) override {
        SDL_GL_SetSwapInterval(flag ? 1 : 0);
    }

    uint createTexture(const TextureDesc& desc, const void* data) override {
        const GLenum target = to_gl(desc.type);
        GLuint id;
        glGenTextures(1, &id);
        glBindTexture(target, id);
        allocateTexture(desc, data);

        glTexParameteri(target, GL_TEXTURE_MIN_FILTER, to_gl(desc.minFilter));
        glTexParameteri(target, GL_TEXTURE_MAG_FILTER, to_gl(desc.magFilter));
        const GLint wrap = to_gl(desc.wrap);
        glTexParameteri(target, GL_TEXTURE_WRAP_S, wrap);
        glTexParameteri(target, GL_TEXTURE_WRAP_T, wrap);
        glTexParameteri(target, GL_TEXTURE_WRAP_R, wrap);
        if (desc.wrap == TextureWrap::CLAMP_TO_WHITE_BORDER) {
            const float border[4] {1.0f, 1.0f, 1.0f, 1.0f};
            glTexParameterfv(target, GL_TEXTURE_BORDER_COLOR, border);
        }
        if (desc.depthCompare) {
            glTexParameteri(
                target, GL_TEXTURE_COMPARE_MODE, GL_COMPARE_REF_TO_TEXTURE
            );
        }
        if (desc.mipmaps) {
            glGenerateMipmap(target);
            glTexParameteri(target, GL_TEXTURE_MAX_LEVEL, 1);
        }
        glBindTexture(target, 0);
        textures[id] = desc;
        return id;
    }

    void destroyTexture(uint texture) override {
        glDeleteTextures(1, &texture);
        textures.erase(texture);
    }

    void reloadTexture(
        uint texture, uint width, uint height, const void* data
    ) override {
        auto& desc = textures.at(texture);
        desc.width = width;
        desc.height = height;
        glBindTexture(to_gl(desc.type), texture);
        allocateTexture(desc, data);
        glBindTexture(to_gl(desc.type), 0);
    }

    void updateTexture(
        uint texture, uint x, uint y, uint w, uint h, const void* data
    ) override {
        const auto pixelFormat = to_gl(textures.at(texture).format);
        glBindTexture(GL_TEXTURE_2D, texture);
        glTexSubImage2D(
            GL_TEXTURE_2D,
            0,
            x,
            y,
            w,
            h,
            pixelFormat.format,
            pixelFormat.type,
            data
        );
        glBindTexture(GL_TEXTURE_2D, 0);
    }

    void setTextureFilter(
        uint texture, TextureFilter min, TextureFilter mag
    ) override {
        auto& desc = textures.at(texture);
        desc.minFilter = min;
        desc.magFilter = mag;
        const GLenum target = to_gl(desc.type);
        glBindTexture(target, texture);
        glTexParameteri(target, GL_TEXTURE_MIN_FILTER, to_gl(min));
        glTexParameteri(target, GL_TEXTURE_MAG_FILTER, to_gl(mag));
        glBindTexture(target, 0);
    }

    void generateMipmaps(uint texture) override {
        const GLenum target = to_gl(textures.at(texture).type);
        glBindTexture(target, texture);
        glGenerateMipmap(target);
        glBindTexture(target, 0);
    }

    void readTexture(uint texture, ImageFormat format, ubyte* dst) override {
        glBindTexture(GL_TEXTURE_2D, texture);
        glGetTexImage(
            GL_TEXTURE_2D,
            0,
            format == ImageFormat::RGBA8888 ? GL_RGBA : GL_RGB,
            GL_UNSIGNED_BYTE,
            dst
        );
        glBindTexture(GL_TEXTURE_2D, 0);
    }

    void copyTextureRegion(
        uint src,
        uint dst,
        const glm::ivec2& srcPos,
        const glm::ivec2& dstPos,
        const glm::ivec2& size
    ) override {
        glBindFramebuffer(GL_READ_FRAMEBUFFER, copyReadFbo);
        glFramebufferTexture2D(
            GL_READ_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, src, 0
        );
        glBindFramebuffer(GL_DRAW_FRAMEBUFFER, copyDrawFbo);
        glFramebufferTexture2D(
            GL_DRAW_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, dst, 0
        );
        glBlitFramebuffer(
            srcPos.x,
            srcPos.y,
            srcPos.x + size.x,
            srcPos.y + size.y,
            dstPos.x,
            dstPos.y,
            dstPos.x + size.x,
            dstPos.y + size.y,
            GL_COLOR_BUFFER_BIT,
            GL_NEAREST
        );
        glBindFramebuffer(GL_FRAMEBUFFER, 0);
    }

    void setTextureUnit(uint unit) override {
        glActiveTexture(GL_TEXTURE0 + unit);
    }

    void bindTexture(TextureType type, uint texture) override {
        glBindTexture(to_gl(type), texture);
    }

    uint createFramebuffer(const FramebufferDesc& desc) override {
        GLuint id;
        glGenFramebuffers(1, &id);
        glBindFramebuffer(GL_FRAMEBUFFER, id);

        std::vector<GLenum> attachments;
        for (uint texture : desc.colors) {
            const GLenum attachment = GL_COLOR_ATTACHMENT0 + attachments.size();
            const bool cubemap =
                textures.at(texture).type == TextureType::CUBEMAP;
            glFramebufferTexture2D(
                GL_FRAMEBUFFER,
                attachment,
                cubemap ? GL_TEXTURE_CUBE_MAP_POSITIVE_X : GL_TEXTURE_2D,
                texture,
                0
            );
            attachments.push_back(attachment);
        }
        if (attachments.empty()) {
            glDrawBuffer(GL_NONE);
            glReadBuffer(GL_NONE);
        } else {
            glDrawBuffers(attachments.size(), attachments.data());
        }
        if (desc.depth) {
            glFramebufferTexture2D(
                GL_FRAMEBUFFER,
                GL_DEPTH_ATTACHMENT,
                GL_TEXTURE_2D,
                desc.depth,
                0
            );
        }
        const GLenum status = glCheckFramebufferStatus(GL_FRAMEBUFFER);
        if (status != GL_FRAMEBUFFER_COMPLETE) {
            logger.error() << "framebuffer is not complete! (" << status << ")";
        }
        glBindFramebuffer(GL_FRAMEBUFFER, 0);
        return id;
    }

    void destroyFramebuffer(uint framebuffer) override {
        glDeleteFramebuffers(1, &framebuffer);
    }

    void bindFramebuffer(uint framebuffer) override {
        glBindFramebuffer(GL_FRAMEBUFFER, framebuffer);
    }

    void attachCubemapFace(uint cubemap, uint face) override {
        glFramebufferTexture2D(
            GL_FRAMEBUFFER,
            GL_COLOR_ATTACHMENT0,
            GL_TEXTURE_CUBE_MAP_POSITIVE_X + face,
            cubemap,
            0
        );
    }

    void copyDepth(uint src, uint dst, uint width, uint height) override {
        glBindFramebuffer(GL_READ_FRAMEBUFFER, src);
        glBindFramebuffer(GL_DRAW_FRAMEBUFFER, dst);
        glBlitFramebuffer(
            0, 0, width, height, 0, 0, width, height,
            GL_DEPTH_BUFFER_BIT, GL_NEAREST
        );
        glBindFramebuffer(GL_FRAMEBUFFER, dst);
    }

    void readScreen(uint width, uint height, ubyte* dst) override {
        glBindFramebuffer(GL_FRAMEBUFFER, 0);
        glReadPixels(0, 0, width, height, GL_RGB, GL_UNSIGNED_BYTE, dst);
    }

    void clear(bool color, bool depth) override {
        glClear(
            (color ? GL_COLOR_BUFFER_BIT : 0) | (depth ? GL_DEPTH_BUFFER_BIT : 0)
        );
    }

    void clearColor(const glm::vec4& color) override {
        glClearBufferfv(GL_COLOR, 0, &color[0]);
    }

    void setClearColor(const glm::vec4& color) override {
        clearColorValue = color;
        glClearColor(color.r, color.g, color.b, color.a);
    }

    glm::vec4 getClearColor() const override {
        return clearColorValue;
    }

    void setViewport(uint width, uint height) override {
        viewport = {width, height};
        glViewport(0, 0, width, height);
    }

    glm::uvec2 getViewport() const override {
        return viewport;
    }

    void setScissorTest(bool flag) override {
        set_enabled(GL_SCISSOR_TEST, flag);
    }

    void setScissor(int x, int y, int width, int height) override {
        glScissor(x, y, width, height);
    }

    void setDepthMask(bool flag) override {
        glDepthMask(flag ? GL_TRUE : GL_FALSE);
    }

    void setDepthTest(bool flag) override {
        set_enabled(GL_DEPTH_TEST, flag);
    }

    void setCullFace(bool flag) override {
        set_enabled(GL_CULL_FACE, flag);
    }

    void setBlendMode(BlendMode mode) override {
        switch (mode) {
            case BlendMode::normal:
                glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
                break;
            case BlendMode::addition:
                glBlendFunc(GL_SRC_ALPHA, GL_ONE);
                break;
            case BlendMode::inversion:
                glBlendFunc(GL_ONE_MINUS_DST_COLOR, GL_ONE_MINUS_SRC_ALPHA);
                break;
            case BlendMode::coverage:
                glBlendFuncSeparate(
                    GL_SRC_ALPHA,
                    GL_ONE_MINUS_SRC_ALPHA,
                    GL_ONE,
                    GL_ONE_MINUS_SRC_ALPHA
                );
                break;
            case BlendMode::premultiplied:
                glBlendFunc(GL_ONE, GL_ONE_MINUS_SRC_ALPHA);
                break;
        }
    }

    void setLineWidth(float width) override {
        lineWidth = width;
        glLineWidth(width);
    }

    float getLineWidth() const override {
        return lineWidth;
    }

    uint createMesh(const VertexAttribute* attributes, size_t stride) override {
        GLuint vao;
        GLuint vbo;
        glGenVertexArrays(1, &vao);
        glGenBuffers(1, &vbo);
        glBindVertexArray(vao);
        glBindBuffer(GL_ARRAY_BUFFER, vbo);
        setup_attributes_pointers(attributes, stride, 0, 0, false);
        glBindVertexArray(0);
        meshes[vao] = MeshInfo {vbo, count_attributes(attributes), {}, {}};
        return vao;
    }

    void destroyMesh(uint mesh) override {
        const auto found = meshes.find(mesh);
        if (found == meshes.end()) {
            return;
        }
        glDeleteVertexArrays(1, &mesh);
        glDeleteBuffers(1, &found->second.vbo);
        deleteIndexBuffers(found->second);
        meshes.erase(found);
    }

    void reloadMesh(
        uint mesh,
        const void* vertices,
        size_t size,
        const std::vector<IndexBufferData>& indices,
        bool streaming
    ) override {
        auto& info = meshes.at(mesh);
        glBindBuffer(GL_ARRAY_BUFFER, info.vbo);
        glBufferData(
            GL_ARRAY_BUFFER,
            size,
            vertices,
            streaming ? GL_STREAM_DRAW : GL_STATIC_DRAW
        );

        deleteIndexBuffers(info);
        if (indices.empty()) {
            return;
        }
        // element array buffer binding is a part of vertex array object state
        glBindVertexArray(mesh);
        info.ibos.resize(indices.size());
        glGenBuffers(info.ibos.size(), info.ibos.data());
        for (size_t i = 0; i < indices.size(); i++) {
            glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, info.ibos[i]);
            glBufferData(
                GL_ELEMENT_ARRAY_BUFFER,
                sizeof(uint32_t) * indices[i].indicesCount,
                indices[i].indices,
                GL_STATIC_DRAW
            );
            info.indexCounts.push_back(indices[i].indicesCount);
        }
        glBindVertexArray(0);
    }

    void draw(uint mesh, DrawPrimitive primitive, size_t vertexCount) override {
        glBindVertexArray(mesh);
        glDrawArrays(to_gl(primitive), 0, vertexCount);
        glBindVertexArray(0);
    }

    void drawIndexed(
        uint mesh, DrawPrimitive primitive, size_t indexBuffer
    ) override {
        const auto& info = meshes.at(mesh);
        glBindVertexArray(mesh);
        glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, info.ibos.at(indexBuffer));
        glDrawElements(
            to_gl(primitive),
            info.indexCounts.at(indexBuffer),
            GL_UNSIGNED_INT,
            nullptr
        );
        glBindVertexArray(0);
    }

    void drawInstanced(
        uint mesh, size_t vertexCount, const InstancesView& instances
    ) override {
        glBindVertexArray(mesh);
        glBindBuffer(GL_ARRAY_BUFFER, instances.buffer);
        setup_attributes_pointers(
            instances.attributes,
            instances.stride,
            instances.first * instances.stride,
            meshes.at(mesh).attributesCount,
            true
        );
        glBindBuffer(GL_ARRAY_BUFFER, 0);
        glDrawArraysInstanced(GL_TRIANGLES, 0, vertexCount, instances.count);
        glBindVertexArray(0);
    }

    uint createInstanceBuffer() override {
        GLuint id;
        glGenBuffers(1, &id);
        instanceBuffers[id] = 0;
        return id;
    }

    void destroyInstanceBuffer(uint buffer) override {
        glDeleteBuffers(1, &buffer);
        instanceBuffers.erase(buffer);
    }

    void reloadInstanceBuffer(
        uint buffer, const void* data, size_t size
    ) override {
        size_t& capacity = instanceBuffers.at(buffer);
        if (size > capacity) {
            capacity = std::max(size, capacity * 2);
        }
        glBindBuffer(GL_ARRAY_BUFFER, buffer);
        glBufferData(GL_ARRAY_BUFFER, capacity, nullptr, GL_STREAM_DRAW);
        glBufferSubData(GL_ARRAY_BUFFER, 0, size, data);
        glBindBuffer(GL_ARRAY_BUFFER, 0);
    }

    uint createProgram(
        const ShaderSource& vertex, const ShaderSource& fragment
    ) override {
        const GLuint vertexShader = compile_shader(GL_VERTEX_SHADER, vertex);
        GLuint fragmentShader;
        try {
            fragmentShader = compile_shader(GL_FRAGMENT_SHADER, fragment);
        } catch (...) {
            glDeleteShader(vertexShader);
            throw;
        }

        GLint success;
        const GLuint program = glCreateProgram();
        glAttachShader(program, vertexShader);
        glAttachShader(program, fragmentShader);
        glLinkProgram(program);
        glDeleteShader(vertexShader);
        glDeleteShader(fragmentShader);

        glGetProgramiv(program, GL_LINK_STATUS, &success);
        if (!success) {
            GLint length = 0;
            glGetProgramiv(program, GL_INFO_LOG_LENGTH, &length);
            std::string infoLog(length, '\0');
            glGetProgramInfoLog(program, length, nullptr, infoLog.data());
            glDeleteProgram(program);
            throw std::runtime_error(
                "shader program linking failed:\n" + infoLog
            );
        }
        return program;
    }

    void destroyProgram(uint program) override {
        glDeleteProgram(program);
    }

    void useProgram(uint program) override {
        glUseProgram(program);
    }

    int getUniformLocation(uint program, const std::string& name) override {
        return glGetUniformLocation(program, name.c_str());
    }

    void setUniform(
        int location, UniformType type, int count, const void* value
    ) override {
        const auto ints = static_cast<const GLint*>(value);
        const auto floats = static_cast<const GLfloat*>(value);
        switch (type) {
            case UniformType::INT:
                glUniform1iv(location, count, ints);
                break;
            case UniformType::IVEC2:
                glUniform2iv(location, count, ints);
                break;
            case UniformType::FLOAT:
                glUniform1fv(location, count, floats);
                break;
            case UniformType::VEC2:
                glUniform2fv(location, count, floats);
                break;
            case UniformType::VEC3:
                glUniform3fv(location, count, floats);
                break;
            case UniformType::VEC4:
                glUniform4fv(location, count, floats);
                break;
            case UniformType::MAT3:
                glUniformMatrix3fv(location, count, GL_FALSE, floats);
                break;
            case UniformType::MAT4:
                glUniformMatrix4fv(location, count, GL_FALSE, floats);
                break;
        }
    }
};

void gfx::gl::setup_attributes(int samples) {
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MAJOR_VERSION, 3);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MINOR_VERSION, 3);
#ifdef __APPLE__
    SDL_GL_SetAttribute(
        SDL_GL_CONTEXT_PROFILE_MASK, SDL_GL_CONTEXT_PROFILE_CORE
    );
    SDL_GL_SetAttribute(
        SDL_GL_CONTEXT_FLAGS, SDL_GL_CONTEXT_FORWARD_COMPATIBLE_FLAG
    );
#endif
    SDL_GL_SetAttribute(SDL_GL_RED_SIZE, 8);
    SDL_GL_SetAttribute(SDL_GL_GREEN_SIZE, 8);
    SDL_GL_SetAttribute(SDL_GL_BLUE_SIZE, 8);
    SDL_GL_SetAttribute(SDL_GL_ALPHA_SIZE, 8);
    SDL_GL_SetAttribute(SDL_GL_DEPTH_SIZE, 24);
    SDL_GL_SetAttribute(SDL_GL_STENCIL_SIZE, 8);
    SDL_GL_SetAttribute(SDL_GL_DOUBLEBUFFER, 1);
    SDL_GL_SetAttribute(SDL_GL_MULTISAMPLEBUFFERS, samples > 0 ? 1 : 0);
    SDL_GL_SetAttribute(SDL_GL_MULTISAMPLESAMPLES, samples);
}

std::unique_ptr<Device> gfx::gl::create_device(SDL_Window* window) {
    auto context = SDL_GL_CreateContext(window);
    if (context == nullptr) {
        logger.error() << "failed to create OpenGL context: " << SDL_GetError();
        return nullptr;
    }
    auto device = std::make_unique<GLDevice>(window, context);
    if (!device->initialize()) {
        SDL_GL_DestroyContext(context);
        return nullptr;
    }
    return device;
}
