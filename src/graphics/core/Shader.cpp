#include "Shader.hpp"

#include <exception>
#include <fstream>
#include <sstream>
#include <filesystem>

#include <glm/gtc/type_ptr.hpp>

#include "coders/GLSLExtension.hpp"
#include "debug/Logger.hpp"

using namespace gfx;

static debug::Logger logger("shader");

namespace fs = std::filesystem;

GLSLExtension* Shader::preprocessor = new GLSLExtension();
Shader* Shader::used = nullptr;

Shader::Shader(uint id, Source&& vertexSource, Source&& fragmentSource)
    : id(id),
      vertexSource(std::move(vertexSource)),
      fragmentSource(std::move(fragmentSource)) {}

Shader::~Shader() {
    device().destroyProgram(id);
}

void Shader::use() {
    used = this;
    device().useProgram(id);
}

int Shader::getUniformLocation(const std::string& name) {
    auto found = uniformLocations.find(name);
    if (found == uniformLocations.end()) {
        int location = device().getUniformLocation(id, name);
        uniformLocations.try_emplace(name, location);
        return location;
    }
    return found->second;
}

void Shader::uniformMatrix(const std::string& name, const glm::mat4& matrix) {
    device().setUniform(
        getUniformLocation(name), UniformType::MAT4, 1, glm::value_ptr(matrix)
    );
}

void Shader::uniformMatrix(const std::string& name, const glm::mat3& matrix) {
    device().setUniform(
        getUniformLocation(name), UniformType::MAT3, 1, glm::value_ptr(matrix)
    );
}

void Shader::uniform1i(const std::string& name, int x){
    uniform1v(name, 1, &x);
}

void Shader::uniform1f(const std::string& name, float x){
    uniform1v(name, 1, &x);
}

void Shader::uniform2f(const std::string& name, float x, float y){
    uniform2f(name, glm::vec2(x, y));
}

void Shader::uniform2f(const std::string& name, const glm::vec2& xy){
    uniform2v(name, 1, glm::value_ptr(xy));
}

void Shader::uniform2i(const std::string& name, const glm::ivec2& xy){
    device().setUniform(
        getUniformLocation(name), UniformType::IVEC2, 1, glm::value_ptr(xy)
    );
}

void Shader::uniform3f(const std::string& name, float x, float y, float z){
    uniform3f(name, glm::vec3(x, y, z));
}

void Shader::uniform3f(const std::string& name, const glm::vec3& xyz){
    uniform3v(name, 1, glm::value_ptr(xyz));
}

void Shader::uniform4f(const std::string& name, const glm::vec4& xyzw) {
    uniform4v(name, 1, glm::value_ptr(xyzw));
}

void Shader::uniform1v(const std::string& name, int length, const int* v) {
    device().setUniform(getUniformLocation(name), UniformType::INT, length, v);
}

void Shader::uniform1v(const std::string& name, int length, const float* v) {
    device().setUniform(getUniformLocation(name), UniformType::FLOAT, length, v);
}

void Shader::uniform2v(const std::string& name, int length, const float* v) {
    device().setUniform(getUniformLocation(name), UniformType::VEC2, length, v);
}

void Shader::uniform3v(const std::string& name, int length, const float* v) {
    device().setUniform(getUniformLocation(name), UniformType::VEC3, length, v);
}

void Shader::uniform4v(const std::string& name, int length, const float* v) {
    device().setUniform(getUniformLocation(name), UniformType::VEC4, length, v);
}

static uint compile_program(
    const Shader::Source& vertexSource,
    const Shader::Source& fragmentSource,
    const std::vector<std::string>& defines
) {
    auto& preprocessor = *Shader::preprocessor;

    auto vertexCode = std::move(
        preprocessor
            .process(vertexSource.file, vertexSource.code, false, defines)
            .code
    );
    auto fragmentCode = std::move(
        preprocessor
            .process(fragmentSource.file, fragmentSource.code, false, defines)
            .code
    );

    return device().createProgram(
        {vertexSource.file, std::move(vertexCode)},
        {fragmentSource.file, std::move(fragmentCode)}
    );
}

void Shader::recompile(const std::vector<std::string>& defines) {
    uint newProgram = compile_program(vertexSource, fragmentSource, defines);
    device().destroyProgram(id);
    id = newProgram;
    uniformLocations.clear();
    logger.debug() << "shader program (" << vertexSource.file << ", "
                   << fragmentSource.file << ") has been recompiled";
}

std::unique_ptr<Shader> Shader::create(
    Source&& vertexSource, Source&& fragmentSource
) {
    return std::make_unique<Shader>(
        compile_program(vertexSource, fragmentSource, {}),
        std::move(vertexSource),
        std::move(fragmentSource)
    );
}

Shader& Shader::getUsed() {
    return *used;
}
