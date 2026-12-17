#include "TranslucentLayers.hpp"

#include <string>

#include "Mesh.hpp"
#include "PostProcessing.hpp"
#include "Shader.hpp"
#include "graphics/backend/Device.hpp"

using namespace gfx;

inline constexpr int FIRST_TEXTURE_UNIT = advanced_pipeline::TARGETS_COUNT;

TranslucentLayers::Layer::Layer(uint width, uint height) {
    TextureDesc desc {};
    desc.width = width;
    desc.height = height;
    desc.format = TextureFormat::RGBA8;
    color = device().createTexture(desc);
    desc.format = TextureFormat::DEPTH24;
    depth = device().createTexture(desc);
    fbo = device().createFramebuffer({{color}, depth});
}

TranslucentLayers::Layer::~Layer() {
    device().destroyFramebuffer(fbo);
    device().destroyTexture(color);
    device().destroyTexture(depth);
}

void TranslucentLayers::Layer::bind() const {
    device().bindFramebuffer(fbo);
}

void TranslucentLayers::Layer::unbind() const {
    device().bindFramebuffer(0);
}

void TranslucentLayers::Layer::resize(uint width, uint height) {
    device().reloadTexture(color, width, height, nullptr);
    device().reloadTexture(depth, width, height, nullptr);
}

TranslucentLayers::TranslucentLayers(size_t count, uint width, uint height)
    : width(width), height(height) {
    for (size_t i = 0; i < count; i++) {
        layers.push_back(std::make_unique<Layer>(width, height));
    }
    PostProcessingVertex meshData[] {
        {{-1.0f, -1.0f}},
        {{-1.0f, 1.0f}},
        {{1.0f, 1.0f}},
        {{-1.0f, -1.0f}},
        {{1.0f, 1.0f}},
        {{1.0f, -1.0f}},
    };
    quadMesh = std::make_unique<Mesh<PostProcessingVertex>>(meshData, 6);
}

TranslucentLayers::~TranslucentLayers() = default;

void TranslucentLayers::resize(uint width, uint height) {
    if (this->width == width && this->height == height) {
        return;
    }
    this->width = width;
    this->height = height;
    for (auto& layer : layers) {
        layer->resize(width, height);
    }
}

void TranslucentLayers::prepare(uint sourceFbo) {
    for (const auto& layer : layers) {
        device().copyDepth(sourceFbo, layer->fbo, width, height);
        device().clearColor(glm::vec4(0.0f));
    }
    device().bindFramebuffer(sourceFbo);
}

Bindable& TranslucentLayers::getLayer(size_t index) {
    return *layers.at(index);
}

void TranslucentLayers::compose(Shader& shader) {
    shader.use();
    int count = static_cast<int>(layers.size());
    for (int i = 0; i < count; i++) {
        int colorUnit = FIRST_TEXTURE_UNIT + i;
        int depthUnit = FIRST_TEXTURE_UNIT + count + i;

        device().setTextureUnit(colorUnit);
        device().bindTexture(TextureType::TEXTURE_2D, layers[i]->color);
        shader.uniform1i("u_layerColor" + std::to_string(i), colorUnit);

        device().setTextureUnit(depthUnit);
        device().bindTexture(TextureType::TEXTURE_2D, layers[i]->depth);
        shader.uniform1i("u_layerDepth" + std::to_string(i), depthUnit);
    }
    quadMesh->draw();

    for (int i = 0; i < count * 2; i++) {
        device().setTextureUnit(FIRST_TEXTURE_UNIT + i);
        device().bindTexture(TextureType::TEXTURE_2D, 0);
    }
    device().setTextureUnit(0);
}
