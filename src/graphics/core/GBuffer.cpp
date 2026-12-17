#include "GBuffer.hpp"

#include "graphics/backend/Device.hpp"

using namespace advanced_pipeline;
using namespace gfx;

uint GBuffer::getSSAODownsample() const {
    return 2;
}

static uint create_buffer(TextureFormat format, uint width, uint height) {
    TextureDesc desc {};
    desc.format = format;
    desc.width = width;
    desc.height = height;
    return device().createTexture(desc);
}

GBuffer::GBuffer(uint width, uint height)
    : width(width),
      height(height),
      colorBuffer(create_buffer(TextureFormat::RGB8, width, height)),
      positionsBuffer(create_buffer(TextureFormat::RGBA16F, width, height)),
      normalsBuffer(create_buffer(TextureFormat::RGBA16F, width, height)),
      emissionBuffer(create_buffer(TextureFormat::R8, width, height)),
      depthBuffer(create_buffer(TextureFormat::DEPTH24, width, height)),
      ssaoBuffer(create_buffer(
          TextureFormat::R16F,
          width / getSSAODownsample(),
          height / getSSAODownsample()
      )) {
    fbo = device().createFramebuffer(
        {{colorBuffer, positionsBuffer, normalsBuffer, emissionBuffer},
         depthBuffer}
    );
    ssaoFbo = device().createFramebuffer({{ssaoBuffer}, 0});
}

GBuffer::~GBuffer() {
    auto& device = gfx::device();
    device.destroyFramebuffer(fbo);
    device.destroyFramebuffer(ssaoFbo);
    for (uint texture :
         {colorBuffer,
          positionsBuffer,
          normalsBuffer,
          emissionBuffer,
          depthBuffer,
          ssaoBuffer}) {
        device.destroyTexture(texture);
    }
}

void GBuffer::bind() const {
    device().bindFramebuffer(fbo);
    device().clear(true, false);
}

void GBuffer::bindSSAO() const {
    device().bindFramebuffer(ssaoFbo);
}

void GBuffer::unbind() const {
    device().bindFramebuffer(0);
}

void GBuffer::bindBuffers() const {
    auto& device = gfx::device();
    device.setTextureUnit(TARGET_EMISSION);
    device.bindTexture(TextureType::TEXTURE_2D, emissionBuffer);

    device.setTextureUnit(TARGET_NORMALS);
    device.bindTexture(TextureType::TEXTURE_2D, normalsBuffer);

    device.setTextureUnit(TARGET_POSITIONS);
    device.bindTexture(TextureType::TEXTURE_2D, positionsBuffer);

    device.setTextureUnit(TARGET_COLOR);
    device.bindTexture(TextureType::TEXTURE_2D, colorBuffer);

    if (TARGET_COLOR != 0)
        device.setTextureUnit(0);
}

void GBuffer::bindSSAOBuffer() const {
    device().bindTexture(TextureType::TEXTURE_2D, ssaoBuffer);
}

void GBuffer::bindDepthBuffer(uint drawFbo) {
    device().copyDepth(fbo, drawFbo, width, height);
}

void GBuffer::resize(uint width, uint height) {
    if (this->width == width && this->height == height) {
        return;
    }
    this->width = width;
    this->height = height;

    auto& device = gfx::device();
    for (uint texture :
         {colorBuffer,
          positionsBuffer,
          normalsBuffer,
          emissionBuffer,
          depthBuffer}) {
        device.reloadTexture(texture, width, height, nullptr);
    }
    device.reloadTexture(
        ssaoBuffer,
        width / getSSAODownsample(),
        height / getSSAODownsample(),
        nullptr
    );
    device.bindFramebuffer(0);
}

std::unique_ptr<ImageData> GBuffer::toImage() const {
    auto data = std::make_unique<ubyte[]>(width * height * 3);
    device().readTexture(colorBuffer, ImageFormat::RGB888, data.get());
    return std::make_unique<ImageData>(
        ImageFormat::RGB888, width, height, std::move(data)
    );
}

uint GBuffer::getWidth() const {
    return width;
}

uint GBuffer::getHeight() const {
    return height;
}
