#include "Framebuffer.hpp"

#include "Texture.hpp"
#include "graphics/backend/Device.hpp"

using namespace gfx;

Framebuffer::Framebuffer(std::unique_ptr<Texture> texture)
    : depth(0),
      width(texture->getWidth()),
      height(texture->getHeight()),
      texture(std::move(texture)) {
    fbo = device().createFramebuffer({{this->texture->getId()}, 0});
}

Framebuffer::Framebuffer(uint width, uint height, bool alpha)
    : width(width), height(height) {
    texture = Texture::createTarget(
        width, height, alpha ? ImageFormat::RGBA8888 : ImageFormat::RGB888
    );

    TextureDesc depthDesc {};
    depthDesc.format = TextureFormat::DEPTH24;
    depthDesc.width = width;
    depthDesc.height = height;
    depth = device().createTexture(depthDesc);

    fbo = device().createFramebuffer({{texture->getId()}, depth});
}

Framebuffer::~Framebuffer() {
    device().destroyFramebuffer(fbo);
    if (depth) {
        device().destroyTexture(depth);
    }
}

void Framebuffer::bind() const {
    device().bindFramebuffer(fbo);
}

void Framebuffer::unbind() const {
    device().bindFramebuffer(0);
}

void Framebuffer::resize(uint width, uint height) {
    if (this->width == width && this->height == height) {
        return;
    }
    this->width = width;
    this->height = height;

    if (depth) {
        device().reloadTexture(depth, width, height, nullptr);
    }
    texture->resize(width, height);
    device().bindFramebuffer(0);
}

Texture* Framebuffer::getTexture() const {
    return texture.get();
}

std::shared_ptr<Texture> Framebuffer::getSharedTexture() const {
    return texture;
}

std::unique_ptr<ImageData> Framebuffer::readData() const {
    if (!texture) {
        return nullptr;
    }
    return texture->readData();
}

uint Framebuffer::getWidth() const {
    return width;
}

uint Framebuffer::getHeight() const {
    return height;
}

uint Framebuffer::getFBO() const {
    return fbo;
}
