#include "Cubemap.hpp"

#include "graphics/backend/Device.hpp"

using namespace gfx;

static uint create_cubemap(uint width, uint height, ImageFormat format) {
    TextureDesc desc {};
    desc.type = TextureType::CUBEMAP;
    desc.format = format == ImageFormat::RGBA8888 ? TextureFormat::RGBA8
                                                  : TextureFormat::RGB8;
    desc.width = width;
    desc.height = height;
    desc.minFilter = TextureFilter::LINEAR;
    desc.magFilter = TextureFilter::LINEAR;
    return device().createTexture(desc);
}

Cubemap::Cubemap(uint width, uint height, ImageFormat format)
    : Texture(create_cubemap(width, height, format), width, height) {
}

void Cubemap::bind() const {
    device().bindTexture(TextureType::CUBEMAP, id);
}

void Cubemap::unbind() const {
    device().bindTexture(TextureType::CUBEMAP, 0);
}

void Cubemap::reload(const ubyte* data, uint width, uint height) {
    this->width = width;
    this->height = height;
    device().reloadTexture(id, width, height, data);
}
