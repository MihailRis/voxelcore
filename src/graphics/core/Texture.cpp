#include "Texture.hpp"

#include <memory>

#include "graphics/backend/Device.hpp"

using namespace gfx;

uint Texture::MAX_RESOLUTION = 1024; // Window.initialize overrides it

static TextureFormat to_texture_format(ImageFormat format) {
    return format == ImageFormat::RGBA8888 ? TextureFormat::RGBA8
                                           : TextureFormat::RGB8;
}

Texture::Texture(uint id, uint width, uint height)
    : id(id), width(width), height(height) {
}

Texture::Texture(const ubyte* data, uint width, uint height, ImageFormat format)
    : width(width), height(height) {
    TextureDesc desc {};
    desc.format = to_texture_format(format);
    desc.width = width;
    desc.height = height;
    desc.minFilter = TextureFilter::LINEAR_MIPMAP_NEAREST;
    desc.magFilter = TextureFilter::NEAREST;
    desc.wrap = TextureWrap::REPEAT;
    desc.mipmaps = true;
    id = device().createTexture(desc, data);
}

std::unique_ptr<Texture> Texture::createTarget(
    uint width, uint height, ImageFormat format
) {
    TextureDesc desc {};
    desc.format = to_texture_format(format);
    desc.width = width;
    desc.height = height;
    return std::make_unique<Texture>(
        device().createTexture(desc), width, height
    );
}

Texture::~Texture() {
    device().destroyTexture(id);
}

void Texture::bind() const {
    device().bindTexture(TextureType::TEXTURE_2D, id);
}

void Texture::unbind() const {
    device().bindTexture(TextureType::TEXTURE_2D, 0);
}

void Texture::resize(uint width, uint height) {
    reload(nullptr, width, height);
}

void Texture::reload(const ImageData& image) {
    reload(image.getData(), image.getWidth(), image.getHeight());
}

void Texture::reload(const ubyte* data, uint width, uint height) {
    this->width = width;
    this->height = height;
    device().reloadTexture(id, width, height, data);
    device().generateMipmaps(id);
}

void Texture::reloadPartial(const ImageData& image, uint x, uint y, uint w, uint h) {
    device().updateTexture(id, x, y, w, h, image.getData());
    device().generateMipmaps(id);
}

std::unique_ptr<ImageData> Texture::readData() {
    auto data = std::make_unique<ubyte[]>(width * height * 4);
    device().readTexture(id, ImageFormat::RGBA8888, data.get());
    return std::make_unique<ImageData>(
        ImageFormat::RGBA8888, width, height, std::move(data)
    );
}

void Texture::setNearestFilter() {
    device().setTextureFilter(id, TextureFilter::NEAREST, TextureFilter::NEAREST);
}

void Texture::setMipMapping(bool flag, bool pixelated) {
    TextureFilter filter = TextureFilter::NEAREST;
    if (!pixelated) {
        filter = flag ? TextureFilter::LINEAR_MIPMAP_NEAREST
                      : TextureFilter::LINEAR;
    }
    device().setTextureFilter(id, filter, TextureFilter::NEAREST);
}

std::unique_ptr<Texture> Texture::from(const ImageData* image) {
    uint width = image->getWidth();
    uint height = image->getHeight();
    return std::make_unique<Texture>(
        image->getData(), width, height, image->getFormat()
    );
}

uint Texture::getId() const {
    return id;
}
