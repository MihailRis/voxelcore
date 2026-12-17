#pragma once

#include "typedefs.hpp"
#include "commons.hpp"

#include <memory>

class Texture;
class ImageData;

class Framebuffer : public Bindable {
    uint fbo;
    uint depth;
    uint width;
    uint height;
    std::shared_ptr<Texture> texture;
public:
    /// @brief Create framebuffer without depth buffer using existing texture
    explicit Framebuffer(std::unique_ptr<Texture> texture);
    Framebuffer(uint width, uint height, bool alpha=false);
    ~Framebuffer();

    /// @brief Use framebuffer
    void bind() const override;

    /// @brief Stop using framebuffer
    void unbind() const override;

    /// @brief Update framebuffer texture size
    /// @param width new width
    /// @param height new height
    void resize(uint width, uint height);

    /// @brief Get framebuffer color attachment
    Texture* getTexture() const;

    std::shared_ptr<Texture> getSharedTexture() const;

    std::unique_ptr<ImageData> readData() const;

    /// @brief Get framebuffer width
    uint getWidth() const;
    /// @brief Get framebuffer height
    uint getHeight() const;

    uint getFBO() const;
};
