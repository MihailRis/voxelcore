#include "DrawContext.hpp"

#include <utility>

#include "Batch2D.hpp"
#include "Framebuffer.hpp"
#include "graphics/backend/Device.hpp"
#include "window/Window.hpp"

using gfx::device;

static void bind_texture(int unit, const Bindable* texture) {
    device().setTextureUnit(unit);
    if (texture == nullptr) {
        device().bindTexture(gfx::TextureType::TEXTURE_2D, 0);
    } else {
        texture->bind();
    }
}

DrawContext::DrawContext(
    const DrawContext* parent, 
    Window& window,
    Batch2D* g2d
) : window(window),
    parent(parent), 
    viewport(window.getSize()),
    g2d(g2d),
    flushable(g2d)
{}

DrawContext::~DrawContext() {
    if (flushable) {
        flushable->flush();
    }

    while (scissorsCount--) {
        window.popScissor();
    }

    if (parent == nullptr)
        return;

    if (fbo != parent->fbo) {
        if (fbo) {
            fbo->unbind();
        }
        if (parent->fbo) {
            parent->fbo->bind();
        }
    }

    device().setViewport(parent->viewport.x, parent->viewport.y);

    if (depthMask != parent->depthMask) {
        device().setDepthMask(parent->depthMask);
    }
    if (depthTest != parent->depthTest) {
        device().setDepthTest(parent->depthTest);
    }
    if (cullFace != parent->cullFace) {
        device().setCullFace(parent->cullFace);
    }
    if (blendMode != parent->blendMode) {
        device().setBlendMode(parent->blendMode);
    }
    if (lineWidth != parent->lineWidth) {
        device().setLineWidth(parent->lineWidth);
    }

    for (int i = 0; i < textures.size(); i++) {
        if (textures[i] != parent->textures[i]) {
            bind_texture(i, parent->textures[i]);
        }
    }
}

const glm::uvec2& DrawContext::getViewport() const {
    return viewport;
}

Batch2D* DrawContext::getBatch2D() const {
    return g2d;
}

DrawContext DrawContext::sub(Flushable* flushable) const {
    auto ctx = DrawContext(*this);
    ctx.parent = this;
    ctx.flushable = flushable;
    ctx.scissorsCount = 0;
    if (auto batch2D = dynamic_cast<Batch2D*>(flushable)) {
        ctx.g2d = batch2D;
    }
    return ctx;
}

void DrawContext::setViewport(const glm::uvec2& viewport) {
    this->viewport = viewport;
    device().setViewport(viewport.x, viewport.y);
}

void DrawContext::setFramebuffer(Bindable* fbo) {
    if (this->fbo == fbo)
        return;
    this->fbo = fbo;
    if (fbo) {
        fbo->bind();
    }
}

void DrawContext::setDepthMask(bool flag) {
    if (depthMask == flag)
        return;
    depthMask = flag;
    device().setDepthMask(flag);
}

void DrawContext::setDepthTest(bool flag) {
    if (depthTest == flag)
        return;
    depthTest = flag;
    device().setDepthTest(flag);
}

void DrawContext::setCullFace(bool flag) {
    if (cullFace == flag)
        return;
    cullFace = flag;
    device().setCullFace(flag);
}

void DrawContext::setBlendMode(BlendMode mode) {
    if (blendMode == mode)
        return;
    blendMode = mode;
    device().setBlendMode(mode);
}

void DrawContext::setScissors(const glm::vec4& area) {
    window.pushScissor(area);
    scissorsCount++;
}

void DrawContext::setLineWidth(float width) {
    lineWidth = width;
    device().setLineWidth(width);
}

void DrawContext::useTexture(int target, const Bindable* texture) {
    bind_texture(target, texture);
    textures.at(target) = texture;
}
