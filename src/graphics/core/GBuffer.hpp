#pragma once

#include "typedefs.hpp"
#include "commons.hpp"
#include "ImageData.hpp"

class GBuffer : public Bindable {
public:
    GBuffer(uint width, uint height);
    ~GBuffer() override;

    void bind() const override;
    void bindSSAO() const;
    void unbind() const override;

    void bindBuffers() const;
    void bindSSAOBuffer() const;

    void bindDepthBuffer(uint drawFbo);

    void resize(uint width, uint height);

    uint getWidth() const;
    uint getHeight() const;

    std::unique_ptr<ImageData> toImage() const;

    uint getSSAODownsample() const;
private:
    uint width;
    uint height;

    uint colorBuffer;
    uint positionsBuffer;
    uint normalsBuffer;
    uint emissionBuffer;
    uint depthBuffer;
    uint ssaoBuffer;
    uint fbo;
    uint ssaoFbo;
};
