#include "TextureAnimation.hpp"
#include "Texture.hpp"
#include "graphics/backend/Device.hpp"

#include <unordered_set>

void TextureAnimator::addAnimations(const std::vector<TextureAnimation>& animations) {
    for (const auto& elem : animations) {
        addAnimation(elem);
    }
}

void TextureAnimator::update(float delta) {
    std::unordered_set<uint> changedTextures;

    for (auto& elem : animations) {
        if (elem.frames.empty()) {
            continue;
        }
        elem.timer += delta;
        size_t frameNum = elem.currentFrame;
        Frame frame = elem.frames[elem.currentFrame];
        while (elem.timer >= frame.duration) {
            elem.timer -= frame.duration;
            elem.currentFrame++;
            if (elem.currentFrame >= elem.frames.size()) elem.currentFrame = 0;
            frame = elem.frames[elem.currentFrame];
        }
        if (frameNum != elem.currentFrame){
            uint elemDstId = elem.dstTexture->getId();
            uint elemSrcId = elem.srcTexture->getId();

            changedTextures.insert(elemDstId);

            int srcPosY = elem.srcTexture->getHeight() - frame.size.y - frame.srcPos.y; // vertical flip

            gfx::device().copyTextureRegion(
                elemSrcId,
                elemDstId,
                {frame.srcPos.x, srcPosY},
                frame.dstPos,
                frame.size
            );
        }
    }
    for (uint texture : changedTextures) {
        gfx::device().generateMipmaps(texture);
    }
}
