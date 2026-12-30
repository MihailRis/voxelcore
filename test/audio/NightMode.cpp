#include <gtest/gtest.h>
#include "audio/NightMode.hpp"

TEST(NightMode, LevelsAndGain) {
    using namespace audio;
    std::vector<char> pcm8(200, static_cast<char>(128));
    EXPECT_EQ(measure_level(pcm8, 8, 2, 1000), 0.0f);
    std::fill(pcm8.begin() + 100, pcm8.end(), static_cast<char>(192));
    EXPECT_EQ(measure_level(pcm8, 8, 2, 1000), 0.5f);

    int16_t samples[] = {-16384, 16384};
    std::vector<char> pcm16(sizeof(samples));
    std::memcpy(pcm16.data(), samples, sizeof(samples));
    EXPECT_EQ(measure_level(pcm16, 16, 1, 44100), 0.5f);
    EXPECT_EQ(measure_level({}, 16, 1, 44100), 0.0f);
    EXPECT_EQ(night_gain(1, 1, 0), 1.0f);
    EXPECT_EQ(night_gain(0, 1, 1), 0.0f);
    EXPECT_EQ(night_gain(1, 0.05f, 1), 1.0f);
    EXPECT_EQ(night_gain(0.1f, 1, 1), 0.1f);
    EXPECT_TRUE(std::abs(night_gain(1, 1, 1) - 0.177828f) < 0.00001f);
    EXPECT_TRUE(night_gain(1, 1, 0.5f) > night_gain(1, 1, 1));
    float last = 0.0f;
    for (int i = 1; i <= 100; ++i) {
        float gain = night_gain(i / 100.0f, 0.8f, 1);
        EXPECT_GE(gain, last);
        EXPECT_GE(i / 100.0f, gain);
        last = gain;
    }
}
