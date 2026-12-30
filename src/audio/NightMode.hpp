#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

namespace audio {
    // Loudest 50 ms RMS window. Include all interleaved channels and
    // pad short tails with silence so a single late sample cannot dominate.
    inline float measure_level(
        const std::vector<char>& data, int bits, int channels, int rate
    ) {
        if (data.empty() || (bits != 8 && bits != 16) || rate <= 0 || channels <= 0) {
            return 0.0f;
        }
        const size_t window = std::max(1, rate / 20) * size_t(channels);
        const size_t count = data.size() / (bits / 8);
        double peak = 0.0;
        for (size_t start = 0; start < count; start += window) {
            double energy = 0.0;
            for (size_t i = start; i < std::min(start + window, count); ++i) {
                double sample;
                if (bits == 8) {
                    sample = (static_cast<unsigned char>(data[i]) - 128) / 128.0;
                } else {
                    int16_t value;
                    std::memcpy(&value, data.data() + i * 2, sizeof(value));
                    sample = value / 32768.0;
                }
                energy += sample * sample;
            }
            peak = std::max(peak, energy);
        }
        return count ? static_cast<float>(std::sqrt(peak / std::min(window, count))) : 0.0f;
    }

    // Above -20 dBFS, compress the difference to the threshold at 4:1.
    // Never boost quiet sounds, microphone noise, or muted sources.
    inline float night_gain(float volume, float level, float amount) {
        constexpr float threshold = 0.1f;
        float input = level * volume;
        if (amount <= 0.0f || input <= threshold) return volume;
        return volume * std::pow(threshold / input, 0.75f * amount);
    }
}
