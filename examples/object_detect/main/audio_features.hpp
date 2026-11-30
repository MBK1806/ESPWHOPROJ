#pragma once
#include <cstdint>
constexpr int AUDIO_SAMPLES = 110250;
bool audio_features_init();
bool audio_spectral_features(const int16_t *pcm, float out[10]);
