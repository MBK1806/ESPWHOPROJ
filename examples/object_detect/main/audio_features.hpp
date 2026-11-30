#pragma once
#include <cstdint>
constexpr int AUDIO_SAMPLES=110250;
bool audio_features_init();
bool audio_all_features(const int16_t*,float out[62], float *enh=nullptr);
int audio_cluster(const float*);
