#include "audio_probe.hpp"
#include "bsp/esp-bsp.h"
#include "esp_codec_dev.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <cmath>
#include <cstdint>

static const char *TAG = "AUDIO_PROBE";
static void audio_task(void *)
{
    auto mic = bsp_audio_codec_microphone_init();
    if (!mic) { ESP_LOGE(TAG, "Microphone init failed"); vTaskDelete(nullptr); return; }
    esp_codec_dev_sample_info_t fs = {};
    fs.sample_rate = 22050;
    fs.channel = 1;
    fs.bits_per_sample = 16;
    int rc = esp_codec_dev_open(mic, &fs);
    if (rc != 0) { ESP_LOGE(TAG, "Open failed: %d", rc); vTaskDelete(nullptr); return; }
    rc = esp_codec_dev_set_in_gain(mic, 24.0f);
    if (rc != 0) ESP_LOGW(TAG, "Gain setting failed: %d", rc);
    ESP_LOGI(TAG, "Recording: %lu Hz, mono, 16-bit", (unsigned long)fs.sample_rate);
    static int16_t samples[1024];
    unsigned blocks = 0, peak = 0;
    double sum = 0;
    while (true) {
        rc = esp_codec_dev_read(mic, samples, sizeof(samples));
        if (rc != 0) { ESP_LOGE(TAG, "Read failed: %d", rc); vTaskDelay(pdMS_TO_TICKS(500)); continue; }
        for (int16_t v : samples) {
            int a = v < 0 ? -(int)v : v;
            if ((unsigned)a > peak) peak = a;
            sum += (double)v * v;
        }
        if (++blocks == 22) {
            float rms = std::sqrt(sum / (22 * 1024));
            ESP_LOGI(TAG, "RMS: %.1f, peak: %u", rms, peak);
            blocks = 0; peak = 0; sum = 0;
        }
        vTaskDelay(1);
    }
}
void start_audio_probe()
{
    if (xTaskCreate(audio_task, "audio_probe", 4096, nullptr, 3, nullptr) != pdPASS)
        ESP_LOGE(TAG, "Task creation failed");
}
