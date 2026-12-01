#include "audio_probe.hpp"
#include "detection_selection.hpp"
#include "audio_svm.hpp"
#include "audio_features.hpp"
#include "bsp/esp-bsp.h"
#include "esp_codec_dev.h"
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <cstdint>
#include <cstring>
#include <algorithm>
#include <cstdio>
static const char *TAG="AUDIO_PROBE";
static void audio_task(void *) {
    auto mic=bsp_audio_codec_microphone_init();
    if(!mic) { ESP_LOGE(TAG,"Microphone init failed"); vTaskDelete(nullptr); return; }
    esp_codec_dev_sample_info_t fs={}; fs.sample_rate=22050; fs.channel=1; fs.bits_per_sample=16;
    int rc=esp_codec_dev_open(mic,&fs);
    if(rc!=0) { ESP_LOGE(TAG,"Open failed: %d",rc); vTaskDelete(nullptr); return; }
    rc=esp_codec_dev_set_in_gain(mic,24.0f);
    if(rc!=0) ESP_LOGW(TAG,"Gain setting failed: %d",rc);
    auto pcm=(int16_t*)heap_caps_malloc(AUDIO_SAMPLES*sizeof(int16_t),MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT);
    if(!pcm || !audio_features_init()) { ESP_LOGE(TAG,"Audio initialization failed: PCM=%p, free PSRAM=%u, largest PSRAM block=%u", (void*)pcm, (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM), (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM)); heap_caps_free(pcm); esp_codec_dev_close(mic); vTaskDelete(nullptr); return; }
    ESP_LOGI(TAG,"FFT initialized: 2048 points; recording 5-second windows");
    static int16_t samples[1024];
    int used=0;
    while(true) {
        rc=esp_codec_dev_read(mic,samples,sizeof(samples));
        if(rc!=0) { ESP_LOGE(TAG,"Read failed: %d",rc); used=0; vTaskDelay(pdMS_TO_TICKS(500)); continue; }
        int take=std::min(1024,AUDIO_SAMPLES-used);
        memcpy(pcm+used,samples,take*sizeof(int16_t)); used+=take;
        if(used==AUDIO_SAMPLES) {
            float f[62];
#if ACTIVE_AUDIO_MODEL != AUDIO_KMEANS
            float enhanced[94];
            float *extra=enhanced;
#else
            float *extra=nullptr;
#endif
            TickType_t start=xTaskGetTickCount();
            if(audio_all_features(pcm,f,extra)) {
                ESP_LOGI(TAG,"Feature extraction: %lld ms",(long long)((xTaskGetTickCount()-start)*portTICK_PERIOD_MS));
#if ACTIVE_AUDIO_MODEL != AUDIO_SVM
                ESP_LOGI(TAG,"K-means cluster: %d",audio_cluster(f));
#endif
#if ACTIVE_AUDIO_MODEL != AUDIO_KMEANS
                TickType_t svm_start=xTaskGetTickCount();
                const char *label=audio_svm_predict(enhanced);
                ESP_LOGI(TAG,"SVM sound: %s; inference: %lld ms",label,(long long)((xTaskGetTickCount()-svm_start)*portTICK_PERIOD_MS));
#endif
            } else ESP_LOGE(TAG,"Feature extraction failed");
            used=0;
        }
        vTaskDelay(1);
    }
}
void start_audio_probe() {
    if(xTaskCreatePinnedToCore(audio_task,"audio_probe",8192,nullptr,3,nullptr,0)!=pdPASS) ESP_LOGE(TAG,"Task creation failed");
}
