#include "audio_probe.hpp"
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
    if(!pcm || !audio_features_init()) { ESP_LOGE(TAG,"Audio buffer or FFT initialization failed"); heap_caps_free(pcm); esp_codec_dev_close(mic); vTaskDelete(nullptr); return; }
    ESP_LOGI(TAG,"FFT initialized: 2048 points; recording 5-second windows");
    static int16_t samples[1024];
    int used=0;
    const char *names[]={"centroid","bandwidth","rolloff","zcr","rms"};
    while(true) {
        rc=esp_codec_dev_read(mic,samples,sizeof(samples));
        if(rc!=0) { ESP_LOGE(TAG,"Read failed: %d",rc); used=0; vTaskDelay(pdMS_TO_TICKS(500)); continue; }
        int take=std::min(1024,AUDIO_SAMPLES-used);
        memcpy(pcm+used,samples,take*sizeof(int16_t)); used+=take;
        if(used==AUDIO_SAMPLES) {
            float f[10];
            if(audio_spectral_features(pcm,f)) {
                ESP_LOGI(TAG,"FEATURES: 10 values, 216 frames");
                for(int k=0;k<5;k++) ESP_LOGI(TAG,"%s mean=%.7f std=%.7f",names[k],f[2*k],f[2*k+1]);
            } else ESP_LOGE(TAG,"Feature extraction failed");
            used=0;
        }
        vTaskDelay(1);
    }
}
void start_audio_probe() {
    if(xTaskCreate(audio_task,"audio_probe",8192,nullptr,3,nullptr)!=pdPASS) ESP_LOGE(TAG,"Task creation failed");
}
