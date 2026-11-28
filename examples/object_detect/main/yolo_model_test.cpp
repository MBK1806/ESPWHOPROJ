#include "yolo_model_test.hpp"
#include "model_selection.hpp"
#include "dl_model_base.hpp"
#include "esp_log.h"
#include "esp_heap_caps.h"

#if ACTIVE_MODEL != MODEL_PICO

#if ACTIVE_MODEL == MODEL_YOLOV8
extern const uint8_t yolo_model[] asm("_binary_yolov8n_split_s3_espdl_start");
#elif ACTIVE_MODEL == MODEL_YOLOV9
extern const uint8_t yolo_model[] asm("_binary_yolov9t_split_s3_espdl_start");
#elif ACTIVE_MODEL == MODEL_YOLO11
extern const uint8_t yolo_model[] asm("_binary_yolo11n_split_s3_espdl_start");
#endif

static const char *TAG = "YOLO_TEST";

void test_yolo_model()
{
    ESP_LOGI(TAG, "Loading YOLO model");

    ESP_LOGI(TAG, "Free PSRAM before: %u",
        (unsigned)heap_caps_get_free_size(
            MALLOC_CAP_SPIRAM));

    dl::Model model(
        reinterpret_cast<const char *>(yolo_model),
        fbs::MODEL_LOCATION_IN_FLASH_RODATA,
        0,
        dl::MEMORY_MANAGER_GREEDY,
        nullptr,
        false
    );

    ESP_LOGI(TAG, "Model loaded");

    for (auto &entry : model.get_inputs())
    {
        auto *tensor = entry.second;

        ESP_LOGI(TAG, "Input: %s",
            entry.first.c_str());

        for (int dim : tensor->shape)
            ESP_LOGI(TAG, "Dimension: %d", dim);

        ESP_LOGI(TAG, "Exponent: %d",
            static_cast<int>(tensor->exponent));

        ESP_LOGI(TAG, "Data type: %d",
            static_cast<int>(tensor->dtype));
    }

    for (auto &entry : model.get_outputs())
    {
        auto *tensor = entry.second;

        ESP_LOGI(TAG, "Output: %s",
            entry.first.c_str());

        for (int dim : tensor->shape)
            ESP_LOGI(TAG, "Dimension: %d", dim);

        ESP_LOGI(TAG, "Exponent: %d",
            static_cast<int>(tensor->exponent));

        ESP_LOGI(TAG, "Data type: %d",
            static_cast<int>(tensor->dtype));
    }

    model.profile_memory();

    ESP_LOGI(TAG, "Free PSRAM after: %u",
        (unsigned)heap_caps_get_free_size(
            MALLOC_CAP_SPIRAM));

    ESP_LOGI(TAG, "Running model self-test");

    esp_err_t result = model.test();

    ESP_LOGI(TAG, "Test result: %s",
        esp_err_to_name(result));
}

#else

void test_yolo_model()
{
}

#endif