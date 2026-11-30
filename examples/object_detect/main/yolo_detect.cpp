#include "driver/gpio.h"
#define PEDESTRIAN_LED_GPIO GPIO_NUM_21
#include "yolo_detect.hpp"
#include "model_selection.hpp"
#include "esp_log.h"
#include "esp_heap_caps.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

#if ACTIVE_MODEL != MODEL_PICO

#if ACTIVE_MODEL == MODEL_YOLOV8

extern const uint8_t yolo_model_data[]
    asm("_binary_yolov8n_split_s3_espdl_start");

#elif ACTIVE_MODEL == MODEL_YOLOV9

extern const uint8_t yolo_model_data[]
    asm("_binary_yolov9t_split_s3_espdl_start");

#elif ACTIVE_MODEL == MODEL_YOLO11
extern const uint8_t yolo_model_data[]
    asm("_binary_yolo11n_split_s3_espdl_start");

#endif

static const char *TAG = "YOLO_DETECT";

#if ACTIVE_MODEL == MODEL_YOLO11
static constexpr const char *BOX_OUTPUT = "/model.23/Mul_2_output_0";
static constexpr const char *SCORE_OUTPUT = "/model.23/Sigmoid_output_0";
#else
static constexpr const char *BOX_OUTPUT =
    "/model.22/Mul_2_output_0";

static constexpr const char *SCORE_OUTPUT =
    "/model.22/Sigmoid_output_0";
#endif

struct YoloCandidate
{
    float x1;
    float y1;
    float x2;
    float y2;
    float score;
};

static float calculate_iou(
    const YoloCandidate &a,
    const YoloCandidate &b)
{
    float x1 = std::max(a.x1, b.x1);
    float y1 = std::max(a.y1, b.y1);
    float x2 = std::min(a.x2, b.x2);
    float y2 = std::min(a.y2, b.y2);

    float intersection =
        std::max(0.0f, x2 - x1) *
        std::max(0.0f, y2 - y1);

    float area_a =
        (a.x2 - a.x1) * (a.y2 - a.y1);

    float area_b =
        (b.x2 - b.x1) * (b.y2 - b.y1);

    float union_area =
        area_a + area_b - intersection;

    return union_area > 0.0f
        ? intersection / union_area
        : 0.0f;
}


// MODEL INITIALIZATION

YoloDetect::YoloDetect()
{
    ESP_LOGI(TAG, "Loading YOLO detector");

    ESP_LOGI(
        TAG, "Free PSRAM before: %u",
        (unsigned)heap_caps_get_free_size(
            MALLOC_CAP_SPIRAM)
    );

    m_model = new dl::Model(
        reinterpret_cast<const char *>(
            yolo_model_data),
        fbs::MODEL_LOCATION_IN_FLASH_RODATA,
        0,
        dl::MEMORY_MANAGER_GREEDY,
        nullptr,
        false
    );

    auto *input = m_model->get_input("images");

    if (!input ||
        input->shape.size() != 4 ||
        input->shape[0] != 1 ||
        input->shape[3] != 3 ||
        input->dtype != dl::DATA_TYPE_INT8)
    {
        ESP_LOGE(TAG, "Invalid input tensor");
        return;
    }

    m_input_h = input->shape[1];
    m_input_w = input->shape[2];

    ESP_LOGI(
        TAG, "Model input: %d x %d",
        m_input_w, m_input_h
    );

    ESP_LOGI(
        TAG, "Free PSRAM after: %u",
        (unsigned)heap_caps_get_free_size(
            MALLOC_CAP_SPIRAM)
    );

    ESP_LOGI(TAG, "YOLO detector initialized");
}


YoloDetect::~YoloDetect()
{
    delete m_model;
}


// IMAGE PREPROCESSING

bool YoloDetect::preprocess(
    const dl::image::img_t &img)
{
    if (!m_model ||
        m_input_w <= 0 ||
        m_input_h <= 0 ||
        !img.data ||
        img.width == 0 ||
        img.height == 0)
    {
        return false;
    }

    using namespace dl::image;

    if (img.pix_type != DL_IMAGE_PIX_TYPE_RGB565BE &&
        img.pix_type != DL_IMAGE_PIX_TYPE_RGB565LE)
    {
        ESP_LOGE(TAG, "Unsupported pixel format: %d",
                 (int)img.pix_type);
        return false;
    }

    auto *input = m_model->get_input("images");

    auto *dst =
        input->get_element_ptr<int8_t>();

    if (!dst)
        return false;

    const auto *src =
        static_cast<const uint8_t *>(img.data);

    bool big_endian =
        img.pix_type == DL_IMAGE_PIX_TYPE_RGB565BE;

    float quant_scale = std::ldexp(
        1.0f, -static_cast<int>(input->exponent)
    );

    float resize_scale = std::min(
        (float)m_input_w / img.width,
        (float)m_input_h / img.height
    );

    int resized_w = std::min(
        m_input_w,
        std::max(1, (int)std::round(
            img.width * resize_scale))
    );

    int resized_h = std::min(
        m_input_h,
        std::max(1, (int)std::round(
            img.height * resize_scale))
    );

    int pad_x = (m_input_w - resized_w) / 2;
    int pad_y = (m_input_h - resized_h) / 2;

    auto quantize = [quant_scale](int value)
    {
        int q = (int)std::round(
            (value / 255.0f) * quant_scale
        );

        return static_cast<int8_t>(
            std::max(-128, std::min(127, q))
        );
    };

    for (int y = 0; y < m_input_h; y++)
    {
        for (int x = 0; x < m_input_w; x++)
        {
            int r = 114;
            int g = 114;
            int b = 114;

            if (x >= pad_x &&
                x < pad_x + resized_w &&
                y >= pad_y &&
                y < pad_y + resized_h)
            {
                int src_x =
                    (x - pad_x) * img.width /
                    resized_w;

                int src_y =
                    (y - pad_y) * img.height /
                    resized_h;

                int offset =
                    (src_y * img.width + src_x) * 2;

                uint16_t pixel;

                if (big_endian)
                {
                    pixel =
                        ((uint16_t)src[offset] << 8) |
                        src[offset + 1];
                }
                else
                {
                    pixel =
                        ((uint16_t)src[offset + 1] << 8) |
                        src[offset];
                }

                r = ((pixel >> 11) & 0x1F) * 255 / 31;
                g = ((pixel >> 5) & 0x3F) * 255 / 63;
                b = (pixel & 0x1F) * 255 / 31;
            }

            int index =
                (y * m_input_w + x) * 3;

            dst[index]     = quantize(r);
            dst[index + 1] = quantize(g);
            dst[index + 2] = quantize(b);
        }
    }

    return true;
}


// OUTPUT DECODING AND NMS

void YoloDetect::postprocess(
    const dl::image::img_t &img)
{
    m_results.clear();

    auto *boxes =
        m_model->get_output(BOX_OUTPUT);

    auto *scores =
        m_model->get_output(SCORE_OUTPUT);

    if (!boxes || !scores ||
        boxes->shape.size() != 3 ||
        scores->shape.size() != 3 ||
        boxes->shape[0] != 1 ||
        scores->shape[0] != 1 ||
        boxes->shape[1] != 4 ||
        scores->shape[1] != 80 ||
        boxes->shape[2] != scores->shape[2] ||
        boxes->dtype != dl::DATA_TYPE_INT8 ||
        scores->dtype != dl::DATA_TYPE_INT8)
    {
        ESP_LOGE(TAG, "Invalid output tensors");
        return;
    }

    const auto *box_data =
        boxes->get_element_ptr<int8_t>();

    const auto *score_data =
        scores->get_element_ptr<int8_t>();

    if (!box_data || !score_data)
        return;

    int n = boxes->shape[2];

    float box_scale = std::ldexp(
        1.0f, static_cast<int>(boxes->exponent)
    );

    float score_scale = std::ldexp(
        1.0f, static_cast<int>(scores->exponent)
    );

    float resize_scale = std::min(
        (float)m_input_w / img.width,
        (float)m_input_h / img.height
    );

    int resized_w = std::min(
        m_input_w,
        std::max(1, (int)std::round(
            img.width * resize_scale))
    );

    int resized_h = std::min(
        m_input_h,
        std::max(1, (int)std::round(
            img.height * resize_scale))
    );

    int pad_x = (m_input_w - resized_w) / 2;
    int pad_y = (m_input_h - resized_h) / 2;

    float scale_x = (float)img.width / resized_w;
    float scale_y = (float)img.height / resized_h;

    std::vector<YoloCandidate> candidates;

    float max_person_score = 0.0f;

    for (int i = 0; i < n; i++)
    {
        // COCO class 0 = person

        float score =
            score_data[i] * score_scale;

        max_person_score =
            std::max(max_person_score, score);

        if (score < m_score_thr)
            continue;

        float cx = box_data[i] * box_scale;
        float cy = box_data[n + i] * box_scale;
        float w  = box_data[2 * n + i] * box_scale;
        float h  = box_data[3 * n + i] * box_scale;

        if (w <= 0 || h <= 0)
            continue;

        YoloCandidate candidate;

        candidate.x1 =
            (cx - w / 2 - pad_x) * scale_x;

        candidate.y1 =
            (cy - h / 2 - pad_y) * scale_y;

        candidate.x2 =
            (cx + w / 2 - pad_x) * scale_x;

        candidate.y2 =
            (cy + h / 2 - pad_y) * scale_y;

        candidate.score = score;

        candidate.x1 = std::max(
            0.0f, std::min(
                candidate.x1,
                (float)img.width - 1));

        candidate.x2 = std::max(
            0.0f, std::min(
                candidate.x2,
                (float)img.width - 1));

        candidate.y1 = std::max(
            0.0f, std::min(
                candidate.y1,
                (float)img.height - 1));

        candidate.y2 = std::max(
            0.0f, std::min(
                candidate.y2,
                (float)img.height - 1));

        if (candidate.x2 > candidate.x1 &&
            candidate.y2 > candidate.y1)
        {
            candidates.push_back(candidate);
        }
    }

    ESP_LOGI(
        TAG,
        "Max person score: %.2f%%, candidates: %d",
        max_person_score * 100.0f,
        (int)candidates.size()
    );

    // Sort by confidence, highest first.

    std::sort(
        candidates.begin(),
        candidates.end(),
        [](const YoloCandidate &a,
           const YoloCandidate &b)
        {
            return a.score > b.score;
        }
    );

    std::vector<YoloCandidate> selected;

    // Non-Maximum Suppression

    for (const auto &candidate : candidates)
    {
        bool suppressed = false;

        for (const auto &previous : selected)
        {
            if (calculate_iou(candidate, previous)
                > m_nms_thr)
            {
                suppressed = true;
                break;
            }
        }

        if (!suppressed)
        {
            selected.push_back(candidate);

            if (selected.size() >= 10)
                break;
        }
    }

    // Convert to ESP-WHO detection results.

    for (const auto &candidate : selected)
    {
        dl::detect::result_t result{};

        result.category = 0;
        result.score = candidate.score;

        result.box = {
            (int)candidate.x1,
            (int)candidate.y1,
            (int)candidate.x2,
            (int)candidate.y2
        };

        m_results.push_back(result);
    }
}


// RUN DETECTOR

std::list<dl::detect::result_t> &YoloDetect::run(
    const dl::image::img_t &img)
{
    static bool led_initialized = false;

    if (!led_initialized) {
        gpio_reset_pin(PEDESTRIAN_LED_GPIO);
        gpio_set_direction(PEDESTRIAN_LED_GPIO, GPIO_MODE_OUTPUT);
        gpio_set_level(PEDESTRIAN_LED_GPIO, 0);
        led_initialized = true;
    }

    m_results.clear();

    if (!preprocess(img)) {
        gpio_set_level(PEDESTRIAN_LED_GPIO, 0);
        return m_results;
    }

    m_model->run();

    postprocess(img);

    gpio_set_level(
        PEDESTRIAN_LED_GPIO,
        m_results.empty() ? 0 : 1
    );

    return m_results;
}


// THRESHOLD SETTINGS

dl::detect::Detect &YoloDetect::set_score_thr(
    float score_thr, int idx)
{
    (void)idx;
    m_score_thr = score_thr;
    return *this;
}

dl::detect::Detect &YoloDetect::set_nms_thr(
    float nms_thr, int idx)
{
    (void)idx;
    m_nms_thr = nms_thr;
    return *this;
}

dl::Model *YoloDetect::get_raw_model(int idx)
{
    (void)idx;
    return m_model;
}

#endif