#pragma once

#include "dl_detect_base.hpp"
#include "dl_model_base.hpp"
#include <list>

class YoloDetect : public dl::detect::Detect
{
private:
    dl::Model *m_model = nullptr;

    std::list<dl::detect::result_t> m_results;

    float m_score_thr = 0.5000f;
    float m_nms_thr = 0.5000f;

    int m_input_w = 0;
    int m_input_h = 0;

    bool preprocess(const dl::image::img_t &img);

    void postprocess(const dl::image::img_t &img);

public:
    YoloDetect();

    ~YoloDetect() override;

    std::list<dl::detect::result_t> &run(
        const dl::image::img_t &img
    ) override;

    dl::detect::Detect &set_score_thr(
        float score_thr, int idx = 0
    ) override;

    dl::detect::Detect &set_nms_thr(
        float nms_thr, int idx = 0
    ) override;

    dl::Model *get_raw_model(
        int idx = 0
    ) override;
};