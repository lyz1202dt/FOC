#include "hall_calib.hpp"
#include "hardware.hpp"
#include "arm_math.h"
#include <cmath>

namespace {
constexpr float kTwoPi = 6.2831853071795864769f;
}

HALLCalib::HALLCalib(Flash& flash) : Calib(flash) {}

void HALLCalib::reset() {
    start_us_ = 0U;
    sample_valid_ = false;
    complete_ = false;
}

void HALLCalib::set_measure(const float& c1, const float& c2, const float& c3, const float& vbus,
                            const float& rad, const bool& rad_is_trustable) {
    sample_valid_ = rad_is_trustable && std::isfinite(vbus) && vbus >= 6.0f &&
                    std::isfinite(c1) && std::fabs(c1) <= 10.0f &&
                    std::isfinite(c2) && std::fabs(c2) <= 10.0f &&
                    std::isfinite(c3) && std::fabs(c3) <= 10.0f;
}

bool HALLCalib::get_output(float& v1, float& v2, float& v3) {
    v1 = v2 = v3 = 0.0f;
    if (complete_) return true;
    if (!sample_valid_) {
        complete_ = true;
        return true;
    }
    const uint64_t now = BSP::get_time_us();
    if (start_us_ == 0U) start_us_ = now;
    const uint64_t elapsed = now - start_us_;
    if (elapsed >= kAlignUs + kSweepUs) {
        complete_ = true;
        return true;
    }
    float phase = 0.0f;
    if (elapsed >= kAlignUs) {
        phase = std::fmod(kTwoPi * (static_cast<float>(elapsed - kAlignUs) / 2000000.0f), kTwoPi);
    }
    const float x = arm_cos_f32(phase);
    const float y = arm_sin_f32(phase);
    v1 = x;
    v2 = -0.5f * x + 0.866025404f * y;
    v3 = -0.5f * x - 0.866025404f * y;
    return true;
}

bool HALLCalib::take_result() {
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    const bool complete = complete_;
    __set_PRIMASK(mask);
    return complete;
}

bool HALLCalib::save_result() {
    return true;
}
