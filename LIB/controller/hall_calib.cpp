#include "hall_calib.hpp"
#include "hardware.hpp"
#include "arm_math.h"
#include <cmath>

namespace {
constexpr float kTwoPi = 6.2831853071795864769f;
}

bool valid_hall_calibration(const HallCalibration& data) {
    uint8_t seen = 0U;
    for (unsigned i = 0; i < 6; ++i) {
        const uint8_t state = data.states[i];
        if (state < 1U || state > 6U || (seen & (1U << state)) != 0U ||
            !std::isfinite(data.edges[i]) || data.edges[i] < 0.0f || data.edges[i] >= kTwoPi) {
            return false;
        }
        seen |= static_cast<uint8_t>(1U << state);
    }
    for (unsigned i = 0; i < 6; ++i) {
        const uint8_t difference = data.states[i] ^ data.states[(i + 1U) % 6U];
        if (difference != 1U && difference != 2U && difference != 4U) {
            return false;
        }
        const float span = std::fmod(data.edges[(i + 1U) % 6U] - data.edges[i] + kTwoPi, kTwoPi);
        if (span < 0.3f || span > 1.8f) {
            return false;
        }
    }
    return true;
}

HALLCalib::HALLCalib(Flash& flash)
    : Calib(flash) {}

void HALLCalib::reset() {
    result_ = {};
    start_us_ = 0U;
    hall_state_ = 0U;
    last_state_ = transitions_ = 0U;
    for (auto& sample : samples_) sample = 0U;
    sample_valid_ = started_ = have_state_ = complete_ = success_ = false;
}

void HALLCalib::set_measure(const float& c1, const float& c2, const float& c3, const float& vbus,
                            const float& rad, const bool& rad_is_trustable) {
    sample_valid_ = rad_is_trustable && std::isfinite(vbus) && vbus >= 6.0f &&
                    std::isfinite(c1) && std::fabs(c1) <= 10.0f &&
                    std::isfinite(c2) && std::fabs(c2) <= 10.0f &&
                    std::isfinite(c3) && std::fabs(c3) <= 10.0f;
    if (sample_valid_) {
        hall_state_ = static_cast<uint8_t>(rad);
    }
}

bool HALLCalib::get_output(float& v1, float& v2, float& v3) {
    v1 = v2 = v3 = 0.0f;
    if (complete_) return true;
    if (!sample_valid_) {
        complete_ = true;
        return true;
    }
    const uint64_t now = BSP::get_time_us();
    if (!started_) {
        start_us_ = now;
        started_ = true;
    }
    const uint64_t elapsed = now - start_us_;
    float phase = 0.0f;
    if (elapsed >= kAlignUs) {
        const uint64_t sweep_elapsed = elapsed - kAlignUs;
        if (sweep_elapsed >= kSweepUs) {
            success_ = transitions_ >= 12U;
            for (unsigned i = 0; i < 6; ++i) {
                success_ = success_ && samples_[i] >= 2U;
            }
            complete_ = true;
            return true;
        }
        phase = kTwoPi * (static_cast<float>(sweep_elapsed) / 2000000.0f);
        phase = std::fmod(phase, kTwoPi);
        const uint8_t state = hall_state_;
        if (!have_state_) {
            last_state_ = state;
            have_state_ = true;
        } else if (state != last_state_) {
            const unsigned index = transitions_ % 6U;
            if (transitions_ < 6U) {
                for (unsigned i = 0; i < transitions_; ++i) {
                    if (result_.states[i] == state) {
                        complete_ = true;
                        return true;
                    }
                }
                result_.states[index] = state;
            } else if (result_.states[index] != state) {
                complete_ = true;
                return true;
            }
            float& edge = result_.edges[index];
            if (samples_[index] == 0U) {
                edge = phase;
            } else {
                edge = std::fmod(edge + std::remainder(phase - edge, kTwoPi) /
                                 static_cast<float>(samples_[index] + 1U) + kTwoPi, kTwoPi);
            }
            ++samples_[index];
            ++transitions_;
            last_state_ = state;
        }
    }
    // Fixed 1 V d-axis voltage in the commanded electrical frame.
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
    if (complete) {
        saved_result_ = result_;
        saved_success_ = success_;
    }
    __set_PRIMASK(mask);
    return complete;
}

bool HALLCalib::save_result() {
    if (!saved_success_ || !valid_hall_calibration(saved_result_)) {
        return false;
    }
    for (unsigned i = 0; i < 6; ++i) {
        if (!flash.write_value(kHallStateKeys[i], static_cast<uint32_t>(saved_result_.states[i]))
            || !flash.write_value(kHallEdgeKeys[i], saved_result_.edges[i])) {
            return false;
        }
    }
    return flash.fresh();
}
