#include "hall_foc.hpp"
#include "hardware.hpp"
#include <cmath>

namespace {
constexpr float kTwoPi = 6.2831853071795864769f;
}

HALLFOC::HALLFOC(Flash& flash) : FOC(flash) {
    load_config();
}

void HALLFOC::load_config() {
    FOC::load_config();
    HallCalibration calibration{};
    bool loaded = true;
    for (unsigned i = 0; i < 6 && loaded; ++i) {
        uint32_t state = 0U;
        loaded = flash.read_value(kHallStateKeys[i], state) && state >= 1U && state <= 6U
            && flash.read_value(kHallEdgeKeys[i], calibration.edges[i]);
        calibration.states[i] = static_cast<uint8_t>(state);
    }
    loaded = loaded && valid_hall_calibration(calibration);
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (loaded) {
        calibration_ = calibration;
    }
    calibration_loaded_ = loaded;
    __set_PRIMASK(mask);
}

void HALLFOC::reset() {
    FOC::reset();
    position_ = velocity_ = 0.0f;
    last_update_us_ = 0U;
    last_sector_ = 0U;
    tracking_ = sample_valid_ = false;
}

void HALLFOC::set_measure(const float& c1, const float& c2, const float& c3, const float& vbus,
                          const float& state, const bool& state_is_trustable) {
    sample_valid_ = state_is_trustable && calibration_loaded_;
    if (!sample_valid_) {
        tracking_ = false;
        return;
    }

    const uint8_t raw_state = static_cast<uint8_t>(state);
    int index = 0;
    for (; index < 6; ++index) {
        if (calibration_.states[index] == raw_state) {
            break;
        }
    }
    if (index == 6) {
        tracking_ = false;
        sample_valid_ = false;
        return;
    }
    const uint32_t now = static_cast<uint32_t>(BSP::get_time_us());
    const uint32_t elapsed_us = now - last_update_us_;
    if (!tracking_ || elapsed_us > 2000U) {
        position_ = static_cast<float>(index) + 0.5f;
        velocity_ = 0.0f;
        tracking_ = true;
    } else {
        int delta = index - static_cast<int>(last_sector_);
        if (delta > 3) {
            delta -= 6;
        }
        if (delta < -3) {
            delta += 6;
        }
        if (delta < -1 || delta > 1) {
            tracking_ = false;
            sample_valid_ = false;
            return;
        }

        const float dt = static_cast<float>(elapsed_us) * 1e-6f;
        position_ += dt * velocity_;
        float error = static_cast<float>(index) - std::floor(position_);
        if (error > 3.0f) {
            error -= 6.0f;
        }
        if (error < -3.0f) {
            error += 6.0f;
        }
        position_ += dt * kKp * error;
        velocity_ += dt * kKi * error;
        if (std::fabs(velocity_) < 0.5f * dt * kKi) {
            velocity_ = 0.0f;
        }
        if (position_ >= 6.0f) {
            position_ -= 6.0f;
        }
        if (position_ < 0.0f) {
            position_ += 6.0f;
        }
    }
    last_sector_ = static_cast<uint8_t>(index);
    last_update_us_ = now;

    const int phase_sector = static_cast<int>(position_);
    const float fraction = position_ - static_cast<float>(phase_sector);
    const float start = calibration_.edges[phase_sector];
    float span = calibration_.edges[(phase_sector + 1) % 6] - start;
    if (span < 0.0f) {
        span += kTwoPi;
    }
    const float electrical = start + fraction * span;
    const float mechanical = electrical / static_cast<float>(n);
    FOC::set_measure(c1, c2, c3, vbus, mechanical, true);
}

bool HALLFOC::get_output(float& v1, float& v2, float& v3) {
    if (!sample_valid_) {
        v1 = v2 = v3 = 0.0f;
        return false;
    }
    return FOC::get_output(v1, v2, v3);
}
