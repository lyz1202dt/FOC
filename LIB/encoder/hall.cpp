#include "hall.hpp"
#include "hardware.hpp"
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

HALL::HALL(Flash& flash, bsp::GpioPin& pa, bsp::GpioPin& pb, bsp::GpioPin& pc)
    : Encoder(flash), pa_(pa), pb_(pb), pc_(pc) {}

bool HALL::init() {
    HallCalibration calibration{};
    int32_t pole_pairs = 0;
    float offset = 0.0f;
    bool loaded = flash.read_value("foc/n", pole_pairs) && pole_pairs > 0
        && flash.read_value("foc/offset", offset) && std::isfinite(offset);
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
        pole_pairs_ = pole_pairs;
        offset_ = offset;
    }
    calibration_loaded_ = loaded;
    position_ = velocity_ = 0.0f;
    last_update_us_ = 0U;
    last_sector_ = 0U;
    tracking_ = false;
    __set_PRIMASK(mask);
    return true; // 未校准时仍允许运行霍尔校准控制器。
}

uint8_t HALL::read_state() const {
    return static_cast<uint8_t>((pa_.read() == GPIO_PIN_SET ? 1U : 0U) |
                                (pb_.read() == GPIO_PIN_SET ? 2U : 0U) |
                                (pc_.read() == GPIO_PIN_SET ? 4U : 0U));
}

bool HALL::calib(bool enable) {
    if (enable) {
        calibration_result_ = {};
        for (auto& sample : calibration_samples_) sample = 0U;
        calibration_start_us_ = BSP::get_time_us();
        calibration_last_state_ = calibration_transitions_ = 0U;
        calibration_have_state_ = false;
        calibration_valid_ = true;
        calibrating_.store(true, std::memory_order_release);
        return true;
    }
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    calibrating_.store(false, std::memory_order_release);
    const HallCalibration result = calibration_result_;
    const uint8_t transitions = calibration_transitions_;
    uint8_t samples[6];
    for (unsigned i = 0; i < 6; ++i) samples[i] = calibration_samples_[i];
    const bool valid = calibration_valid_;
    const uint64_t start_us = calibration_start_us_;
    __set_PRIMASK(mask);
    if (!valid || BSP::get_time_us() - start_us < kAlignUs + kSweepUs || transitions < 12U
        || !valid_hall_calibration(result)) {
        return false;
    }
    for (unsigned i = 0; i < 6; ++i) {
        if (samples[i] < 2U || !flash.write_value(kHallStateKeys[i], static_cast<uint32_t>(result.states[i]))
            || !flash.write_value(kHallEdgeKeys[i], result.edges[i])) {
            return false;
        }
    }
    return flash.fresh() && init();
}

bool HALL::get_value(float& rad, float& omega, uint64_t* sample_time_us) {
    const uint8_t state = read_state();
    if (calibrating_.load(std::memory_order_acquire)) {
        rad = static_cast<float>(state);
        omega = 0.0f;
        const uint64_t now = BSP::get_time_us();
        if (sample_time_us != nullptr) {
            *sample_time_us = now;
        }
        if (state < 1U || state > 6U) {
            calibration_valid_ = false;
            return false;
        }
        const uint64_t elapsed = now - calibration_start_us_;
        if (elapsed >= kAlignUs && elapsed < kAlignUs + kSweepUs && calibration_valid_) {
            if (!calibration_have_state_) {
                calibration_last_state_ = state;
                calibration_have_state_ = true;
            } else if (state != calibration_last_state_) {
                const unsigned index = calibration_transitions_ % 6U;
                if (calibration_transitions_ < 6U) {
                    for (unsigned i = 0; i < calibration_transitions_; ++i) {
                        if (calibration_result_.states[i] == state) {
                            calibration_valid_ = false;
                            return false;
                        }
                    }
                    calibration_result_.states[index] = state;
                } else if (calibration_result_.states[index] != state) {
                    calibration_valid_ = false;
                    return false;
                }
                const float phase = std::fmod(kTwoPi * (static_cast<float>(elapsed - kAlignUs) / 2000000.0f), kTwoPi);
                float& edge = calibration_result_.edges[index];
                if (calibration_samples_[index] == 0U) {
                    edge = phase;
                } else {
                    edge = std::fmod(edge + std::remainder(phase - edge, kTwoPi)
                        / static_cast<float>(calibration_samples_[index] + 1U) + kTwoPi, kTwoPi);
                }
                ++calibration_samples_[index];
                ++calibration_transitions_;
                calibration_last_state_ = state;
            }
        }
        return calibration_valid_;
    }
    if (!calibration_loaded_ || state == 0U || state == 7U) {
        tracking_ = false;
        return false;
    }
    int index = 0;
    for (; index < 6; ++index) {
        if (calibration_.states[index] == state) {
            break;
        }
    }
    if (index == 6) {
        tracking_ = false;
        return false;
    }

    const uint32_t now = static_cast<uint32_t>(BSP::get_time_us());
    const uint32_t elapsed_us = now - last_update_us_;
    if (!tracking_ || elapsed_us > 2000U) {
        position_ = static_cast<float>(index) + 0.5f;
        velocity_ = 0.0f;
        tracking_ = true;
    } else {
        int delta = index - static_cast<int>(last_sector_);
        if (delta > 3) delta -= 6;
        if (delta < -3) delta += 6;
        if (delta < -1 || delta > 1) {
            tracking_ = false;
            return false;
        }
        const float dt = static_cast<float>(elapsed_us) * 1e-6f;
        position_ += dt * velocity_;
        float error = static_cast<float>(index) - std::floor(position_);
        if (error > 3.0f) error -= 6.0f;
        if (error < -3.0f) error += 6.0f;
        position_ += dt * kKp * error;
        velocity_ += dt * kKi * error;
        if (std::fabs(velocity_) < 0.5f * dt * kKi) velocity_ = 0.0f;
        if (position_ >= 6.0f) position_ -= 6.0f;
        if (position_ < 0.0f) position_ += 6.0f;
    }
    last_sector_ = static_cast<uint8_t>(index);
    last_update_us_ = now;

    const int sector = static_cast<int>(position_);
    const float fraction = position_ - static_cast<float>(sector);
    const float start = calibration_.edges[sector];
    float span = calibration_.edges[(sector + 1) % 6] - start;
    if (span < 0.0f) span += kTwoPi;
    rad = (start + fraction * span) / static_cast<float>(pole_pairs_) + offset_;
    omega = velocity_ * (span / static_cast<float>(pole_pairs_));
    if (sample_time_us != nullptr) *sample_time_us = now;
    return true;
}
