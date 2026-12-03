#include "hall.hpp"
#include "hardware.hpp"
#include <cmath>

namespace {
constexpr float kTwoPi = 6.2831853071795864769f;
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

bool HALL::get_calibration_value(float& value, float& omega, uint64_t* sample_time_us) {
    const uint8_t state = read_state();
    value = static_cast<float>(state);
    omega = 0.0f;
    if (sample_time_us != nullptr) {
        *sample_time_us = BSP::get_time_us();
    }
    return state >= 1U && state <= 6U;
}

bool HALL::get_value(float& rad, float& omega, uint64_t* sample_time_us) {
    const uint8_t state = read_state();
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
