#include "hall.hpp"
#include "hardware.hpp"
#include <cmath>

namespace {
constexpr float kTwoPi = 6.2831853071795864769f;
constexpr float kKp = 200.0f;          // ODrive: Kp = 2 * bandwidth.
constexpr float kKi = 10000.0f;        // ODrive: Ki = Kp^2 / 4, critical damping.
}

HALL::HALL(Flash& flash, bsp::GpioPin& pa, bsp::GpioPin& pb, bsp::GpioPin& pc)
    : Encoder(flash), pa_(pa), pb_(pb), pc_(pc) {}

bool HALL::valid_calibration(const Calibration& data) {
    if (data.magic != kCalibrationMagic || data.pole_pairs == 0 || std::abs(data.pole_pairs) > 64) {
        return false;
    }
    uint8_t seen = 0;
    for (unsigned i = 0; i < 6; ++i) {
        const uint8_t state = data.states[i];
        if ((seen & (1U << state)) != 0U ||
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

bool HALL::init() {
    Calibration saved{};
    if (flash.read_value("hall/calibration", saved) && valid_calibration(saved)) {
        calibration_ = saved;
        enabled_ = true;
    }
    return true;
}

uint8_t HALL::read_state() const {
    return static_cast<uint8_t>((pa_.read() == GPIO_PIN_SET ? 1U : 0U) |
                                (pb_.read() == GPIO_PIN_SET ? 2U : 0U) |
                                (pc_.read() == GPIO_PIN_SET ? 4U : 0U));
}

bool HALL::set_calibration(const Calibration& data) {
    if (__get_IPSR() != 0U || !valid_calibration(data)) {
        return false;
    }
    return flash.write_value("hall/calibration", data);
}

bool HALL::enable() {
    if (__get_IPSR() != 0U) {
        return false;
    }
    Calibration saved{};
    if (!flash.read_value("hall/calibration", saved) || !valid_calibration(saved)) {
        return false;
    }
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    calibration_ = saved;
    position_ = velocity_ = 0.0f;
    last_update_us_ = 0U;
    turns_ = 0;
    tracking_ = false;
    enabled_ = true;
    __set_PRIMASK(mask);
    return true;
}

bool HALL::get_value(float& rad, float& omega, uint64_t* sample_time_us) {
    const uint32_t now = static_cast<uint32_t>(BSP::get_time_us());
    if (sample_time_us != nullptr) {
        *sample_time_us = now;
    }
    if (!enabled_) {
        return false;
    }
    const uint8_t state = read_state();
    int sector = -1;
    for (int i = 0; i < 6; ++i) {
        if (calibration_.states[i] == state) {
            sector = i;
            break;
        }
    }
    if (sector < 0) {
        tracking_ = false;
        return false;
    }

    const uint32_t elapsed_us = now - last_update_us_;
    if (!tracking_ || elapsed_us > 2000U) {
        position_ = static_cast<float>(sector) + 0.5f;
        velocity_ = 0.0f;
        tracking_ = true;
    } else {
        int delta = sector - static_cast<int>(last_sector_);
        if (delta > 3) delta -= 6;
        if (delta < -3) delta += 6;
        if (delta < -1 || delta > 1) {
            tracking_ = false;
            return false;
        }
        const float dt = static_cast<float>(elapsed_us) * 1e-6f;
        position_ += dt * velocity_;
        // Phase detector in sector counts; wrap the error over one electrical turn.
        float error = static_cast<float>(sector) - std::floor(position_);
        if (error > 3.0f) error -= 6.0f;
        if (error < -3.0f) error += 6.0f;
        position_ += dt * kKp * error;
        velocity_ += dt * kKi * error;
        if (std::fabs(velocity_) < 0.5f * dt * kKi) velocity_ = 0.0f;
        if (position_ >= 6.0f) {
            position_ -= 6.0f;
            ++turns_;
        } else if (position_ < 0.0f) {
            position_ += 6.0f;
            --turns_;
        }
    }
    last_sector_ = static_cast<uint8_t>(sector);
    last_update_us_ = now;

    const int index = static_cast<int>(std::floor(position_));
    const float fraction = position_ - static_cast<float>(index);
    const float start = calibration_.edges[index];
    const float span = std::fmod(calibration_.edges[(index + 1) % 6] - start + kTwoPi, kTwoPi);
    const float relative = std::fmod(start - calibration_.edges[0] + kTwoPi, kTwoPi);
    const float electrical = calibration_.edges[0] + relative + fraction * span;
    rad = (electrical + static_cast<float>(turns_) * kTwoPi) /
            static_cast<float>(calibration_.pole_pairs);
    omega = velocity_ * (kTwoPi / (6.0f * static_cast<float>(calibration_.pole_pairs)));
    return std::isfinite(rad);
}
