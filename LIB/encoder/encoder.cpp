#include "encoder.hpp"
#include "hardware.hpp"
#include "stm32g4xx_hal.h"

Encoder::Encoder(Flash &flash) : flash(flash)
{

}

Encoder::~Encoder() = default;

bool Encoder::init()
{
    return true;
}

bool Encoder::get_value(float& rad, float& omega, uint64_t* sample_time_us)
{
    uint64_t sample_time = 0U;
    const uint32_t interrupt_mask = __get_PRIMASK();
    __disable_irq();
    rad = rad_;
    omega = omega_;
    sample_time = encoder_update_us_;
    __set_PRIMASK(interrupt_mask);

    if (sample_time_us != nullptr) {
        *sample_time_us = sample_time;
    }
    return sample_time != 0U && (BSP::get_time_us() - sample_time) <= 2000U;
}

bool Encoder::get_calibration_value(float& value, float& omega, uint64_t* sample_time_us)
{
    return get_value(value, omega, sample_time_us);
}

void Encoder::record_value(float rad)
{
    const uint64_t now = BSP::get_time_us();
    float next_omega = omega_;
    if (encoder_update_us_ != 0U && now > encoder_update_us_) {
        constexpr float kTwoPi = 6.28318530717958647692f;
        constexpr float kPi = 3.14159265358979323846f;
        float delta = rad - rad_;
        if (delta > kPi) delta -= kTwoPi;
        if (delta < -kPi) delta += kTwoPi;
        const float raw_omega = delta * (1000000.0f / static_cast<float>(now - encoder_update_us_));
        next_omega = 0.5f * omega_ + 0.5f * raw_omega;
    }
    const uint32_t interrupt_mask = __get_PRIMASK();
    __disable_irq();
    rad_ = rad;
    omega_ = next_omega;
    encoder_update_us_ = now;
    __set_PRIMASK(interrupt_mask);
}
