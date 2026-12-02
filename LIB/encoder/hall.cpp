#include "hall.hpp"
#include "hardware.hpp"

HALL::HALL(Flash& flash, bsp::GpioPin& pa, bsp::GpioPin& pb, bsp::GpioPin& pc)
    : Encoder(flash), pa_(pa), pb_(pb), pc_(pc) {}

uint8_t HALL::read_state() const {
    return static_cast<uint8_t>((pa_.read() == GPIO_PIN_SET ? 1U : 0U) |
                                (pb_.read() == GPIO_PIN_SET ? 2U : 0U) |
                                (pc_.read() == GPIO_PIN_SET ? 4U : 0U));
}

bool HALL::get_value(float& rad, float& omega, uint64_t* sample_time_us) {
    omega = 0.0f;
    if (sample_time_us != nullptr) {
        *sample_time_us = BSP::get_time_us();
    }
    const uint8_t state = read_state();
    rad = static_cast<float>(state);
    return state != 0U && state != 7U;
}
