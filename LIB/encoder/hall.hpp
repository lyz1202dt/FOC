#pragma once

#include "encoder.hpp"
#include "gpio.hpp"

class HALL : public Encoder {
public:
    HALL(Flash& flash, bsp::GpioPin& pa, bsp::GpioPin& pb, bsp::GpioPin& pc);
    Type type() const override { return Type::HALL; }
    // 固定映射：A=1、B=2、C=4；rad 为三路引脚组合值 1.0f～6.0f，omega 恒为 0.0f。
    bool get_value(float& rad, float& omega, uint64_t* sample_time_us = nullptr) override;
    uint8_t read_state() const;

private:
    bsp::GpioPin& pa_;
    bsp::GpioPin& pb_;
    bsp::GpioPin& pc_;
};
