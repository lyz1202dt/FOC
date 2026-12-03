#pragma once

#include "encoder.hpp"
#include "gpio.hpp"
#include "hall_calibration.hpp"

class HALL : public Encoder {
public:
    HALL(Flash& flash, bsp::GpioPin& pa, bsp::GpioPin& pb, bsp::GpioPin& pc);
    bool init() override;
    // A=1、B=2、C=4；校准后返回机械角及机械角速度。
    bool get_value(float& rad, float& omega, uint64_t* sample_time_us = nullptr) override;
    bool get_calibration_value(float& value, float& omega,
                               uint64_t* sample_time_us = nullptr) override;
    uint8_t read_state() const;

private:
    static constexpr float kKp = 200.0f;
    static constexpr float kKi = 10000.0f;

    bsp::GpioPin& pa_;
    bsp::GpioPin& pb_;
    bsp::GpioPin& pc_;
    HallCalibration calibration_{};
    int32_t pole_pairs_{1};
    float offset_{0.0f};
    float position_{0.0f};
    float velocity_{0.0f};
    uint32_t last_update_us_{0U};
    uint8_t last_sector_{0U};
    bool tracking_{false};
    bool calibration_loaded_{false};
};
