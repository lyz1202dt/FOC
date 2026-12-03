#pragma once

#include "encoder.hpp"
#include "gpio.hpp"
#include "hall_calibration.hpp"
#include <atomic>

class HALL : public Encoder {
public:
    HALL(Flash& flash, bsp::GpioPin& pa, bsp::GpioPin& pb, bsp::GpioPin& pc);
    bool init() override;
    bool get_value(float& rad, float& omega, uint64_t* sample_time_us = nullptr) override;
    bool calib(bool enable) override;
    uint8_t read_state() const;

private:
    static constexpr float kKp = 200.0f;
    static constexpr float kKi = 10000.0f;
    static constexpr uint64_t kAlignUs = 500000U;
    static constexpr uint64_t kSweepUs = 5000000U;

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
    std::atomic<bool> calibrating_{false};
    HallCalibration calibration_result_{};
    uint64_t calibration_start_us_{0U};
    uint8_t calibration_last_state_{0U};
    uint8_t calibration_transitions_{0U};
    uint8_t calibration_samples_[6]{};
    bool calibration_have_state_{false};
    bool calibration_valid_{false};
};
