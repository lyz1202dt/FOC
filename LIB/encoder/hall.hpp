#pragma once

#include "encoder.hpp"
#include "gpio.hpp"

class HALL : public Encoder {
public:
    struct Calibration {
        uint32_t magic;
        int32_t pole_pairs;
        uint8_t states[6];             // Forward electrical rotation order.
        uint8_t reserved[2];
        float edges[6];                // Electrical angle at entry to each state, rad.
    };

    static constexpr uint32_t kCalibrationMagic = 0x314C4148U;

    HALL(Flash& flash, bsp::GpioPin& pa, bsp::GpioPin& pb, bsp::GpioPin& pc);
    bool init() override;
    bool get_value(float& value, uint32_t max_age_us, uint64_t* sample_time_us = nullptr) override;
    uint8_t read_state() const;
    bool set_calibration(const Calibration& calibration); // Task context; stores calibration in RAM Flash journal.
    bool enable();                            // Task context; publishes saved calibration to the ISR.
    bool calibrated() const { return enabled_; }

private:
    static bool valid_calibration(const Calibration& calibration);

    bsp::GpioPin& pa_;
    bsp::GpioPin& pb_;
    bsp::GpioPin& pc_;
    Calibration calibration_{};
    float position_{0.0f};              // Circular Hall sector count, [0, 6).
    float velocity_{0.0f};              // Sector counts per second.
    uint32_t last_update_us_{0};
    uint8_t last_sector_{0};
    int32_t turns_{0};
    bool tracking_{false};
    bool enabled_{false};
};
