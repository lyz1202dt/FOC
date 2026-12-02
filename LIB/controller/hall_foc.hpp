#pragma once

#include "foc.hpp"
#include "hall_calibration.hpp"

// HALL::get_value() supplies the raw A/B/C pin state (1 to 6), not an angle.
class HALLFOC : public FOC {
public:
    explicit HALLFOC(Flash& flash);
    void load_config() override;
    bool calibrated() const { return calibration_loaded_; }
    void reset() override;
    void set_measure(const float& c1, const float& c2, const float& c3, const float& vbus,
                     const float& state, const bool& state_is_trustable) override;
    bool get_output(float& v1, float& v2, float& v3) override;

private:
    static constexpr float kKp = 200.0f;
    static constexpr float kKi = 10000.0f;

    HallCalibration calibration_{};
    float position_{0.0f};  // Electrical sector position, wrapped to [0, 6).
    float velocity_{0.0f};  // Sectors per second.
    uint32_t last_update_us_{0U};
    uint8_t last_sector_{0U};
    bool tracking_{false};
    bool sample_valid_{false};
    bool calibration_loaded_{false};
};
