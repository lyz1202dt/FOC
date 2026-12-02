#pragma once

#include "controller.hpp"
#include "hall.hpp"
#include "hall_calibration.hpp"

class HALLCalib : public Controller {
public:
    HALLCalib(Flash& flash, HALL& hall_encoder);
    void reset() override;
    void set_measure(const float& c1, const float& c2, const float& c3, const float& vbus,
                     const float& rad, const bool& rad_is_trustable) override;
    bool get_output(float& v1, float& v2, float& v3) override;
    bool get_result(HallCalibration& calibration, bool& success) const;

private:
    static constexpr uint32_t kAlignUs = 500000U;
    static constexpr uint32_t kSweepUs = 5000000U; // 2.5 electrical turns.
    HALL& hall_;
    HallCalibration result_{};
    uint64_t start_us_{0};
    uint8_t last_state_{0};
    uint8_t transitions_{0};
    uint8_t samples_[6]{};
    bool sample_valid_{false};
    bool started_{false};
    bool have_state_{false};
    bool complete_{false};
    bool success_{false};
};
