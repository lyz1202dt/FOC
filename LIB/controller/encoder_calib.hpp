#pragma once

#include "calib.hpp"
#include <cstdint>

class EncoderCalib : public Calib {
public:
    explicit EncoderCalib(Flash& flash);
    void reset() override;
    void set_measure(
        const float& c1, const float& c2, const float& c3, const float& vbus, const float& rad, const bool& rad_is_trustable) override;
    bool get_output(float& v1, float& v2, float& v3) override;
    bool take_result() override;
    bool save_result() override;

private:
    static constexpr uint64_t kAlignmentTimeUs = 2000000U;
    uint64_t alignment_start_us_{0U};
    bool sample_valid_{false};
    bool complete_{false};
};
