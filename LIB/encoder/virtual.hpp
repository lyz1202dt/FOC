#pragma once

#include "encoder.hpp"

class VirtualEncoder : public Encoder {
public:
    explicit VirtualEncoder(Flash& flash);
    bool init() override;
    bool has_sensor() const override { return false; }
    bool get_value(float& rad, float& omega, uint64_t* sample_time_us = nullptr) override;
};
