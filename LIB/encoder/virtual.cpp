#include "virtual.hpp"

#include "hardware.hpp"

VirtualEncoder::VirtualEncoder(Flash& flash) : Encoder(flash)
{
}

bool VirtualEncoder::init()
{
    return true;
}

bool VirtualEncoder::get_value(float& rad, float& omega, uint64_t* sample_time_us)
{
    rad = 0.0f;
    omega = 0.0f;
    if (sample_time_us != nullptr) {
        *sample_time_us = BSP::get_time_us();
    }
    return false;
}

bool VirtualEncoder::calib(bool) {
    return false;
}
