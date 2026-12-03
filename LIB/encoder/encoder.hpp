#pragma once

#include <cstdint>
#include "flash.hpp"

class Encoder {
public:
    explicit Encoder(Flash &flash);
    virtual ~Encoder();
    virtual bool init();                         //启动编码器采样
    virtual bool has_sensor() const { return true; }
    virtual bool get_value(float& rad, float& omega, uint64_t* sample_time_us = nullptr);
    virtual bool get_calibration_value(float& value, float& omega,
                                       uint64_t* sample_time_us = nullptr);
    uint32_t error_;
protected:
    void record_value(float rad);       //线程安全存储数值和时间戳
    Flash &flash;
private:
    uint64_t encoder_update_us_{0};     //上一次编码器更新时间
    float rad_{0.0f};                   //当前转子位置
    float omega_{0.0f};                 //滤波后的机械角速度
};
