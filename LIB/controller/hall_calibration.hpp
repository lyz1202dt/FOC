#pragma once

#include <cstdint>

struct HallCalibration {
    uint8_t states[6];  // 正向电角度旋转时进入各扇区的引脚位值。
    float edges[6];     // 进入对应扇区时的电角度，rad。
};

bool valid_hall_calibration(const HallCalibration& calibration);
