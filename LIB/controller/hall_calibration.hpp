#pragma once

#include <cstdint>

struct HallCalibration {
    uint8_t states[6];  // 正向电角度旋转时进入各扇区的引脚位值。
    float edges[6];     // 进入对应扇区时的电角度，rad。
};

inline constexpr const char* kHallStateKeys[6] = {
    "hall/states/0", "hall/states/1", "hall/states/2",
    "hall/states/3", "hall/states/4", "hall/states/5",
};
inline constexpr const char* kHallEdgeKeys[6] = {
    "hall/edges/0", "hall/edges/1", "hall/edges/2",
    "hall/edges/3", "hall/edges/4", "hall/edges/5",
};

bool valid_hall_calibration(const HallCalibration& calibration);
