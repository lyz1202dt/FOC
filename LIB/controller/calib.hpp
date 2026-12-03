#pragma once

#include "controller.hpp"

class Calib : public Controller {
public:
    using Controller::Controller;

    // 由慢循环在发布校准控制器前调用，清除上一次校准的完成状态。
    virtual void start() { reset(); }
    // 从 PWM 中断侧锁存校准结果；写入 Flash 由慢循环在任务上下文执行。
    virtual bool take_result() = 0;
    virtual bool save_result() = 0;
};
