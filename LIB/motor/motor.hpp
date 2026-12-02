#pragma once

#include "encoder.hpp"
#include "controller.hpp"
#include "driver.hpp"
#include "estimater.hpp"
#include "flash.hpp"
#include "queue.h"
#include "timers.h"
#include <cstdint>
#include "comm.hpp"
#include "memorypoll.hpp"
#include "svpwm.hpp"

class HALL;

class Motor{
public:
    // 注入组件由调用方持有，生命周期须覆盖 Motor 及其定时器回调。
    Motor(Flash& flash, CommManager& comm_manager, BSP::SVPWM& svpwm);

    // 仅在首次调用 init() 前装配；组件由调用方持有，生命周期须覆盖 Motor。
    bool install_driver(Encoder* encoder, MotorDriver* driver, HALL* hall_encoder);
    bool init();  // 在线程上下文准备采样；功率输出关闭，随后由 INIT 状态执行上电流程。
    bool enable(bool enable);  // 仅由 slow_loop 在任务上下文调用
    bool fast_loop();  //在PWM更新中断中调用
    bool slow_loop();   //慢循环，维护状态更新，心跳保活包等
    bool handle_event();    //处理事件（在线程上下文阻塞等待命令）

    Flash& flash_;             //闪存控制器，读写配置文件
    CommManager& comm_manager_; //命令输出和状态反馈
    Encoder* encoder_{nullptr};         //编码器控制器，获取编码器数据
    MotorDriver* driver_{nullptr};      //电机驱动器，获取电流，输出电压
    Controller* controller_{nullptr};   //FOC控制器，输入电流和编码器状态，输出电压
    Estimater* estimater_{nullptr};     //状态估计器，融合传感器与电压/电流供控制使用

    Controller* next_controller_{nullptr};   //FOC控制器，输入电流和编码器状态，输出电压
    Estimater* next_estimater_{nullptr};     //状态估计器，融合传感器与电压/电流供控制使用

    enum ControllerType{
        CONTROLLER_IDEL,                //空闲模式
        CONTROLLER_FOC,                 //FOC运行模式
        CONTROLLER_MOTOR_CALIB,         //电机校准模式
        CONTROLLER_ENCODER_CALIB,       //编码器校准模式
        CONTROLLER_HALL_CALIB,          //霍尔编码器校准模式
        CONTROLLER_TEST,                //测试控制器
        CONTROLLER_MIT,                 //MIT阻抗控制模式
        CONTROLLER_NUM
    };

    enum State{
        IDEL,
        TEST,
        FOC,
        INIT,
        MOTOR_MEASURE,
        MEASURE,
        HALL_MEASURE,
        ERROR,
        MIT
    };

private:
    bool on_command(Command* data);
    bool notify_error(uint8_t error);
    void stop_output();
    bool begin_transition(State target_state, Controller* target_controller, bool enable_after);
    bool begin_normal_mode_from_config();

    BSP::SVPWM& svpwm_;
    tools::MemoryPoll memory_poll_;
    HALL* hall_encoder_{nullptr};
    bool init_started_{false};
    QueueHandle_t event_queue_{nullptr};
    TimerHandle_t auto_send_timer_{nullptr};

    float last_voltage_[3]{0.0f, 0.0f, 0.0f};
    bool enable_motor_{false};
    bool motor_is_ready_{false};

    int slow_loop_cnt{0};
    //Controllers
    Controller* controllers_[ControllerType::CONTROLLER_NUM]{};
    // 仅 slow_loop 写状态；控制器指针由 slow_loop 发布、fast_loop 在 PWM 边界确认。
    State state{State::INIT};
    State transition_state_{State::INIT};
    bool transition_pending_{false};
    bool transition_enable_{false};
    // handle_event 写请求，slow_loop 取走；共享访问使用短暂中断屏蔽。
    State requested_mode_{State::INIT};
    bool mode_request_pending_{false};
    int8_t requested_enable_{-1};
    bool clear_error_requested_{false};
    //code
    uint8_t core_error_{0};
};
