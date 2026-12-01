#include "motor.hpp"
#include "comm.hpp"
#include "debug_comm.hpp"
#include "encoder_calib.hpp"
#include "estimater.hpp"
#include "flash.hpp"
#include "foc.hpp"
#include "hall.hpp"
#include "hall_calib.hpp"
#include "idel.hpp"
#include "mit.hpp"
#include "motor_calib.hpp"
#include "pack.h"
#include "portmacro.h"
#include "projdefs.h"
#include "voc.hpp"
#include <cstring>

Motor::Motor(Flash& flash, CommManager& comm_manager, BSP::SVPWM& svpwm)
    : flash_(flash)
    , comm_manager_(comm_manager)
    , svpwm_(svpwm)
    , memory_poll_(32, 6) {
}

bool Motor::enable(bool enable) {
    const uint32_t interrupt_mask = __get_PRIMASK();
    __disable_irq();
    enable_motor_ = false;
    bool success  = false;
    if (driver_ != nullptr) {
        if (enable && motor_is_ready_ && core_error_ == 0U) {
            last_voltage_[0] = last_voltage_[1] = last_voltage_[2] = 0.0f;
            enable_motor_                                          = driver_->enable_pwm(true);
            success                                                = enable_motor_;
        } else {
            success = driver_->enable_pwm(false) && !enable;
        }
    }
    if (!enable && controller_ != nullptr
        && (controller_ == controllers_[ControllerType::CONTROLLER_ENCODER_CALIB]
            || controller_ == controllers_[ControllerType::CONTROLLER_HALL_CALIB]
            || controller_ == controllers_[ControllerType::CONTROLLER_MOTOR_CALIB])) {
        controller_->reset();
    }
    __set_PRIMASK(interrupt_mask);
    return success;
}

bool Motor::install_driver(Encoder* encoder, MotorDriver* driver, HALL* hall_encoder) {
    if (init_started_ || encoder == nullptr || driver == nullptr || (hall_encoder != nullptr && hall_encoder != encoder)) {
        return false;
    }
    encoder_ = encoder;
    driver_  = driver;
    hall_encoder_ = hall_encoder;
    return true;
}

bool Motor::init() {
    if (init_started_) {
        return motor_is_ready_ && core_error_ == 0U;
    }
    init_started_ = true;
    event_queue_  = xQueueCreate(8, sizeof(void*));
    if (event_queue_ == nullptr) {
        core_error_ = 0x09;
        return false;
    }

    for (int i = 0; i < comm_manager_.comm_num(); i++) {       // 为所有信道来源注册命令接收回调
        if (!comm_manager_.register_recv_callback(
                [this](Command* data) {
                    on_command(data);
                },
                i)) {
            core_error_ = 0x21;
            return false;
        }
    }

    if (driver_ == nullptr) {                                  // 未装配有效的驱动器
        core_error_ = 0x01;
        return false;
    }

    if (encoder_ == nullptr) {                                 // 未装配有效的编码器
        core_error_ = 0x02;
        return false;
    }

    int estimater_type = 0;
    flash_.read_value("components/estimater", estimater_type); // 加载配置指定的Estimater
    switch (estimater_type) {                                  // 根据配置的编码器读取数据
    case 0:                                                    // 默认估计器
        estimater_ = new Estimater(flash_);
        break;
    default: estimater_ = nullptr;
    }
    if (estimater_ == nullptr) {                               // Estimater类构造失败，进入ERROR状态
        core_error_ = 0x03;
        return false;
    }

    // 创建全部控制器
    controllers_[ControllerType::CONTROLLER_IDEL] = new class IDEL(flash_);
    controllers_[ControllerType::CONTROLLER_FOC]  = new class FOC(flash_);
    controllers_[ControllerType::CONTROLLER_MIT] =
        new class MIT(flash_, static_cast<class FOC*>(controllers_[ControllerType::CONTROLLER_FOC]));
    controllers_[ControllerType::CONTROLLER_TEST]          = new class VOC(flash_);
    controllers_[ControllerType::CONTROLLER_MOTOR_CALIB]   = new MotorCalib(flash_);
    controllers_[ControllerType::CONTROLLER_ENCODER_CALIB] = new EncoderCalib(flash_);
    if (hall_encoder_ != nullptr) {
        controllers_[ControllerType::CONTROLLER_HALL_CALIB] = new HALLCalib(flash_, *hall_encoder_);
    }
    // INIT 先保持 IDEL 且关闭输出，由慢循环请求校准或目标控制器。
    controller_ = next_controller_ = controllers_[ControllerType::CONTROLLER_IDEL];
    next_estimater_                = estimater_;

    if (controller_ == nullptr) {
        core_error_ = 0x04;
        return false;
    }

    if (!encoder_->init()) {
        core_error_ = 0x05;
        return false;
    }

    if (!driver_->init()) {
        core_error_ = 0x06;
        return false;
    }
    if (!driver_->is_ready()) {
        core_error_ = 0x08;
        return false;
    }

    svpwm_.register_timer_update_cb([this]() {
        fast_loop();
    });
    svpwm_.enable_timer(true);                                 // 启动定时器，触发ADC采样
    if (!driver_->self_check()) {                              // 自检，校准电流采样
        core_error_ = 0x0B;
        return false;
    }

    int32_t auto_send_freq = 0;
    flash_.read_value("comm/auto_send_freq", auto_send_freq);
    if (auto_send_freq > 0) {
        // 周期向上取整到 tick，至少一个 tick；0 或负值禁用主动发送。
        const uint32_t frequency = static_cast<uint32_t>(auto_send_freq);
        const TickType_t period  = static_cast<TickType_t>((static_cast<uint32_t>(configTICK_RATE_HZ) + frequency - 1U) / frequency);
        auto_send_timer_         = xTimerCreate("motor_auto_send", period, pdTRUE, this, [](TimerHandle_t timer) {
            auto* motor = static_cast<Motor*>(pvTimerGetTimerID(timer));
            Command command{.cmd = 0x06, .size = 0};
            // 定时器服务任务只投递事件；队列或内存池满时丢弃本次上报。
            motor->on_command(&command);
        });
        if (auto_send_timer_ == nullptr) {
            core_error_ = 0x0C;
            return false;
        }
        if (xTimerStart(auto_send_timer_, 0) != pdPASS) {
            // init 位于任务上下文，允许等待删除命令入队。
            if (xTimerDelete(auto_send_timer_, portMAX_DELAY) == pdPASS) {
                auto_send_timer_ = nullptr;
            }
            core_error_ = 0x0D;
            return false;
        }
    }

    const uint32_t interrupt_mask = __get_PRIMASK();
    __disable_irq();
    motor_is_ready_ = true;
    __set_PRIMASK(interrupt_mask);
    return true;
}

bool Motor::fast_loop() {
    if (core_error_)                                           // 错误码没有清除，不执行控制
        return false;

    if (!motor_is_ready_) {
        return true;
    }

    // 驱动器在此轮询故障 GPIO；ISR 中不读取 SPI 状态寄存器。
    if (!driver_->is_ready()) {
        enable_motor_ = false;
        driver_->enable_pwm(false);
        last_voltage_[0] = last_voltage_[1] = last_voltage_[2] = 0.0f;
        core_error_                                            = 0x20;
        notify_error(core_error_);
        return false;
    }

    if (next_estimater_ && next_estimater_ != estimater_) {
        estimater_ = next_estimater_;
    }
    if (next_controller_ && next_controller_ != controller_) {
        controller_ = next_controller_;
        controller_->reset();
    }

    float dcbus_vol;
    float current[3];
    float voltage[3]{last_voltage_[0], last_voltage_[1], last_voltage_[2]};
    if (!driver_->get_vbus_voltage(dcbus_vol) || !driver_->get_phrase_current(current[0], current[1], current[2])) {
        stop_output();
        return false;
    }
    /**Debug*/
    jscope_phase_current_a = current[0];
    jscope_phase_current_b = current[1];
    jscope_phase_current_c = current[2];
    jscope_bus_voltage     = dcbus_vol;
    /**Debug*/

    float encoder_rad            = 0.0f;
    uint64_t encoder_sample_us   = 0U;
    const bool encoder_available = encoder_->get_value(encoder_rad, 2000U, &encoder_sample_us);
    estimater_->set_raw_rad(encoder_rad, encoder_available, encoder_sample_us);
    estimater_->set_raw_vol(dcbus_vol, voltage[0], voltage[1], voltage[2]);
    estimater_->set_raw_cur(current[0], current[1], current[2]);

    float estimatered_rad   = 0.0f;
    float estimatered_omega = 0.0f;
    bool success            = estimater_->update();
    success                 = estimater_->get_value(estimatered_rad, estimatered_omega) && success;

    if (!enable_motor_)                                        // 未使能电机，正常退出，不执行控制
    {
        stop_output();
        return true;
    }


    controller_->set_measure(current[0], current[1], current[2], dcbus_vol, encoder_rad, encoder_available);
    if (!controller_->get_output(voltage[0], voltage[1], voltage[2])) {
        stop_output();
        return false;
    }
    if (!driver_->set_phrase_voltage(voltage[0], voltage[1], voltage[2])) {
        stop_output();
        return false;
    }
    last_voltage_[0] = voltage[0];
    last_voltage_[1] = voltage[1];
    last_voltage_[2] = voltage[2];

    return true;
}

void Motor::stop_output() {
    if (controller_ == controllers_[ControllerType::CONTROLLER_ENCODER_CALIB]
        || controller_ == controllers_[ControllerType::CONTROLLER_HALL_CALIB]
        || controller_ == controllers_[ControllerType::CONTROLLER_MOTOR_CALIB]) {
        controller_->reset();
    }
    driver_->set_phrase_voltage(0.0f, 0.0f, 0.0f);
    last_voltage_[0] = 0.0f;
    last_voltage_[1] = 0.0f;
    last_voltage_[2] = 0.0f;
}

bool Motor::handle_event() {
    Command* command = nullptr;
    xQueueReceive(event_queue_, &command, portMAX_DELAY);
    uint32_t cmd = command->cmd;
    bool success = true;
    if (cmd == 0x01)                                           // 启动/停止控制输出fast_loop
    {
        enable(command->data[0] ? true : false);
    } else if (cmd == 0x02)                                    // 请求切入IDEL模式
    {
        Controller* controller        = controllers_[ControllerType::CONTROLLER_IDEL];
        const uint32_t interrupt_mask = __get_PRIMASK();
        __disable_irq();
        next_controller_ = controller;
        next_state       = State::IDEL;
        __set_PRIMASK(interrupt_mask);
    } else if (cmd == 0x03)                                    // 请求切入开环测试
    {
        if (core_error_ == 0)                                  // 无错误允许切换
        {
            Controller* controller = controllers_[ControllerType::CONTROLLER_TEST];
            // Flash 配置在任务上下文读取，随后发布控制器切换。
            static_cast<VOC*>(controller)->load_config();
            const uint32_t interrupt_mask = __get_PRIMASK();
            __disable_irq();
            next_controller_ = controller;
            next_state       = State::TEST;
            __set_PRIMASK(interrupt_mask);
        }
    } else if (cmd == 0x04)                                    // 请求切入FOC闭环
    {
        if (core_error_ == 0)                                  // 无错误允许切换
        {
            Controller* controller = controllers_[ControllerType::CONTROLLER_FOC];
            // Flash 配置在任务上下文读取，随后发布控制器切换。
            static_cast<class FOC*>(controller)->load_config();
            const uint32_t interrupt_mask = __get_PRIMASK();
            __disable_irq();
            next_controller_ = controller;
            next_state       = State::FOC;
            __set_PRIMASK(interrupt_mask);
        }
    } else if (cmd == 0x05)                                    // 设置FOC参考力矩电流
    {
        controllers_[ControllerType::CONTROLLER_FOC]->controller_reference(command->data, sizeof(float));
    } else if (cmd == 0x06)                                    // 请求获取电机状态
    {
        uint8_t send_buffer[sizeof(Command) + sizeof(MotorStatus)];
        Command* pack        = (Command*)send_buffer;
        pack->cmd            = 0x16;
        pack->size           = sizeof(MotorStatus);
        MotorStatus* payload = (MotorStatus*)pack->data;
        controller_->controller_status(&(payload->current), sizeof(float));
        estimater_->get_value(payload->position, payload->velocity);
        payload->status = 0;                                   // TODO:填写状态/错误码


        // 状态请求的结果同时发送
        for (int channel = 0; channel < comm_manager_.comm_num(); ++channel) {
            if (comm_manager_[channel]->allow_send())
                comm_manager_.send_pack(pack, channel);
        }
    } else if (cmd == 0x07) // 设置参数值(存储的格式为:size(uint8_t)|c_str|data)
    {
        constexpr size_t kMaxPayloadSize = 32U - sizeof(Command);
        if (command->size < 4U || command->size > kMaxPayloadSize) {
            memory_poll_.release_blob(command);
            return false;
        }
        const size_t value_length = command->data[0];
        const char* key           = reinterpret_cast<const char*>(command->data + 1U);
        const char* key_end       = static_cast<const char*>(std::memchr(key, '\0', command->size - 1U));
        if (key_end == nullptr || key_end == key || value_length == 0U) {
            memory_poll_.release_blob(command);
            return false;
        }
        const size_t value_offset = 1U + static_cast<size_t>(key_end - key) + 1U;
        if (value_length != command->size - value_offset || !flash_.write_raw(key, command->data + value_offset, value_length)) {
            memory_poll_.release_blob(command);
            return false;
        }
    } else if (cmd == 0x08) // 请求参数值,向所有通道发送一次参数的值
    {
        constexpr size_t kMaxPayloadSize = 32U - sizeof(Command);
        if (command->size < 3U || command->size > kMaxPayloadSize) {
            memory_poll_.release_blob(command);
            return false;
        }
        const size_t value_length = command->data[0];
        const char* key           = reinterpret_cast<const char*>(command->data + 1U);
        const char* key_end       = static_cast<const char*>(std::memchr(key, '\0', command->size - 1U));
        if (key_end == nullptr || key_end == key || value_length == 0U) {
            memory_poll_.release_blob(command);
            return false;
        }
        const size_t value_offset = 1U + static_cast<size_t>(key_end - key) + 1U;
        if (value_offset != command->size || value_length > kMaxPayloadSize - value_offset
            || !flash_.read_raw(key, command->data + value_offset)) {
            memory_poll_.release_blob(command);
            return false;
        }
        command->size = static_cast<uint32_t>(value_offset + value_length);
        bool sent     = true;
        for (int channel = 0; channel < comm_manager_.comm_num(); ++channel) {
            if (!comm_manager_.send_pack(command, channel)) {
                sent = false;
            }
        }
        memory_poll_.release_blob(command);
        return sent;
    } else if (cmd == 0x09) // 保存参数值到flash中
    {
        if (!flash_.fresh()) {
            memory_poll_.release_blob(command);
            return false;
        }
    } else if (cmd == 0x0A) // 清除错误信息
    {
        core_error_ = 0;
    } else if (cmd == 0xFF) // 驱动器错误
    {
        const uint32_t interrupt_mask = __get_PRIMASK();
        __disable_irq();
        next_controller_ = controller_ = controllers_[ControllerType::CONTROLLER_IDEL];
        controller_->reset();
        next_state = state = State::ERROR;
        bsp::hardware::led.write(true);
        __set_PRIMASK(interrupt_mask);

        // 在任务上下文且恢复中断后发起 SPI 传输，完成回调依赖中断。
        // 只读取故障类型，不清除硬件故障或恢复功率输出。
        if (driver_ != nullptr) {
            driver_->update_error();
        }
    }
    memory_poll_.release_blob(command);
    return success;
}

// 启动状态机及状态反馈；仅由慢循环任务调用。
bool Motor::slow_loop() {
    const uint32_t interrupt_mask = __get_PRIMASK();
    __disable_irq();
    const State current_state = state;
    __set_PRIMASK(interrupt_mask);

    if (current_state == State::INIT) {
        int32_t motor_calibrate = 0;
        flash_.read_value("setup/motor_calib", motor_calibrate);
        if (motor_calibrate) {
            __disable_irq();
            if (enable(true)) {
                next_controller_ = controllers_[ControllerType::CONTROLLER_MOTOR_CALIB];
                next_state       = State::MOTOR_MEASURE;
            } else {
                core_error_ = 0x22;
                next_state  = State::ERROR;
            }
            __set_PRIMASK(interrupt_mask);
        } else {
            int32_t calibrate = 1;
            flash_.read_value("setup/encoder_calib", calibrate);
            if (calibrate) {
                __disable_irq();
                enable(true);
                next_controller_ = controllers_[hall_encoder_ != nullptr ? ControllerType::CONTROLLER_HALL_CALIB
                                                                          : ControllerType::CONTROLLER_ENCODER_CALIB];
                next_state = hall_encoder_ != nullptr ? State::HALL_MEASURE : State::MEASURE;
                __set_PRIMASK(interrupt_mask);
            } else {
                // 跳过校准时，霍尔必须已有有效的边沿表。
                if (hall_encoder_ != nullptr && !hall_encoder_->calibrated()) {
                    core_error_ = 0x23;
                    next_state  = State::ERROR;
                } else {
                    int32_t auto_start = 0;
                    flash_.read_value("setup/auto", auto_start);
                    if (auto_start) {
                        static_cast<class VOC*>(controllers_[ControllerType::CONTROLLER_TEST])->load_config();
                    }
                    __disable_irq();
                    next_controller_ = controllers_[auto_start ? ControllerType::CONTROLLER_TEST : ControllerType::CONTROLLER_IDEL];
                    next_state       = auto_start ? State::TEST : State::IDEL;
                    enable(auto_start != 0);
                    __set_PRIMASK(interrupt_mask);
                }
            }
        }
    } else if (current_state == State::MOTOR_MEASURE) {
        MotorCalib::Result result{};
        auto* calib = static_cast<MotorCalib*>(controllers_[ControllerType::CONTROLLER_MOTOR_CALIB]);
        if (calib->get_result(result)) {
            enable(false);
            if (!result.success || !flash_.write_value("foc/phase_resistance", result.resistance)
                || !flash_.write_value("foc/phase_inductance", result.inductance) || !flash_.write_value("foc/pid/kp", result.kp)
                || !flash_.write_value("foc/pid/ki", result.ki)) {
                core_error_ = 0x22;
                next_state  = State::ERROR;
            } else {
                int32_t encoder_calibrate = 1;
                flash_.read_value("setup/encoder_calib", encoder_calibrate);
                if (encoder_calibrate) {
                    __disable_irq();
                    next_controller_ = controllers_[hall_encoder_ != nullptr ? ControllerType::CONTROLLER_HALL_CALIB
                                                                              : ControllerType::CONTROLLER_ENCODER_CALIB];
                    next_state = hall_encoder_ != nullptr ? State::HALL_MEASURE : State::MEASURE;
                    enable(true);
                    __set_PRIMASK(interrupt_mask);
                } else {
                    if (hall_encoder_ != nullptr && !hall_encoder_->calibrated()) {
                        core_error_ = 0x23;
                        next_state  = State::ERROR;
                    } else {
                        int32_t auto_start = 0;
                        flash_.read_value("setup/auto", auto_start);
                        if (auto_start) {
                            static_cast<VOC*>(controllers_[ControllerType::CONTROLLER_TEST])->load_config();
                        }
                        __disable_irq();
                        next_controller_ = controllers_[auto_start ? ControllerType::CONTROLLER_TEST : ControllerType::CONTROLLER_IDEL];
                        next_state       = auto_start ? State::TEST : State::IDEL;
                        enable(auto_start != 0);
                        __set_PRIMASK(interrupt_mask);
                    }
                }
            }
        }
    } else if (current_state == State::HALL_MEASURE) {
        HALL::Calibration calibration{};
        bool success = false;
        auto* calib  = static_cast<HALLCalib*>(controllers_[ControllerType::CONTROLLER_HALL_CALIB]);
        if (calib->get_result(calibration, success)) {
            enable(false);
            if (!success || !hall_encoder_->set_calibration(calibration) || !hall_encoder_->enable()
                || !flash_.write_value("foc/offset", 0.0f)) {
                core_error_ = 0x23;
                next_state  = State::ERROR;
            } else {
                int32_t auto_start = 0;
                flash_.read_value("setup/auto", auto_start);
                if (auto_start) {
                    static_cast<VOC*>(controllers_[ControllerType::CONTROLLER_TEST])->load_config();
                }
                __disable_irq();
                next_controller_ = controllers_[auto_start ? ControllerType::CONTROLLER_TEST : ControllerType::CONTROLLER_IDEL];
                next_state       = auto_start ? State::TEST : State::IDEL;
                enable(auto_start != 0);
                __set_PRIMASK(interrupt_mask);
            }
        }
    } else if (current_state == State::MEASURE) {
        auto* calib  = static_cast<EncoderCalib*>(controllers_[ControllerType::CONTROLLER_ENCODER_CALIB]);
        float offset = 0.0f;
        if (calib->get_offset(offset)) {
            enable(false);
            flash_.write_value("foc/offset", offset);
            int32_t auto_start = 0;
            flash_.read_value("setup/auto", auto_start);
            if (auto_start) {
                static_cast<class VOC*>(controllers_[ControllerType::CONTROLLER_TEST])->load_config();
            }
            __disable_irq();
            next_controller_ = controllers_[auto_start ? ControllerType::CONTROLLER_TEST : ControllerType::CONTROLLER_IDEL];
            next_state       = auto_start ? State::TEST : State::IDEL;
            enable(auto_start != 0);
            __set_PRIMASK(interrupt_mask);
        }
    } else if (current_state == State::ERROR) {
        // TODO:提示错误信息
    } else if (current_state == State::FOC) {
        // TODO:指示FOC正常运转
    } else if (current_state == State::MIT) {
        // TODO:指示MIT正常运转
    } else if (current_state == State::IDEL) {
        // 发送心跳包指示设备就绪
    } else if (current_state == State::TEST) {
        // TODO:电压开环测试状态
    }

    Command ok_pack = {.cmd = 0x5A, .size = 0};
    for (int i = 0; i < comm_manager_.comm_num(); i++) {
        if (comm_manager_[i]->allow_send() == 0) {
            comm_manager_.send_pack(&ok_pack, i);
        }
    }
    slow_loop_cnt++;

    state = next_state;               // 更新状态

    return true;
}

// 必须在IRQ上下文调用
bool Motor::notify_error(uint8_t error) {
    Command command{.cmd = 0xFF, .size = 0};
    return on_command(&command);
}

bool Motor::on_command(Command* data) // 支持通信 ISR 和软件定时器任务上下文。
{
    if (data == nullptr || data->size > 32U - sizeof(Command)) {
        return false;
    }
    const size_t size = sizeof(Command) + data->size;
    void* cmd_block   = memory_poll_.require_blob();
    if (cmd_block == nullptr)         // 内存池空间不足，直接退出
        return false;
    memcpy(cmd_block, data, size);
    if (__get_IPSR() != 0U) {
        BaseType_t pxHigherPriorityTaskWoken = pdFALSE;
        if (xQueueSendFromISR(event_queue_, &cmd_block, &pxHigherPriorityTaskWoken) != pdTRUE) {
            memory_poll_.release_blob(cmd_block);
            return false;
        }
        portYIELD_FROM_ISR(pxHigherPriorityTaskWoken);
    } else if (xQueueSend(event_queue_, &cmd_block, 0) != pdTRUE) {
        memory_poll_.release_blob(cmd_block);
        return false;
    }
    return true;
}
