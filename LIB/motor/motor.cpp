#include "motor.hpp"
#include "calib.hpp"
#include "comm.hpp"
#include "debug_comm.hpp"
#include "encoder_calib.hpp"
#include "flash.hpp"
#include "foc.hpp"
#include "hall_calib.hpp"
#include "hardware.hpp"
#include "idel.hpp"
#include "mit.hpp"
#include "motor_parameter_calib.hpp"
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
    if (enable && motor_is_ready_) {
        last_voltage_[0] = last_voltage_[1] = last_voltage_[2] = 0.0f;
        enable_motor_                                          = driver_->enable_pwm(true);
        success                                                = enable_motor_;
    } else {
        success = driver_->enable_pwm(false) && !enable;
    }
    if (!enable
        && (controller_ == controllers_[ControllerType::CONTROLLER_ENCODER_CALIB]
            || controller_ == controllers_[ControllerType::CONTROLLER_MOTOR_CALIB])) {
        controller_->reset();
    }
    __set_PRIMASK(interrupt_mask);
    return success;
}

bool Motor::install_driver(Encoder* encoder, MotorDriver* driver) {
    if (init_started_ || encoder == nullptr || driver == nullptr) {
        return false;
    }
    encoder_ = encoder;
    driver_  = driver;
    return true;
}

bool Motor::init() {
    if (init_started_) {
        return motor_is_ready_ && core_error_ == 0U;
    }
    init_started_ = true;

    event_queue_ = xQueueCreate(8, sizeof(void*));

    for (int i = 0; i < comm_manager_.comm_num(); i++) { // 为所有信道来源注册命令接收回调
        if (!comm_manager_.register_recv_callback(
                [this](Command* data) {
                    on_command(data);
                },
                i)) {
            core_error_ = 0x21;
            return false;
        }
    }

    if (driver_ == nullptr) {                            // 未装配有效的驱动器
        core_error_ = 0x01;
        return false;
    }

    if (encoder_ == nullptr) {                           // 未装配有效的编码器
        core_error_ = 0x02;
        return false;
    }

    int32_t encoder_type = 0;
    flash_.read_value("components/encoder", encoder_type);
    // 霍尔角度由编码器估计，两个编码器类型共用 FOC。
    controllers_[ControllerType::CONTROLLER_IDEL] = new class IDEL(flash_);
    controllers_[ControllerType::CONTROLLER_FOC] = new class FOC(flash_);
    controllers_[ControllerType::CONTROLLER_MIT] =
        new class MIT(flash_, static_cast<class FOC*>(controllers_[ControllerType::CONTROLLER_FOC]));
    controllers_[ControllerType::CONTROLLER_TEST]        = new class VOC(flash_);
    controllers_[ControllerType::CONTROLLER_MOTOR_CALIB] = new MotorParameterCalib(flash_);
    controllers_[ControllerType::CONTROLLER_ENCODER_CALIB] = encoder_type == 3
        ? static_cast<Calib*>(new HALLCalib(flash_)) : static_cast<Calib*>(new EncoderCalib(flash_));

    // INIT 先保持 IDEL 且关闭输出，由慢循环请求校准或目标控制器。
    controller_ = next_controller_ = controllers_[ControllerType::CONTROLLER_IDEL];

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
    svpwm_.enable_timer(true);                           // 启动定时器，触发ADC采样
    if (!driver_->self_check()) {                        // 自检，校准电流采样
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
    if (!motor_is_ready_) {
        return true;
    }

    // 慢循环发布请求后，只在 PWM 周期边界更换控制器。故障时也要确认空闲控制器。
    if (next_controller_ != controller_) {
        controller_ = next_controller_;
        controller_->reset();
    }

    if (core_error_) {
        requested_mode_ = State::ERROR;
        return false;
    }

    // 驱动器在此轮询故障 GPIO；ISR 中不读取 SPI 状态寄存器。
    if (!driver_->is_ready()) {
        enable_motor_ = false;
        driver_->enable_pwm(false);
        last_voltage_[0] = last_voltage_[1] = last_voltage_[2] = 0.0f;
        core_error_                                            = 0x20;
        requested_mode_ = State::ERROR;
        notify_error(core_error_);
        return false;
    }

    float dcbus_vol;
    float current[3];
    float voltage[3]{last_voltage_[0], last_voltage_[1], last_voltage_[2]};
    if (!driver_->get_vbus_voltage(dcbus_vol) || !driver_->get_phrase_current(current[0], current[1], current[2])) {
        stop_output();
        core_error_ = 0x24;
        requested_mode_ = State::ERROR;
        return false;
    }
    /**Debug*/
    jscope_phase_current_a = current[0];
    jscope_phase_current_b = current[1];
    jscope_phase_current_c = current[2];
    jscope_bus_voltage     = dcbus_vol;
    /**Debug*/

    float encoder_rad            = 0.0f;
    float encoder_omega          = 0.0f;
    bool encoder_available = false;
    if (controller_ == controllers_[ControllerType::CONTROLLER_ENCODER_CALIB]) {
        encoder_available = encoder_->get_calibration_value(encoder_rad, encoder_omega);
    } else if (encoder_->has_sensor()) {
        encoder_available = encoder_->get_value(encoder_rad, encoder_omega);
    }
    if (encoder_available) {
        last_rad_   = encoder_rad;
        last_omega_ = encoder_omega;
    }

    if (!enable_motor_)               // 未使能电机，正常退出，不执行控制
    {
        stop_output();
        return true;
    }

    if (!encoder_available
        && (controller_ == controllers_[ControllerType::CONTROLLER_FOC]
            || controller_ == controllers_[ControllerType::CONTROLLER_MIT])) {
        stop_output();
        core_error_ = 0x25;
        requested_mode_ = State::ERROR;
        return false;
    }

    controller_->set_measure(current[0], current[1], current[2], dcbus_vol, encoder_rad, encoder_available);
    if (!controller_->get_output(voltage[0], voltage[1], voltage[2])) {
        stop_output();
        core_error_ = 0x25;
        requested_mode_ = State::ERROR;
        return false;
    }
    if (!driver_->set_phrase_voltage(voltage[0], voltage[1], voltage[2])) {
        stop_output();
        core_error_ = 0x26;
        requested_mode_ = State::ERROR;
        return false;
    }
    last_voltage_[0] = voltage[0];
    last_voltage_[1] = voltage[1];
    last_voltage_[2] = voltage[2];

    return true;
}

void Motor::stop_output() {
    if (controller_ == controllers_[ControllerType::CONTROLLER_ENCODER_CALIB]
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
    if (cmd == 0x01)                  // 请求启动/停止功率输出
    {
        if (command->size == 1U) {
            const bool enable_output = command->data[0] != 0U;
            success                  = enable(enable_output);
            if (!success && enable_output && core_error_ == 0U) {
                if (current_mode_ == State::MOTOR_MEASURE) {
                    core_error_ = 0x22;
                } else if (current_mode_ == State::ENCODER_MEASURE) {
                    core_error_ = 0x23;
                } else {
                    core_error_ = 0x27;
                }
                requested_mode_ = State::ERROR;
            }
        } else {
            success = false;
        }
    } else if (cmd == 0x02)           // 只提交模式请求，由慢循环迁移
    {
        requested_mode_ = State::IDEL;
    } else if (cmd == 0x03)           // 只提交模式请求，由慢循环迁移
    {
        requested_mode_ = State::TEST;
    } else if (cmd == 0x04)           // 只提交模式请求，由慢循环迁移
    {
        requested_mode_ = State::FOC;
    } else if (cmd == 0x05)           // 设置FOC参考力矩电流
    {
        controllers_[ControllerType::CONTROLLER_FOC]->controller_reference(command->data, sizeof(float));
    } else if (cmd == 0x06)           // 请求获取电机状态
    {
        uint8_t send_buffer[sizeof(Command) + sizeof(MotorStatus)];
        Command* pack                 = (Command*)send_buffer;
        pack->cmd                     = 0x16;
        pack->size                    = sizeof(MotorStatus);
        MotorStatus* payload          = (MotorStatus*)pack->data;
        payload->current              = 0.0f;
        const uint32_t interrupt_mask = __get_PRIMASK();
        __disable_irq();
        controller_->controller_status(&(payload->current), sizeof(float));
        payload->position = last_rad_;
        payload->velocity = last_omega_;
        __set_PRIMASK(interrupt_mask);
        payload->status = static_cast<uint32_t>(current_mode_) | (static_cast<uint32_t>(core_error_) << 8U);


        // 状态请求的结果同时发送
        for (int channel = 0; channel < comm_manager_.comm_num(); ++channel) {
            if (comm_manager_[channel]->allow_send())
                comm_manager_.send_pack(pack, channel);
        }
    } else if (cmd == 0x07)           // 设置参数值(存储的格式为:size(uint8_t)|c_str|data)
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
    } else if (cmd == 0x08)           // 请求参数值,向所有通道发送一次参数的值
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
    } else if (cmd == 0x09)           // 保存参数值到flash中
    {
        if (!flash_.fresh()) {
            memory_poll_.release_blob(command);
            return false;
        }
    } else if (cmd == 0x0A)           // 清除错误信息
    {
        core_error_ = 0U;
        requested_mode_ = State::IDEL;
    } else if (cmd == 0xFF)           // 驱动器错误
    {

        driver_->update_error();
    }
    memory_poll_.release_blob(command);
    return success;
}

// 状态、校准及 Flash 写入均在本任务中推进。
bool Motor::slow_loop() {
    if (core_error_ != 0U) {
        requested_mode_ = State::ERROR;
    }

    if (requested_mode_ == State::ERROR && current_mode_ != State::ERROR) {
        enable(false);
        next_controller_ = controllers_[ControllerType::CONTROLLER_IDEL];
        current_mode_ = State::ERROR;
        slow_loop_cnt = 0;
    } else if (current_mode_ == State::INIT) {
        int32_t motor_calibrate = 0;
        int32_t encoder_calibrate = 0;
        int32_t auto_start = 0;
        flash_.read_value("setup/motor_calib", motor_calibrate);
        flash_.read_value("setup/encoder_calib", encoder_calibrate);
        flash_.read_value("setup/auto", auto_start);
        if (auto_start != 0 && requested_mode_ == State::IDEL) {
            requested_mode_ = State::TEST;
        }
        if (motor_calibrate != 0) {
            static_cast<Calib*>(controllers_[ControllerType::CONTROLLER_MOTOR_CALIB])->start();
            next_controller_ = controllers_[ControllerType::CONTROLLER_MOTOR_CALIB];
            current_mode_ = State::MOTOR_MEASURE;
            if (!enable(true)) {
                core_error_ = 0x22;
                requested_mode_ = State::ERROR;
            }
        } else if (encoder_calibrate != 0) {
            static_cast<Calib*>(controllers_[ControllerType::CONTROLLER_ENCODER_CALIB])->start();
            next_controller_ = controllers_[ControllerType::CONTROLLER_ENCODER_CALIB];
            current_mode_ = State::ENCODER_MEASURE;
            if (!enable(true)) {
                core_error_ = 0x23;
                requested_mode_ = State::ERROR;
            }
        } else {
            if (requested_mode_ == State::TEST && !enable(true)) {
                core_error_ = 0x27;
                requested_mode_ = State::ERROR;
            }
            current_mode_ = State::IDEL;
        }
    } else if (current_mode_ == State::MOTOR_MEASURE) {
        auto* calibration = static_cast<Calib*>(controllers_[ControllerType::CONTROLLER_MOTOR_CALIB]);
        if (calibration->take_result()) {
            const bool stopped = enable(false);
            next_controller_ = controllers_[ControllerType::CONTROLLER_IDEL];
            if (!stopped || !calibration->save_result()) {
                core_error_ = 0x22;
                requested_mode_ = State::ERROR;
            } else {
                int32_t encoder_calibrate = 0;
                flash_.read_value("setup/encoder_calib", encoder_calibrate);
                if (encoder_calibrate != 0) {
                    static_cast<Calib*>(controllers_[ControllerType::CONTROLLER_ENCODER_CALIB])->start();
                    next_controller_ = controllers_[ControllerType::CONTROLLER_ENCODER_CALIB];
                    current_mode_ = State::ENCODER_MEASURE;
                    if (!enable(true)) {
                        core_error_ = 0x23;
                        requested_mode_ = State::ERROR;
                    }
                } else {
                    if (requested_mode_ == State::TEST && !enable(true)) {
                        core_error_ = 0x27;
                        requested_mode_ = State::ERROR;
                    }
                    current_mode_ = State::IDEL;
                }
            }
        }
    } else if (current_mode_ == State::ENCODER_MEASURE) {
        auto* calibration = static_cast<Calib*>(controllers_[ControllerType::CONTROLLER_ENCODER_CALIB]);
        if (calibration->take_result()) {
            const bool stopped = enable(false);
            next_controller_ = controllers_[ControllerType::CONTROLLER_IDEL];
            int32_t encoder_type = 0;
            flash_.read_value("components/encoder", encoder_type);
            if (!stopped || !calibration->save_result()
                || (encoder_type == 3 && !encoder_->init())) {
                core_error_ = 0x23;
                requested_mode_ = State::ERROR;
            } else {
                if (requested_mode_ == State::TEST && !enable(true)) {
                    core_error_ = 0x27;
                    requested_mode_ = State::ERROR;
                }
                current_mode_ = State::IDEL;
            }
        }
    } else if (current_mode_ == State::ERROR) {
        if (requested_mode_ == State::IDEL && driver_->is_ready()) {
            current_mode_ = State::IDEL;
        }
    } else if (current_mode_ == State::IDEL) {
        if (requested_mode_ == State::TEST) {
            static_cast<VOC*>(controllers_[ControllerType::CONTROLLER_TEST])->load_config();
            next_controller_ = controllers_[ControllerType::CONTROLLER_TEST];
            current_mode_ = State::TEST;
        } else if (requested_mode_ == State::FOC) {
            int32_t encoder_type = 0;
            flash_.read_value("components/encoder", encoder_type);
            if (encoder_type == 3) encoder_->init();
            static_cast<class FOC*>(controllers_[ControllerType::CONTROLLER_FOC])->load_config();
            next_controller_ = controllers_[ControllerType::CONTROLLER_FOC];
            current_mode_ = State::FOC;
        } else if (++slow_loop_cnt >= 200) {
            slow_loop_cnt = 0;
            Command heartbeat{.cmd = 0x5A, .size = 0};
            for (int channel = 0; channel < comm_manager_.comm_num(); ++channel) {
                if (comm_manager_[channel]->allow_send()) {
                    comm_manager_.send_pack(&heartbeat, channel);
                }
            }
        }
    } else if (current_mode_ == State::TEST || current_mode_ == State::FOC || current_mode_ == State::MIT) {
        if (requested_mode_ == State::IDEL) {
            if (!enable(false)) {
                core_error_ = 0x27;
                requested_mode_ = State::ERROR;
            } else {
                next_controller_ = controllers_[ControllerType::CONTROLLER_IDEL];
                current_mode_ = State::IDEL;
            }
        } else if (requested_mode_ == State::TEST && current_mode_ != State::TEST) {
            static_cast<VOC*>(controllers_[ControllerType::CONTROLLER_TEST])->load_config();
            next_controller_ = controllers_[ControllerType::CONTROLLER_TEST];
            current_mode_ = State::TEST;
        } else if (requested_mode_ == State::FOC && current_mode_ != State::FOC) {
            int32_t encoder_type = 0;
            flash_.read_value("components/encoder", encoder_type);
            if (encoder_type == 3) encoder_->init();
            static_cast<class FOC*>(controllers_[ControllerType::CONTROLLER_FOC])->load_config();
            next_controller_ = controllers_[ControllerType::CONTROLLER_FOC];
            current_mode_ = State::FOC;
        } else if (requested_mode_ == State::MIT && current_mode_ != State::MIT) {
            static_cast<class MIT*>(controllers_[ControllerType::CONTROLLER_MIT])->load_config();
            next_controller_ = controllers_[ControllerType::CONTROLLER_MIT];
            current_mode_ = State::MIT;
        }
    }
    return requested_mode_ != State::ERROR;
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
