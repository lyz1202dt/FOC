#include "app_main.hpp"
#include "as5047p.hpp"
#include "as5600.hpp"
#include "comm.hpp"
#include "debug_comm.hpp"
#include "driver.hpp"
#include "drv8301.hpp"
#include "encoder.hpp"
#include "hardware.hpp"
#include "hall.hpp"
#include "main.h"
#include "i2c.hpp"
#include "projdefs.h"
#include "spi.hpp"
#include "virtual.hpp"


#include "comm.hpp"
#include "flash.hpp"
#include "motor.hpp"
#include "uartcomm.hpp"

TaskHandle_t motor_slow_loop_task_handle;
void motor_slow_loop(void* param);

// 存储配置数据
static Flash flash;
static bsp::GpioPin hall_a(HALL_A_GPIO_Port, HALL_A_Pin);
static bsp::GpioPin hall_b(HALL_B_GPIO_Port, HALL_B_Pin);
static bsp::GpioPin hall_c(HALL_C_GPIO_Port, HALL_C_Pin);
void load_components_from_config(Encoder*& encoder, MotorDriver*& driver, HALL*& hall_encoder);

// 组装电机控制器
CommManager comm_manager(2);
UartComm uart_comm(BSP::uart_comm_port());
DebugComm debug_comm;

Motor* motor;

float debug_rad;
extern "C" void app_main(void* param) {
    BSP::time_init();
    BSP::ic_spi_bus().init();
    BSP::sensor_spi_bus().init();
    BSP::sensor_i2c_bus().init();

    flash.init();

    motor=new Motor(flash, comm_manager, BSP::tim1_svpwm());

    //根据Flash配置，构造当前要使用的组件
    Encoder* encoder;
    MotorDriver* driver;
    HALL* hall_encoder = nullptr;
    load_components_from_config(encoder, driver, hall_encoder);
    motor->install_driver(encoder, driver, hall_encoder);

    //组织通信接口
    uart_comm.init();
    comm_manager.register_comm_channel(&uart_comm);     //注册一个串口交互设备
    debug_comm.init();
    comm_manager.register_comm_channel(&debug_comm);    // J-Scope 调试数据
    //TODO:注册CAN设备

    //电机初始化
    //if (1) {
    if (!motor->init()) {
        // 初始化失败时保持输出关闭，不启动控制与事件处理环路。

        //Debug：初始化失败时再次单独尝试启动编码器，并将编码器测到的数字直接存到debug_rad
        if (encoder != nullptr) {
            encoder->init();
        }
        while(1)
        {
            float rad = 0.0f;
            float omega = 0.0f;
            if (encoder != nullptr && encoder->get_value(rad, omega)) {
                debug_rad = rad;
            }
            vTaskDelay(pdMS_TO_TICKS(1));
        }
    }
    //创建状态更新环路
    xTaskCreate(motor_slow_loop, "motor_slow_loop", 256, motor, 1, &motor_slow_loop_task_handle);


    //创建事件处理环路
    while (1) {
        motor->handle_event(); // 阻塞等待并处理电机事件
    }
}

void motor_slow_loop(void* param) {
    Motor* motor=static_cast<Motor*>(param);
    while (1) {
        motor->slow_loop();
        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

// 启动阶段调用一次，构建的组件在整个应用生命周期内供 motor 使用。
void load_components_from_config(Encoder*& encoder, MotorDriver*& driver, HALL*& hall_encoder) {
    int encoder_type = 0;
    flash.read_value("components/encoder", encoder_type);
    switch (encoder_type) {
    case 0: encoder = new VirtualEncoder(flash); break;
    case 1: encoder = new AS5600(flash, BSP::sensor_i2c_bus()); break;
    case 2: encoder = new AS5047P(flash, BSP::sensor_spi_bus(), BSP::sensor_spi_cs()); break;
    case 3:
        hall_encoder = new HALL(flash, hall_a, hall_b, hall_c);
        encoder = hall_encoder;
        break;
    default: encoder = nullptr; break;
    }

    int driver_type = 0; // 未配置时沿用 DRV8301。
    flash.read_value("components/driver", driver_type);
    switch (driver_type) {
    case 0:
        driver = new DRV8301(
            flash, BSP::ic_spi_bus(), BSP::ic_spi_cs(), BSP::tim1_svpwm(), bsp::hardware::adc1,
            BSP::drv8301_enable_gate(), BSP::drv8301_fault(),
            BSP::drv8301_dc_cal());
        break;
    default: driver = nullptr; break;
    }
}
