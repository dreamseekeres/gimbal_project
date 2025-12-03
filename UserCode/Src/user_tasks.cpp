//
// Created by 43034 on 2025/11/24.
//
#include "user_tasks.h"

#include <cmath>
#include <cstring>

#include "bmi088.h"
#include "cmsis_os.h"
#include "GM6020.h"
#include "imu.h"
#include "can.h"
#include "remote_control.h"



//ID1://down,yaw
//ID4//up,pitch


/// 定义任务句柄（在全局作用域）
osThreadId_t controlTaskHandle;
osThreadId_t imuTaskHandle;
osThreadId_t motorTaskHandle;
osThreadId_t canTaskHandle;


IMU_Class imu;
RemoteControl rc;
float target_yaw=0.0f;
float target_pitch=0.0f;


uint8_t tx_data_motor[8] = {0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00};//down,yaw
CAN_RxHeaderTypeDef rx_header_motor;

uint32_t can_tx_mail_box_;

CAN_TxHeaderTypeDef tx_header_motor = {
    .StdId = 0x1FE,
    .ExtId = 0,
    .IDE = CAN_ID_STD,
    .RTR = CAN_RTR_DATA,
    .DLC = 8,
    .TransmitGlobalTime = DISABLE,
  };



// 修改motor的初始化，添加合适的PID参数
GM6020_Motor motor1(1.0f, 1,
                    /* 速度环参数 */ 0.06f, 0.0f, 0.0f, 0.0f, 3.0f,
                    /* 位置环参数 */ 3.1f, 0.0f, 0.0001f, 0.0f, 30000.0f);
GM6020_Motor motor4(1.0f, 4,
                    /* 速度环参数 */ 0.050f, 0.0f, 0.0f, 0.0f, 3.0f,
                    /* 位置环参数 */ 1.5f, 0.7f, 0.0005f, 10.0f, 3033.0f);

float DEAD_ZONE = 0.1f;  // 死区阈值，可调
void applyDeadZone(float& value, float dead_zone) {
    if (std::abs(value) < dead_zone) {
        value = 0.0f;
    }
}


// ------------------ 任务函数实现（示例骨架） ------------------
void control_task(void *arg) {
    // const uint32_t interval_ms = 10000; // 10 seconds
    // const float delta_angle = 10.0f;    // +10 degrees each interval
    //
    // // 计算 tick 间隔（注意可能溢出，但 FreeRTOS tick 通常是 uint32，约 49 天回绕）
    // uint32_t tick_interval = osKernelGetTickFreq() * interval_ms / 1000;
    // uint32_t last_trigger_tick = osKernelGetTickCount(); // 初始触发时间为现在
    for (;;) {
        // // 主控制逻辑
        // uint32_t current_tick = osKernelGetTickCount();
        //
        // // 检查是否经过至少一个 interval（处理 tick 回绕）
        // if ((current_tick - last_trigger_tick) >= tick_interval) {
        //     target_pitch = motor4.getAngle();
        //     target_pitch += delta_angle;
        //
        //     target_yaw += delta_angle;  // 每 10 秒 +10 度
        //     last_trigger_tick = current_tick; // 更新触发时间
        //
        // }

        osDelay(10); // 示例周期
    }
}

void imu_task(void *arg) {
    for (;;) {
        // IMU 数据处理
        imu.acc_calculate();
        imu.gyro_calculate();
        osDelay(10);
    }
}

void motor_task(void *arg) {
    for (;;) {
        if (rc.last_rc_data.s2 == SWITCH_DOWN)
        {
            memset(tx_data_motor, 0, sizeof(tx_data_motor));
        }
        else if (rc.last_rc_data.s2 == SWITCH_UP)
        {
            //解析遥控器角度
            float yaw_input = rc.last_rc_data.ch0;   // 左右 → yaw
            float pitch_input = rc.last_rc_data.ch1; // 上下 → pitch
            applyDeadZone(yaw_input, DEAD_ZONE);
            applyDeadZone(pitch_input, DEAD_ZONE);
            target_yaw = yaw_input * 180;    // ch2 → yaw
            target_pitch = pitch_input * 31 + 141; // ch3 → pitch

            motor1.SetPosition(target_yaw, 0.0f, 0);
            //motor1.SetPosition(0, 0.0f, 0);
            motor1.handle();
            float current1 = motor1.getOutputCurrent();
            int16_t current_int1 = (int16_t)(current1 * 16384.0f / 3.0f);
            tx_data_motor[0] = (current_int1 >> 8) & 0xFF;
            tx_data_motor[1] = (current_int1 >> 8) & 0xFF;




            // //速度环调试

            float current_angle = motor4.getAngle();
            float feedforward_current = motor4.FeedforwardIntensityCalc(current_angle);
            // float target_speed4 = 20.0f;  // 30度/秒
            // motor4.SetSpeed(target_speed4, feedforward_current);
            motor4.SetPosition(target_pitch, 0.0f, feedforward_current);
            motor4.handle();
            float current4 = motor4.getOutputCurrent();
            //float current4 = feedforward_current;
            // float current4 = 0.22f; //测试用常数电流
            int16_t current_int4 = (int16_t)(current4 * 16384.0f / 3.0f);
            tx_data_motor[6] = (current_int4 >> 8) & 0xFF;
            tx_data_motor[7] = current_int4 & 0xFF;
        }
        osDelay(5);  // 持续发送电流命令
    }
}

void can_task(void *arg) {
    for (;;) {
        // CAN 周期性发送
        HAL_CAN_AddTxMessage(&hcan1, &tx_header_motor, tx_data_motor, &can_tx_mail_box_);
        osDelay(10);
    }
}

// ------------------ 初始化函数 ------------------
void user_tasks_init(void) {
    // control task
    bmi088_init();
    rc.init();
    static const osThreadAttr_t control_attr = {
        .name = "control",
        .stack_size = 512,
        .priority = (osPriority_t)osPriorityHigh,
    };
    controlTaskHandle = osThreadNew(control_task, NULL, &control_attr);

    // imu task
    static const osThreadAttr_t imu_attr = {
        .name = "imu",
        .stack_size = 512,
        .priority = (osPriority_t)osPriorityAboveNormal,
    };
    imuTaskHandle = osThreadNew(imu_task, NULL, &imu_attr);

    // motor task
    static const osThreadAttr_t motor_attr = {
        .name = "motor",
        .stack_size = 512,
        .priority = (osPriority_t)osPriorityNormal,
    };
    motorTaskHandle = osThreadNew(motor_task, NULL, &motor_attr);

    // can task
    static const osThreadAttr_t can_attr = {
        .name = "can",
        .stack_size = 512,
        .priority = (osPriority_t)osPriorityNormal,
    };
    canTaskHandle = osThreadNew(can_task, NULL, &can_attr);
}