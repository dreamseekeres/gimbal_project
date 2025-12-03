//
// Created by 43034 on 2025/11/24.
//

#ifndef GM6020_MOTOR_H
#define GM6020_MOTOR_H

#include <cstdint>
#include "pid.h"


#ifdef __cplusplus
 extern "C" {
#endif




class GM6020_Motor
{
private:
    const float ratio_;  // 减速比

    // 电机状态变量
    float angle_ = 0.0f;
    float delta_angle_ = 0.0f;
    float ecd_angle_ = 0.0f;
    float last_ecd_angle_ = 0.0f;
    float delta_ecd_angle_ = 0.0f;
    float rotate_speed_ = 0.0f;
    float current_ = 0.0f;
    float temp_ = 0.0f;

    // PID控制器
    PID spid_, ppid_;  // 速度环和位置环PID

    // 控制变量
    float target_angle_, fdb_angle_;
    float target_speed_, fdb_speed_, feedforward_speed_;
    float feedforward_current_, output_current_;

    // 控制模式
    enum {
        TORQUE,
        SPEED,
        POSITION_SPEED,
    } control_method_;

    // 电机参数（根据GM6020规格书）
    const float torque_constant_ = 0.741f;    // 扭矩常数 741 mN·m/A
    const float max_torque_ = 1.2f;           // 额定扭矩 1.2N·m
    const float max_current_ = 3.0f;          // 最大电流 3A

    // CAN通信参数
    uint8_t motor_id_ = 1;                    // 电机ID

    // 负载参数（根据实际应用调整）
    const float load_mass_ = 0.5f;            // 负载质量
    const float arm_length_ = 0.1f;           // 力臂长度

public:
    explicit GM6020_Motor(float ratio = 1.0f, uint8_t motor_id = 1,
                         float sp_kp = 0, float sp_ki = 0, float sp_kd = 0,
                         float sp_i_max = 0, float sp_out_max = 0,
                         float pp_kp = 0, float pp_ki = 0, float pp_kd = 0,
                         float pp_i_max = 0, float pp_out_max = 0);
    static float linearMapping(int in, int in_min, int in_max, float out_min, float out_max);

    static float FeedforwardIntensityCalc(float current_angle);




    /**
     * @brief CAN接收回调函数，解析电机反馈数据
     * @param rx_data CAN接收数据（8字节）
     */
    void canRxMsgCallback(const uint8_t rx_data[8]);

    /**
     * @brief 设置位置控制
     * @param target_position 目标位置（度）
     * @param feedforward_speed 前馈速度
     * @param feedforward_current 前馈电流
     */
    void SetPosition(float target_position, float feedforward_speed = 0, float feedforward_current = 0);

    /**
     * @brief 设置速度控制
     * @param target_speed 目标速度（rpm）
     * @param feedforward_current 前馈电流
     */
    void SetSpeed(float target_speed, float feedforward_current = 0);

    /**
     * @brief 设置电流控制
     * @param current 目标电流（A）
     */
    void SetCurrent(float current);

    /**
     * @brief 设置扭矩控制
     * @param torque 目标扭矩（N·m）
     */
    void SetTorque(float torque);

    /**
     * @brief 控制处理函数，根据当前控制模式计算输出
     */
    void handle();

    /**
     * @brief 计算重力补偿前馈电流
     * @param current_angle 当前角度（度）
     * @return 前馈电流值（A）
     */
    float FeedforwardCurrentCalc(float current_angle);

    /**
     * @brief 生成电流控制CAN发送数据
     * @param tx_data 输出CAN数据（8字节）
     * @param cmd_current 目标电流（A）
     * @return CAN标准标识符
     */
    uint16_t generateCurrentCmd(uint8_t tx_data[8], float cmd_current);

    /**
     * @brief 生成电压控制CAN发送数据
     * @param tx_data 输出CAN数据（8字节）
     * @param cmd_voltage 目标电压（-25000~25000）
     * @return CAN标准标识符
     */
    uint16_t generateVoltageCmd(uint8_t tx_data[8], int32_t cmd_voltage);

    /**
     * @brief 获取控制标识符
     * @param is_current_control true:电流控制, false:电压控制
     * @return CAN标准标识符
     */
    uint16_t getControlStdId(bool is_current_control = true);

    /**
     * @brief 获取反馈标识符
     * @return CAN标准标识符
     */
    uint16_t getFeedbackStdId();




    // 获取状态信息
    float getAngle() const { return angle_; }
    float getSpeed() const { return rotate_speed_ / ratio_; }
    float getCurrent() const { return current_; }
    float getOutputCurrent() const { return output_current_; }
    float getTemperature() const { return temp_; }
    uint8_t getMotorId() const { return motor_id_; }

    // 获取当前输出电流指令值（A）
    float getCurrentCommand() const { return output_current_; }

    // 获取当前输出电流指令的整数值（用于CAN发送）
    int16_t getCurrentCommandInt() const {
        return static_cast<int16_t>(output_current_ / max_current_ * 16384.0f);
    }
};

#ifdef __cplusplus
 }
#endif



#endif // GM6020_MOTOR_H