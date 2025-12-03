//
// Created by 43034 on 2025/11/24.
//

#include "GM6020.h"
#include <cmath>
#include <cstring>
//
// Created by 43034 on 2025/11/24.
//

#include "GM6020.h"
#include <cmath>
#include <cstring>

GM6020_Motor::GM6020_Motor(const float ratio, uint8_t motor_id,
                         float sp_kp, float sp_ki, float sp_kd, float sp_i_max, float sp_out_max,
                         float pp_kp, float pp_ki, float pp_kd, float pp_i_max, float pp_out_max)
    : ratio_(ratio),
      motor_id_(motor_id),
      spid_(sp_kp, sp_ki, sp_kd, sp_i_max, sp_out_max, 0.1f),
      ppid_(pp_kp, pp_ki, pp_kd, pp_i_max, pp_out_max, 0.2f),
      control_method_(TORQUE)
{
    // 初始化变量
    target_angle_ = 0.0f;
    fdb_angle_ = 0.0f;
    target_speed_ = 0.0f;
    fdb_speed_ = 0.0f;
    feedforward_speed_ = 0.0f;
    feedforward_current_ = 0.0f;
    output_current_ = 0.0f;
}

float GM6020_Motor::linearMapping(const int in, const int in_min, const int in_max, const float out_min, const float out_max)
{
    if (in_max == in_min && out_min == out_max) return out_min;
    const float ratio = static_cast<float>(in - in_min) / static_cast<float>(in_max - in_min);
    return out_min + ratio * (out_max - out_min);
}


void GM6020_Motor::canRxMsgCallback(const uint8_t rx_data[8]){
    // 解析CAN报文（根据GM6020通信协议）
    uint16_t read_ecd_angle = (static_cast<uint16_t>(rx_data[0]) << 8) | rx_data[1];
    int16_t read_rotate_speed = static_cast<int16_t>((static_cast<uint16_t>(rx_data[2]) << 8) | rx_data[3]);
    int16_t read_current = static_cast<int16_t>((static_cast<uint16_t>(rx_data[4]) << 8) | rx_data[5]);
    temp_ = static_cast<float>(rx_data[6]);  // 温度信息

    // 计算角度增量（处理0-8191到0-360度的映射和过零问题）
    last_ecd_angle_ = linearMapping(read_ecd_angle, 0, 8191, 0.0f, 360.0f);
    if(last_ecd_angle_ > ecd_angle_) {
        delta_ecd_angle_ = last_ecd_angle_ - ecd_angle_;
        if(delta_ecd_angle_ > 180.0f) delta_ecd_angle_ -= 360.0f;
    }
    else{
        delta_ecd_angle_ = last_ecd_angle_ - ecd_angle_;
        if(delta_ecd_angle_ < -180.0f) delta_ecd_angle_ += 360.0f;
    }

    // 更新状态变量
    rotate_speed_ = static_cast<float>(read_rotate_speed);
    ecd_angle_ = linearMapping(read_ecd_angle, 0, 8191, 0.0f, 360.0f);

    // 电流映射（-16384~16384 对应 -3A~3A）
    current_ = linearMapping(read_current, -16384, 16384, -max_current_, max_current_);

    // 计算累计角度和反馈值
    delta_angle_ = delta_ecd_angle_ / ratio_;
    angle_ += delta_angle_;
    fdb_angle_ = angle_;
    fdb_speed_ = rotate_speed_ / ratio_;
}


void GM6020_Motor::handle() {
    switch (control_method_) {
    case TORQUE:
        // 直接电流控制，output_current_已在SetCurrent/SetTorque中设置
        break;

    case SPEED:
        // 速度环控制，输出电流指令
        output_current_ = spid_.calc(target_speed_, fdb_speed_) + feedforward_current_;
        break;

    case POSITION_SPEED:
        // 位置-速度串级控制
        float speed_target = ppid_.calc(target_angle_, fdb_angle_) + feedforward_speed_;
        output_current_ = spid_.calc(speed_target, fdb_speed_) + feedforward_current_;
        break;
    }

    // 电流限幅保护（根据GM6020规格，最大±3A）
    output_current_ = std::fmax(std::fmin(output_current_, max_current_), -max_current_);
}



void GM6020_Motor::SetPosition(float target_position, float feedforward_speed, float feedforward_current) {
    control_method_ = POSITION_SPEED;
    target_angle_ = target_position;
    feedforward_speed_ = feedforward_speed;
    feedforward_current_ = feedforward_current;
}

void GM6020_Motor::SetSpeed(float target_speed, float feedforward_current) {
    control_method_ = SPEED;
    target_speed_ = target_speed;
    feedforward_current_ = feedforward_current;
}

void GM6020_Motor::SetCurrent(float current) {
    control_method_ = TORQUE;
    output_current_ = current;
}

void GM6020_Motor::SetTorque(float torque) {
    control_method_ = TORQUE;
    output_current_ = torque / torque_constant_;
}

float GM6020_Motor::FeedforwardIntensityCalc(float current_angle){
    float feedforward_current = current_angle*current_angle*current_angle*current_angle*(0.0000001075876)+ current_angle*current_angle*current_angle*(-0.00007459791)+
                                current_angle*current_angle*0.01886943+
                                current_angle*(-2.080042)+ 84.98472;
    return feedforward_current;
}





uint16_t GM6020_Motor::generateCurrentCmd(uint8_t tx_data[8], float cmd_current) {
    // 电流值映射到-16384~16384
    int16_t current_int = static_cast<int16_t>(cmd_current / max_current_ * 16384.0f);

    // 根据电机ID确定在CAN报文中的位置
    memset(tx_data, 0, 8);

    switch(motor_id_) {
        case 1:
            tx_data[0] = (current_int >> 8) & 0xFF;
            tx_data[1] = current_int & 0xFF;
            break;
        case 2:
            tx_data[2] = (current_int >> 8) & 0xFF;
            tx_data[3] = current_int & 0xFF;
            break;
        case 3:
            tx_data[4] = (current_int >> 8) & 0xFF;
            tx_data[5] = current_int & 0xFF;
            break;
        case 4:
            tx_data[6] = (current_int >> 8) & 0xFF;
            tx_data[7] = current_int & 0xFF;
            break;
        case 5:
            tx_data[0] = (current_int >> 8) & 0xFF;
            tx_data[1] = current_int & 0xFF;
            break;
        case 6:
            tx_data[2] = (current_int >> 8) & 0xFF;
            tx_data[3] = current_int & 0xFF;
            break;
        case 7:
            tx_data[4] = (current_int >> 8) & 0xFF;
            tx_data[5] = current_int & 0xFF;
            break;
    }

    // 返回正确的CAN标识符
    return getControlStdId(true);
}

uint16_t GM6020_Motor::generateVoltageCmd(uint8_t tx_data[8], int32_t cmd_voltage) {
    cmd_voltage = std::fmax(std::fmin(cmd_voltage, 25000), -25000);
    int16_t voltage_int = static_cast<int16_t>(cmd_voltage);

    memset(tx_data, 0, 8);

    switch(motor_id_) {
        case 1:
            tx_data[0] = (voltage_int >> 8) & 0xFF;
            tx_data[1] = voltage_int & 0xFF;
            break;
        case 2:
            tx_data[2] = (voltage_int >> 8) & 0xFF;
            tx_data[3] = voltage_int & 0xFF;
            break;
        case 3:
            tx_data[4] = (voltage_int >> 8) & 0xFF;
            tx_data[5] = voltage_int & 0xFF;
            break;
        case 4:
            tx_data[6] = (voltage_int >> 8) & 0xFF;
            tx_data[7] = voltage_int & 0xFF;
            break;
        case 5:
            tx_data[0] = (voltage_int >> 8) & 0xFF;
            tx_data[1] = voltage_int & 0xFF;
            break;
        case 6:
            tx_data[2] = (voltage_int >> 8) & 0xFF;
            tx_data[3] = voltage_int & 0xFF;
            break;
        case 7:
            tx_data[4] = (voltage_int >> 8) & 0xFF;
            tx_data[5] = voltage_int & 0xFF;
            break;
    }

    // 返回正确的CAN标识符
    return getControlStdId(false);
}

uint16_t GM6020_Motor::getControlStdId(bool is_current_control) {
    if (motor_id_ <= 4) {
        return is_current_control ? 0x1FE : 0x1FF;  // ID 1-4
    } else {
        return is_current_control ? 0x2FE : 0x2FF;  // ID 5-7
    }
}

uint16_t GM6020_Motor::getFeedbackStdId() {
    return 0x204 + motor_id_;  // 反馈标识符固定为 0x204 + ID
}