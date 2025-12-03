//
// Created by 43034 on 2025/11/24.
//
#include "imu.h"
#include "bmi088.h"


#define g 9.81f

void IMU_Class::acc_calculate()
{
    uint8_t rx_acc_range_raw;
    bmi088_accel_read_reg(0x41, &rx_acc_range_raw, 1);
    float rx_acc_range = (float)(rx_acc_range_raw + 1) * 3.f * g;

    bmi088_accel_read_reg(0x12, rx_data_acc_, 6);

    acc_[0] = (float)(int16_t)(rx_data_acc_[0] | rx_data_acc_[1] << 8) / 32768.0f * rx_acc_range;
    acc_[1] = (float)(int16_t)(rx_data_acc_[2] | rx_data_acc_[3] << 8) / 32768.0f * rx_acc_range;
    acc_[2] = (float)(int16_t)(rx_data_acc_[4] | rx_data_acc_[5] << 8) / 32768.0f * rx_acc_range;
}

void IMU_Class::gyro_calculate()
{
    uint8_t rx_gyro_range_raw;
    bmi088_gyro_read_reg(0x0F, &rx_gyro_range_raw, 1);
    float rx_gyro_range = 2000.f / (float)(rx_gyro_range_raw + 1);

    bmi088_gyro_read_reg(0x02, rx_data_gyro_, 6);

    gyro_[0] = static_cast<float>(rx_data_gyro_[0] | (uint16_t)rx_data_gyro_[1] << 8) / 32768.0f * rx_gyro_range;
    gyro_[1] = static_cast<float>((int16_t)(rx_data_gyro_[2] | (uint16_t)rx_data_gyro_[3] << 8)) / 32768.0f * rx_gyro_range;
    gyro_[2] = static_cast<float>((int16_t)(rx_data_gyro_[4] | (uint16_t)rx_data_gyro_[5] << 8)) / 32768.0f * rx_gyro_range;
}

