//
// Created by 43034 on 2025/11/24.
//



#ifndef IMU_H
#define IMU_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

class IMU_Class {
public:
    float acc_[3];
    float gyro_[3];
    void acc_calculate();
    void gyro_calculate();

private:
    uint8_t rx_data_acc_[6];
    uint8_t rx_data_gyro_[6];

};

#ifdef __cplusplus
}
#endif

#endif //GIMBAL_PROJECT_IMU_H