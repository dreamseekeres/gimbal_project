//
// Created by 43034 on 2025/11/24.
//

#ifndef GIMBAL_PROJECT_USER_TASKS_H
#define GIMBAL_PROJECT_USER_TASKS_H
#include "cmsis_os2.h"
#ifdef __cplusplus
 extern "C" {
#endif


  // 声明任务句柄（供外部使用）
  extern osThreadId_t controlTaskHandle;
  extern osThreadId_t imuTaskHandle;
  extern osThreadId_t motorTaskHandle;
  extern osThreadId_t canTaskHandle;

  // 声明任务函数（必须在 .cpp 中实现）
  void control_task(void *arg);
  void imu_task(void *arg);
  void motor_task(void *arg);
  void can_task(void *arg);

  // 声明初始化函数
  void user_tasks_init(void);












#ifdef __cplusplus
 }
#endif




#endif //GIMBAL_PROJECT_USER_TASKS_H