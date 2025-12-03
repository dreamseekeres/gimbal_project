//
// Created by 43034 on 2025/12/1.
//
#include "can.h"
#include "GM6020.h"
#include "remote_control.h"

extern GM6020_Motor motor4;
extern GM6020_Motor motor1;
extern RemoteControl rc;




int n=0;

 void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    if (hcan -> Instance == CAN1)
    {
        uint8_t rx_data_motor[8];
        CAN_RxHeaderTypeDef rx_header_motor;
        HAL_CAN_GetRxMessage(&hcan1, CAN_RX_FIFO0, &rx_header_motor, rx_data_motor);
        if (rx_header_motor.StdId == 0x204+4)
        {
            motor4.canRxMsgCallback(rx_data_motor);
        }
        if (rx_header_motor.StdId == 0x204+1)
        {
            motor1.canRxMsgCallback(rx_data_motor);
        }
        n++;

    }
}



//
// void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef* htim)
// {
//     if (htim->Instance == TIM7)
//     {
//         static bool rc_inited = false;
//         if (!rc_inited)
//         {
//             rc.init(); // ✅ 初始化
//             rc_inited = true;
//         }
//     }
// }



void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef* huart, uint16_t Size)
{
    if (huart->Instance == USART3)
    {
        rc.uartCallback(Size);
    }
}







