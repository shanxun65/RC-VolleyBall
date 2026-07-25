/**
 * @file tsk_config_and_callback.cpp
 * @author shanxun65 (2628232412@qq.com)
 * @brief Task scheduling, peripheral callbacks, and system init.
 * @version 1.0
 * @date 2026-07-25
 *
 * @copyright Copyright (c) 2026 shanxun65
 */

#include "tsk_config_and_callback.h"

#include "dvc_dwt.h"
#include "drv_bsp.h"
#include "drv_can.h"
#include "drv_tim.h"
#include "drv_uart.h"
#include "ita_robot.h"
#include "dvc_serialplot.h"
#include "MotorControl.h"
#include "usart.h"
#include <stdio.h>

Class_Chariot chariot;
//Class_Serialplot serialplot;
bool init_finished = false;
uint32_t uwtick = 0;
static uint8_t uart7_debug_divider = 0U;

static void UART7_Debug_Callback(uint8_t *buffer, uint16_t length)
{
    (void)buffer;
    (void)length;
}

static void UART7_Debug_Print(void)
{
//    char debug_buffer[160] = {0};
//    int length = snprintf(debug_buffer,
//                          sizeof(debug_buffer),
//                          "VX=%.3f VY=%.3f w=%.3f pitch=%u power=%u delay=%u\r\n",
//                          (double)chariot.Orin.Get_Target_Velocity_X(),
//                          (double)chariot.Orin.Get_Target_Velocity_Y(),
//                          (double)chariot.Orin.Get_Target_Omega(),
//                          (unsigned int)chariot.Orin.Get_Pitch_Target_Angle(),
//                          (unsigned int)chariot.Orin.Get_Hit_Power_Level(),
//                          (unsigned int)chariot.Orin.Get_Hit_Delay_ms());

//    if (length > 0)
//    {
//        HAL_UART_Transmit(&huart7, (uint8_t *)debug_buffer, (uint16_t)length, 20U);
//    }
}

void Device_FDCAN1_Callback(Struct_FDCAN_Rx_Buffer *fdcan_rx_message)
{
    switch (fdcan_rx_message->Header.Identifier)
    {
        case 0x201:
        {
            chariot.Chassis.Motor_Wheel[0].FDCAN_RxCpltCallback(fdcan_rx_message->Data);
            break;
        }
        case 0x202:
        {
            chariot.Chassis.Motor_Wheel[1].FDCAN_RxCpltCallback(fdcan_rx_message->Data);
            break;
        }
        case 0x203:
        {
            chariot.Chassis.Motor_Wheel[2].FDCAN_RxCpltCallback(fdcan_rx_message->Data);
            break;
        }
        case 0x204:
        {
            chariot.Chassis.Motor_Wheel[3].FDCAN_RxCpltCallback(fdcan_rx_message->Data);
            break;
        }
        default:
        {
            break;
        }
    }
}

void Device_FDCAN2_Callback(Struct_FDCAN_Rx_Buffer *fdcan_rx_message)
{
    switch (fdcan_rx_message->Header.Identifier)
    {
        case Class_Orin::CAN_ID_RX_IMMEDIATE_HIT:
        case Class_Orin::CAN_ID_RX_HIT:
        case Class_Orin::CAN_ID_RX_VELOCITY:
        {
            chariot.Orin.FDCAN_RxCpltCallback(fdcan_rx_message);
            break;
        }
        
        default:
        {
            break;
        }
    }
}

void Device_FDCAN3_Callback(Struct_FDCAN_Rx_Buffer *fdcan_rx_message)
{
//    switch (fdcan_rx_message->Header.Identifier)
//    {
//        case 0x142:
//        {
//            chariot.Pitch_Motor.FDCAN_RxCpltCallback(fdcan_rx_message->Data);
//            break;
//        }
//        default:
//        {
//            break;
//        }
//    }
}

void OPS9_UART1_Callback(uint8_t *buffer, uint16_t length)
{
    (void)buffer;
    (void)length;
}

void SBUS_UART5_Callback(uint8_t *buffer, uint16_t length)
{
    chariot.SBUS.SBUS_UART_RxCpltCallback(buffer, length);
    chariot.TIM_Control_Callback();
}

void Serialplot_UART7_Callback(uint8_t *buffer, uint16_t length)
{
    (void)buffer;
    (void)length;
}

void Free_UART8_Callback(uint8_t *buffer, uint16_t length)
{
    HAL_UART_Transmit_DMA(&huart7, buffer, length);
}

void Free_UART9_Callback(uint8_t *buffer, uint16_t length)
{
    (void)buffer;
    (void)length;
}

void Orin_UART10_Callback(uint8_t *buffer, uint16_t length)
{
    (void)buffer;
    (void)length;
}

void Task10ms_TIM4_Callback()
{
    if (chariot.SBUS.Get_Switch_C() == SBUS_Switch_Status_UP ||
        chariot.SBUS.Get_Switch_C() == SBUS_Switch_Status_MIDDLE)
    {
        chariot.TIM_Control_Callback();
    }

}

uint8_t mod100 = 0;
uint16_t mod101 = 0;

void Task1ms_TIM5_Callback()
{
    DWT_Update();
    uwtick++;

    mod100++;
    if (mod100 >= 100)
    {
        chariot.TIM_100ms_Alive_PeriodElapsedCallback();
        mod100 = 0;
    }

    mod101++;
    if (mod101 >= 101)
    {
        chariot.TIM_101ms_Alive_PeriodElapsedCallback();
        mod101 = 0;
    }

    chariot.TIM_Unline_Protect_PeriodElapsedCallback();
    chariot.TIM_2ms_Calculate_PeriodElapsedCallback();

    // 调试电机0的速度PID：CH1=目标速度, CH2=实际速度
//    float target_w0 = chariot.Chassis.Motor_Wheel[1].Get_Target_Omega();
//    float now_w0    = chariot.Chassis.Motor_Wheel[1].Get_Now_Omega();
//    serialplot.Set_Data(2, &target_w0, &now_w0);

    TIM_1ms_CAN_PeriodElapsedCallback();
    TIM_1ms_UART_PeriodElapsedCallback();

    chariot.TIM_1ms_Hit_PeriodElapsedCallback();
    MotorControl_Update_receieve();
	
    //MotorControl_Update();
}

void Task_Init()
{
    DWT_Init();

    BSP_Init(BSP_DC24_L_OFF | BSP_DC24_R_OFF | BSP_DC5_ON, 0.0, 0.0);

    FDCAN_Init(&hfdcan1, Device_FDCAN1_Callback);
    FDCAN_Init(&hfdcan2, Device_FDCAN2_Callback);
//    FDCAN_Init(&hfdcan3, Device_FDCAN3_Callback);

    Motor_Rx_Start();
    UART_Init(&huart5, SBUS_UART5_Callback, 64);
//    UART_Init(&huart7, UART7_Debug_Callback, 64);

    TIM_Init(&htim4, Task10ms_TIM4_Callback);
    TIM_Init(&htim5, Task1ms_TIM5_Callback);

    chariot.Init(0.033f);
   // MotorControl_Init();

    HAL_TIM_Base_Start_IT(&htim4);
    HAL_TIM_Base_Start_IT(&htim5);

    init_finished = true;

//    serialplot.Init(&huart7, 0, NULL, Serialplot_Data_Type_FLOAT, 0xAB);
    HAL_Delay(2000);
}

void Task_Loop()
{
}
