/**
 * @file tsk_config_and_callback.cpp
 * @author yssickjgd (1345578933@qq.com)
 * @author shanxun65 (2628232412@qq.com)
 * @brief Application task scheduling and hardware callbacks
 * @version 0.1
 * @date 2023-08-29 0.1 23赛季定稿
 * @date 2023-01-17 1.1 调试到机器人层
 *
 * @date 2026-07-25 Project maintenance and cleanup
 * @copyright USTC-RoboWalker (c) 2023-2024
 * @copyright Copyright (c) 2026 shanxun65
 *
 */

/* Includes ------------------------------------------------------------------*/

#include "tsk_config_and_callback.h"
#include "dvc_dwt.h"
#include "drv_can.h"
#include "drv_tim.h"
#include "drv_bsp.h"
#include "ita_robot.h"
#include "dvc_serialplot.h"
#include "MotorControl.h"


/* Private variables ---------------------------------------------------------*/
Class_Chariot chariot;
Class_Serialplot serialplot;

float Now_Omega[4];
float Target_Omega[4];
volatile uint32_t SBUS_Debug_Callback_Count = 0;
volatile uint32_t SBUS_Debug_Update_Count = 0;
volatile uint16_t SBUS_Debug_Last_Length = 0;
volatile uint8_t SBUS_Debug_Last_Header = 0;
volatile int32_t SBUS_Debug_Status = 0;
volatile int32_t SBUS_Debug_Update_Status = 0;
volatile int32_t SBUS_Debug_Switch_A = 0;
volatile int32_t SBUS_Debug_Switch_B = 0;
volatile int32_t SBUS_Debug_Switch_C = 0;
volatile float SBUS_Debug_Left_X = 0.0f;
volatile float SBUS_Debug_Left_Y = 0.0f;
volatile float SBUS_Debug_Right_X = 0.0f;
volatile float SBUS_Debug_Right_Y = 0.0f;
static char Variable_Assignment_List[][SERIALPLOT_RX_VARIABLE_ASSIGNMENT_MAX_LENGTH] = {
    "p1",
    "i1",
    "p2",
    "i2",
    "p3",
    "i3",
    "p4",
    "i4",
};
// 全局初始化完成标志位
bool init_finished = false;
uint32_t flag = 0;

/* Private function declarations ---------------------------------------------*/

/* Function prototypes -------------------------------------------------------*/

/**
 * @brief FDCAN1回调函数
 *
 * @param FDCAN_RxMessage FDCAN1收到的消息
 */
void Device_FDCAN1_Callback(Struct_FDCAN_Rx_Buffer *FDCAN_RxMessage)
{

    switch (FDCAN_RxMessage->Header.Identifier)
    {
        case 0x201:
        {
          chariot.Chassis.Motor_Wheel[0].FDCAN_RxCpltCallback(FDCAN_RxMessage->Data);
          break;
        }
        case 0x202:
        {
          chariot.Chassis.Motor_Wheel[1].FDCAN_RxCpltCallback(FDCAN_RxMessage->Data);
          break;
        }
        case 0x203:
        {
          chariot.Chassis.Motor_Wheel[2].FDCAN_RxCpltCallback(FDCAN_RxMessage->Data);
          break;
        }
        case 0x204:
        {
          chariot.Chassis.Motor_Wheel[3].FDCAN_RxCpltCallback(FDCAN_RxMessage->Data);
          break;
        }
        default:

        break;
    }
}

/**
 * @brief FDCAN2回调函数
 *
 * @param FDCAN_RxMessage FDCAN2收到的消息  
 */
void Device_FDCAN2_Callback(Struct_FDCAN_Rx_Buffer *FDCAN_RxMessage)
{
    // Reserved for future FDCAN2 devices.
    switch (FDCAN_RxMessage->Header.Identifier)
    {
				
    }
}

/**
 * @brief FDCAN3回调函数,此函数为本杰明电调通信用，FDCAN配置为扩展ID
 *
 * @param FDCAN_RxMessage FDCAN3收到的消息
 */
void Device_FDCAN3_Callback(Struct_FDCAN_Rx_Buffer *FDCAN_RxMessage)
{
    // Reserved for future FDCAN3 devices.
    switch (FDCAN_RxMessage->Header.Identifier)
    {
      
    }
}

/**
 * @brief UART1		OPS9
 *
 * @param Buffer UART1收到的消息
 * @param Length 长度
 */
void OPS9_UART1_Callback(uint8_t *Buffer, uint16_t Length)
{
    (void)Buffer;
    (void)Length;
    // Reserved for OPS9 integration.
}


/**
 * @brief UART5遥控器回调函数
 *
 * @param Buffer UART5收到的消息
 * @param Length 长度
 */
void SBUS_UART5_Callback(uint8_t *Buffer, uint16_t Length)
{
	SBUS_Debug_Callback_Count++;
	SBUS_Debug_Last_Length = Length;
	SBUS_Debug_Last_Header = (Length > 0U) ? Buffer[0] : 0U;
	chariot.SBUS.SBUS_UART_RxCpltCallback(Buffer, Length);
	SBUS_Debug_Status = (int32_t)chariot.SBUS.Get_SBUS_Status();
	SBUS_Debug_Update_Status = (int32_t)chariot.SBUS.Get_SBUS_Update_Status();
	SBUS_Debug_Switch_A = (int32_t)chariot.SBUS.Get_Switch_A();
	SBUS_Debug_Switch_B = (int32_t)chariot.SBUS.Get_Switch_B();
	SBUS_Debug_Switch_C = (int32_t)chariot.SBUS.Get_Switch_C();
	SBUS_Debug_Left_X = chariot.SBUS.Get_Left_X();
	SBUS_Debug_Left_Y = chariot.SBUS.Get_Left_Y();
	SBUS_Debug_Right_X = chariot.SBUS.Get_Right_X();
	SBUS_Debug_Right_Y = chariot.SBUS.Get_Right_Y();
	if (chariot.SBUS.Get_SBUS_Update_Status() == SBUS_Status_Update)
	{
		SBUS_Debug_Update_Count++;
	}
	//底盘 云台 发射机构 的控制策略
	chariot.TIM_Control_Callback();
}

/**
 * @brief UART7串口绘图回调函数
 *
 * @param Buffer UART7收到的消息
 * @param Length 长度
 */
void Serialplot_UART7_Callback(uint8_t *Buffer, uint16_t Length)
{
	serialplot.UART_RxCpltCallback(Buffer);
  switch (serialplot.Get_Variable_Index())
    {
      // 电机调PID
      case(0):
      {
        chariot.Chassis.Motor_Wheel[0].PID_Omega.Set_K_P(serialplot.Get_Variable_Value());
      }
      break;
      case(1):
      {
        chariot.Chassis.Motor_Wheel[0].PID_Omega.Set_K_I(serialplot.Get_Variable_Value());
      }
      break;
      case(2):
      {
        chariot.Chassis.Motor_Wheel[1].PID_Omega.Set_K_P(serialplot.Get_Variable_Value());
      }
      break;
      case(3):
      {
        chariot.Chassis.Motor_Wheel[1].PID_Omega.Set_K_I(serialplot.Get_Variable_Value());
      }
      break;
      case(4):
      {
        chariot.Chassis.Motor_Wheel[2].PID_Omega.Set_K_P(serialplot.Get_Variable_Value());
      }
      break;
      case(5):
      {
        chariot.Chassis.Motor_Wheel[2].PID_Omega.Set_K_I(serialplot.Get_Variable_Value());
      }
      break;
      case(6):
      {
        chariot.Chassis.Motor_Wheel[3].PID_Omega.Set_K_P(serialplot.Get_Variable_Value());
      }
      break;
      case(7):
      {
        chariot.Chassis.Motor_Wheel[3].PID_Omega.Set_K_I(serialplot.Get_Variable_Value());
      }
      break;
    }
}

/**
 * @brief UART8		待用回调函数
 *
 * @param Buffer UART8收到的消息
 * @param Length 长度
 */
void Free_UART8_Callback(uint8_t *Buffer, uint16_t Length)
{
    (void)Buffer;
    (void)Length;
    // Reserved for a future UART8 device.
}

/**
 * @brief UART9		待用回调函数
 *
 * @param Buffer UART9收到的消息
 * @param Length 长度
 */
void Free_UART9_Callback(uint8_t *Buffer, uint16_t Length)
{
	(void)Buffer;
	(void)Length;
	// Reserved for a future UART9 device.
}

/**
 * @brief UART10	Orin通信
 *
 * @param Buffer UART10收到的消息
 * @param Length 长度
 */
void Orin_UART10_Callback(uint8_t *Buffer, uint16_t Length)    //测试串口有没有接收到数据，断点设这里面
{
	(void)Buffer;
	(void)Length;
	// Reserved for NVIDIA Orin communication.
}

/**
 * @brief Reserved TIM4 task callback
 *
 */
void Task10ms_TIM4_Callback()
{
	// Reserved periodic task. Start TIM4 when this callback is implemented.
}

/**
 * @brief TIM5任务回调函数
 *
 */
uint8_t mod100 = 0;
void Task1ms_TIM5_Callback()
{
		DWT_Update();
    flag++;

    //10ms检测存活状态
    mod100++;
    if(mod100 >= 100)
    {
        chariot.TIM_100ms_Alive_PeriodElapsedCallback();
        mod100 = 0;
        
    }
		chariot.TIM_Offline_Protect_PeriodElapsedCallback();
    chariot.TIM_1ms_Calculate_PeriodElapsedCallback();
		TIM_1ms_CAN_PeriodElapsedCallback();

    Now_Omega[0] = chariot.Chassis.Motor_Wheel[0].Get_Now_Omega();
    Now_Omega[1] = chariot.Chassis.Motor_Wheel[1].Get_Now_Omega();
    Now_Omega[2] = chariot.Chassis.Motor_Wheel[2].Get_Now_Omega();
    Now_Omega[3] = chariot.Chassis.Motor_Wheel[3].Get_Now_Omega();
		
		Target_Omega[0] = chariot.Chassis.Motor_Wheel[0].Get_Target_Omega();
		Target_Omega[1] = chariot.Chassis.Motor_Wheel[1].Get_Target_Omega();
		Target_Omega[2] = chariot.Chassis.Motor_Wheel[2].Get_Target_Omega();
		Target_Omega[3] = chariot.Chassis.Motor_Wheel[3].Get_Target_Omega();

    serialplot.Set_Data(8, &Now_Omega[0], &Now_Omega[1], &Now_Omega[2], &Now_Omega[3], &Target_Omega[0], &Target_Omega[1], &Target_Omega[2], &Target_Omega[3]);

    serialplot.TIM_Write_PeriodElapsedCallback();
    
    TIM_1ms_UART_PeriodElapsedCallback();
		
		MotorControl_Update();
		
}
/**
 * @brief 初始化任务
 *
 */
void Task_Init()
{
    // 驱动层初始化
    DWT_Init();
    // 点俩灯, 开24V
		BSP_Init(BSP_DC24_L_OFF|BSP_DC24_R_OFF|BSP_DC5_ON, 0.0, 0.0);
    // CAN总线初始化    
		FDCAN_Init(&hfdcan1, Device_FDCAN1_Callback);
		FDCAN_Init(&hfdcan2, Device_FDCAN2_Callback);
	
    // UART初始化
		//UART_Init(&huart2, Motor_Rx_Callback, sizeof(motor1_recv_data.motor_recv_data));

		UART_Init(&huart5, SBUS_UART5_Callback, 25);
		// 定时器初始化
    // TIM4 is reserved and intentionally not started while its callback is empty.
    TIM_Init(&htim5, Task1ms_TIM5_Callback);
		chariot.Init(0.04848467);

    UART_Init(&huart7, Serialplot_UART7_Callback, SERIALPLOT_RX_VARIABLE_ASSIGNMENT_MAX_LENGTH);
		
    serialplot.Init(&huart7, 8, (char **)Variable_Assignment_List);

		MotorControl_Init();
    // 设备层初始化
    
    // 战车层初始化

    // 交互层初始化

    // 机器人战车初始化

    // 使能调度时钟
    HAL_TIM_Base_Start_IT(&htim5);
    // 标记初始化完成
    init_finished = true;

		HAL_Delay(2000);
}

/**
 * @brief 前台循环任务
 *
 */
void Task_Loop()
{

}

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
