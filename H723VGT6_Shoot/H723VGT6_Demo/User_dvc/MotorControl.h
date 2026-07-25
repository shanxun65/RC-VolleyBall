/**
 * @file MotorControl.h
 * @author shanxun65 (2628232412@qq.com)
 * @date 2026-07-25
 * @copyright Copyright (c) 2026 shanxun65
 */

#ifndef __MOTOR_CONTROL_H
#define __MOTOR_CONTROL_H

#include "main.h"
#include "motor_control.h"

#define MOVE_TIME_MS  300     // 定义每个状态持续的时间，单位为毫秒
#define MOVE_TIME_MS_2  100 
#define MOVE_TIME_MS_3  300
#define MOVE_TIME_MS_4  300
#define SERVE_TURN_ANGLE_RAD 0.35f

extern MOTOR_recv data_1;
extern MOTOR_recv data_2;
extern MOTOR_recv data_3;
extern MOTOR_recv data_4;
extern MOTOR_recv data_5;
extern MOTOR_recv motor1_recv_data; // 对应回调函数里用的变量
extern uint8_t motor_power_level;

typedef enum
{
    MotorControl_Action_None = 0,
    MotorControl_Action_Serve_High,
    MotorControl_Action_Serve_Low,
    MotorControl_Action_Catch,
} Enum_MotorControl_Action;

typedef enum
{
    MotorControl_Serve_Gear_C1 = 0,
    MotorControl_Serve_Gear_C2,
    MotorControl_Serve_Gear_C3,
} Enum_MotorControl_Serve_Gear;

void MotorControl_Init(void);

void MotorControl_Update(void);
void MotorControl_Request_Action(Enum_MotorControl_Action action);
void MotorControl_Clear_Request(void);
void MotorControl_Reset_State(void);
void MotorControl_Set_Catch_Mode(uint8_t enabled);
void MotorControl_Set_Serve_Gear(Enum_MotorControl_Serve_Gear gear);
uint8_t MotorControl_Is_Action_Active(void);

#endif
