/**
 * @file ita_robot.h
 * @author shanxun65 (2628232412@qq.com)
 * @brief 人机交互控制逻辑
 * @version 1.1
 * @date 2026-07-25
 *
 * @copyright Copyright (c) 2026 shanxun65
 *
 */

#ifndef ITA_ROBOT_H
#define ITA_ROBOT_H

/* Includes -----------------------------------------------------------------*/
#include "crt_chassis.h"
#include "dvc_motor_dji.h"
#include "dvc_motor_rmd.h"
#include "dvc_nvidiaorin.h"
#include "dvc_sbus.h"

enum Enum_SBUS_Control_Type
{
    SBUS_Control_Type_REMOTE = 0,
    SBUS_Control_Type_NONE,
};

enum Enum_Active_Controller
{
    Controller_NONE = 0,
    Controller_SBUS,
    Controller_Orin,
};

class Class_Chariot
{
public:
    void Init(float _Dead_Zone);

    Class_SBUS SBUS;
    Class_Orin Orin;
    Class_Omni_Chassis Chassis;
    Class_Motor_RMD Pitch_Motor;

    float Get_Chassis_Target_Angle_Yaw();
    inline float Get_Pitch_Now_Angle();

    void TIM_101ms_Alive_PeriodElapsedCallback();
    void TIM_100ms_Alive_PeriodElapsedCallback();
    void TIM_100ms_Calculate_Callback();
    void TIM_10ms_Calculate_PeriodElapsedCallback();
    void TIM_2ms_Calculate_PeriodElapsedCallback();
    void TIM_1ms_Calculate_Callback();
    void TIM_1ms_Hit_PeriodElapsedCallback();

    void Judge_SBUS_Control_Type();
    void Judge_Active_Controller();
    void TIM_Control_Callback();
    void TIM_Unline_Protect_PeriodElapsedCallback();
    void Set_Pitch_Target_Angle(int32_t target_angle);

protected:
    Enum_SBUS_Control_Type SBUS_Control_Type = SBUS_Control_Type_NONE;
    Enum_Active_Controller Active_Controller = Controller_NONE;
    float Dead_Zone = 0.0f;

    void _Status_Control();
    void _Chassis_Control();
    void _Shot_Control();
    void _Dribble_Control();
};

inline float Class_Chariot::Get_Pitch_Now_Angle()
{
    return Pitch_Motor.Get_Now_Angle_Degree();
}

#endif
