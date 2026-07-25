#include "ita_robot.h"
/**
 * @file ita_robot.cpp
 * @author yssickjgd (1345578933@qq.com)
 * @brief 人机交互控制逻辑
 * @version 1.1
 * @date 2023-08-29
 * @date 2024-01-17
 *
 * @copyright USTC-RoboWalker (c) 2023-2024
 *
 */

/* Includes ------------------------------------------------------------------*/

#include "ita_robot.h"
#include "dvc_SBUS.h"
#include "drv_math.h"
#include "dvc_sbus.h"

/* Private macros ------------------------------------------------------------*/

/* Private types -------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/

/* Private function declarations ---------------------------------------------*/
static void Chassis_Stop(Class_Omni_Chassis &chassis)
{
    chassis.Set_Chassis_Control_Type(Chassis_Control_Type_DISABLE);
    chassis.Set_Target_Velocity_X(0.0f);
    chassis.Set_Target_Velocity_Y(0.0f);
    chassis.Set_Target_Omega(0.0f);
}

static bool SBUS_Has_Remote_Input(Class_SBUS &sbus)
{
    return (sbus.Get_Left_X() != 0.0f ||
            sbus.Get_Left_Y() != 0.0f ||
            sbus.Get_Right_X() != 0.0f ||
            sbus.Get_Right_Y() != 0.0f);
}

/* Function prototypes -------------------------------------------------------*/
void Class_Chariot::Init(float __Dead_Zone)
{
    SBUS.Init(&huart5);
    Chassis.Init();
    Dead_Zone = __Dead_Zone;
}

void Class_Chariot::TIM_1000ms_Alive_PeriodElapsedCallback()
{
    Orin.TIM_1000ms_Alive_PeriodElapsedCallback();
}

void Class_Chariot::TIM_100ms_Alive_PeriodElapsedCallback()
{
    SBUS.TIM1msMod100_Alive_PeriodElapsedCallback();
}

void Class_Chariot::TIM_Unline_Protect_PeriodElapsedCallback()
{
    if (SBUS.Get_SBUS_Status() == SBUS_Status_DISABLE)
    {
        Chassis.Set_Chassis_Control_Type(Chassis_Control_Type_DISABLE);
				Chassis.Set_Target_Velocity_X(0.0f);
        Chassis.Set_Target_Velocity_Y(0.0f);
        Chassis.Set_Target_Omega(0.0f);
        return;
    }

    if (SBUS.Get_Switch_C() == SBUS_Switch_Status_UP &&
        Orin.Get_Status() == Orin_Status_DISABLE &&
        SBUS_Has_Remote_Input(SBUS) == false)
    {
        Chassis.Set_Chassis_Control_Type(Chassis_Control_Type_DISABLE);
    }
}

/**
 * @brief 定时器计算函数
 *
 */
void Class_Chariot::TIM_2ms_Calculate_PeriodElapsedCallback()
{
    Chassis.TIM_Calculate_PeriodElapsedCallback(Sprint_Status_ENABLE);
}

void Class_Chariot::Judge_SBUS_Control_Type()
{
    if (SBUS_Has_Remote_Input(SBUS) == true)
    {
        SBUS_Control_Type = SBUS_Control_Type_REMOTE;
    }
    else
    {
        SBUS_Control_Type = SBUS_Control_Type_NONE;
    }
}

void Class_Chariot::Judge_Active_Controller()
{
    Judge_SBUS_Control_Type();

    if (SBUS_Control_Type != SBUS_Control_Type_NONE)
    {
        Active_Controller = Controller_SBUS;
    }
    else if (SBUS.Get_Switch_C() == SBUS_Switch_Status_UP &&
             Orin.Get_Status() == Orin_Status_ENABLE)
    {
        Active_Controller = Controller_Orin;
    }
    else
    {
        Active_Controller = Controller_NONE;
    }
}

void Class_Chariot::_Chassis_Control()
{
    Judge_Active_Controller();

    float chassis_velocity_x = 0.0f;
    float chassis_velocity_y = 0.0f;
    static float chassis_omega = 0.0f;
    static float chassis_angle = 0.0f;

    if (Active_Controller == Controller_Orin)
    {
        Chassis.Set_Chassis_Control_Type(Chassis_Control_Type_FLLOW);
        Chassis.Set_Target_Velocity_X(Orin.Get_Target_Velocity_X());
        Chassis.Set_Target_Velocity_Y(Orin.Get_Target_Velocity_Y());
        Chassis.Set_Target_Omega(Orin.Get_Target_Omega());
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_0, GPIO_PIN_RESET);
        return;
    }

	/************************************遥控器控制逻辑*********************************************/

    if (Active_Controller == Controller_SBUS && SBUS_Control_Type == SBUS_Control_Type_REMOTE)
    {
        float SBUS_l_x, SBUS_l_y, SBUS_yaw, SBUS_r_x, SBUS_r_y;
        SBUS_l_x = (Math_Abs(SBUS.Get_Left_X()) > Dead_Zone) ? SBUS.Get_Left_X() : 0.0f;
        SBUS_l_y = (Math_Abs(SBUS.Get_Left_Y()) > Dead_Zone) ? SBUS.Get_Left_Y() : 0.0f;
        SBUS_r_x = (Math_Abs(SBUS.Get_Right_X()) > Dead_Zone) ? SBUS.Get_Right_X() : 0.0f;
        SBUS_r_y = (Math_Abs(SBUS.Get_Right_Y()) > Dead_Zone) ? SBUS.Get_Right_Y() : 0.0f;

        SBUS_yaw = (Math_Abs(SBUS.Get_Yaw()) > Dead_Zone) ? SBUS.Get_Yaw() : 0.0f;
        chassis_velocity_x = SBUS_l_y * sqrt(1.0f - SBUS_l_x * SBUS_l_x / 2.0f) * Chassis.Get_Velocity_X_Max();
        chassis_velocity_y = -SBUS_l_x * sqrt(1.0f - SBUS_l_y * SBUS_l_y / 2.0f) * Chassis.Get_Velocity_Y_Max();
        chassis_omega = SBUS_yaw * Chassis.Get_Omega_Max();
        chassis_angle += chassis_omega;

        if (SBUS.Get_Switch_C() == SBUS_Switch_Status_UP)
        {
            Chassis.Set_Chassis_Control_Type(Chassis_Control_Type_FLLOW);
            Chassis.Set_Target_Velocity_X(chassis_velocity_x);
            Chassis.Set_Target_Velocity_Y(chassis_velocity_y);
            Chassis.Set_Target_Omega(chassis_omega);
        }
        else if (SBUS.Get_Switch_C() == SBUS_Switch_Status_DOWN)
        {

        }
        else if (SBUS.Get_Switch_C() == SBUS_Switch_Status_MIDDLE)
        {
            Chassis.Set_Chassis_Control_Type(Chassis_Control_Type_FLLOW);
            Chassis.Set_Target_Velocity_X(chassis_velocity_x);
            Chassis.Set_Target_Velocity_Y(chassis_velocity_y);
            Chassis.Set_Target_Omega(chassis_omega);
						if (SBUS_r_y > 0.5f)
						{
								airpump.AIRPUMP_Open();
						}
						else
						{
								airpump.AIRPUMP_Close();
						}
        }
    }
    else if (SBUS.Get_Switch_C() == SBUS_Switch_Status_UP &&
             Orin.Get_Status() == Orin_Status_DISABLE)
    {
        Chassis.Set_Chassis_Control_Type(Chassis_Control_Type_DISABLE);
    }
}

void Class_Chariot::TIM_Control_Callback()
{
    _Chassis_Control();
}
