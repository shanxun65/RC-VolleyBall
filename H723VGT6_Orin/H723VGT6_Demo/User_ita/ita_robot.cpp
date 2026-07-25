/**
 * @file ita_robot.cpp
 * @author shanxun65 (2628232412@qq.com)
 * @brief Human-machine control logic
 * @version 1.1
 * @date 2026-07-25
 *
 * @copyright Copyright (c) 2026 shanxun65
 *
 */

#include "ita_robot.h"

#include "MotorControl.h"
#include "dvc_sbus.h"
#include "drv_math.h"
#include "drv_uart.h"

float current_angle = 0;
//static constexpr int32_t kPitchPresetLow = -2697;
//static constexpr int32_t kPitchPresetMid = 14260;
//static constexpr int32_t kPitchPresetHigh = 34204;
static constexpr uint16_t kMiddlePhotoHitDelayMs = 0U;
static constexpr uint16_t kHitPulseWidthMs = 5U;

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

static int32_t SBUS_VRA_To_Pitch_Angle(float vra)
{
    Math_Constrain(&vra, -1.0f, 1.0f);
    return static_cast<int32_t>((vra + 1.0f) * 50.0f);
}

//static int32_t SBUS_VRA_To_Target_Angle(float vra)
//{
//    const int32_t pitch_level = SBUS_VRA_To_Pitch_Angle(vra);

//    if (pitch_level <= 30)
//    {
//        return kPitchPresetLow;
//    }

//    if (pitch_level <= 70)
//    {
//        return kPitchPresetMid;
//    }

//    return kPitchPresetHigh;
//}

//static int32_t Pitch_Level_To_Target_Angle(int16_t pitch_level)
//{
//    switch (pitch_level)
//    {
//        case 1:
//        {
//            return kPitchPresetHigh;
//        }
//        case 2:
//        {
//            return kPitchPresetMid;
//        }
//        case 3:
//        default:
//        {
//            return kPitchPresetLow;
//        }
//    }
//}

static bool Photo_Hit_Triggered()
{
    return (HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_15) == GPIO_PIN_SET ||
            HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_3) == GPIO_PIN_SET ||
            HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_4) == GPIO_PIN_SET ||
            HAL_GPIO_ReadPin(GPIOD, GPIO_PIN_7) == GPIO_PIN_SET ||
            HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_10) == GPIO_PIN_SET ||
            HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_11) == GPIO_PIN_SET ||
            HAL_GPIO_ReadPin(GPIOD, GPIO_PIN_10) == GPIO_PIN_SET);
}

void Class_Chariot::Init(float __Dead_Zone)
{
    SBUS.Init(&huart5);
    Orin.Init(&hfdcan2);
//    Pitch_Motor.Init(&hfdcan3, Motor_RMD_ID_0x142, Motor_RMD_Control_Method_ANGLE, 0);

    Chassis.Init();

    Dead_Zone = __Dead_Zone;
}

float Class_Chariot::Get_Chassis_Target_Angle_Yaw()
{
    return Chassis.Get_Target_Omega();
}

void Class_Chariot::Set_Pitch_Target_Angle(int32_t target_angle)
{
//    Pitch_Motor.Set_Target_angle(target_angle);
}

void Class_Chariot::TIM_101ms_Alive_PeriodElapsedCallback()
{
    Orin.TIM_101ms_Alive_PeriodElapsedCallback();
}

void Class_Chariot::TIM_100ms_Alive_PeriodElapsedCallback()
{
    SBUS.TIM1msMod100_Alive_PeriodElapsedCallback();
//    Pitch_Motor.TIM_100ms_Alive_PeriodElapsedCallback();
//    Pitch_Motor.Get_Now_Angle();
}

void Class_Chariot::TIM_Unline_Protect_PeriodElapsedCallback()
{
    if (SBUS.Get_SBUS_Status() == SBUS_Status_DISABLE)
    {
        Chassis_Stop(Chassis);
        Orin.Clear_Immediate_Hit_State();
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_2, GPIO_PIN_RESET);
        return;
    }

    if (SBUS.Get_Switch_C() == SBUS_Switch_Status_UP &&
        Orin.Get_Status() == Orin_Status_DISABLE)
    {
        Chassis_Stop(Chassis);
        Orin.Clear_Immediate_Hit_State();
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_2, GPIO_PIN_RESET);
        return;
    }
}

void Class_Chariot::TIM_2ms_Calculate_PeriodElapsedCallback()
{
//    current_angle = Get_Pitch_Now_Angle();

    Chassis.TIM_Calculate_PeriodElapsedCallback(Sprint_Status_ENABLE);
//    Pitch_Motor.TIM_2ms_Enable_PeriodElapsedCallback();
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
    static bool odom_reset_switch_latched = false;

    const bool odom_reset_pressed = (SBUS.Get_Switch_B() == SBUS_Switch_Status_DOWN);
    if (odom_reset_pressed == true && odom_reset_switch_latched == false)
    {
        Orin.Send_Odom_Reset();
        odom_reset_switch_latched = true;
    }
    else if (odom_reset_pressed == false)
    {
        odom_reset_switch_latched = false;
    }

    if (Orin.Get_Status() == Orin_Status_ENABLE && SBUS.Get_Switch_C() == SBUS_Switch_Status_UP)
    {
        const float target_vx = (-1) * Orin.Get_Target_Velocity_X();
        const float target_vy = Orin.Get_Target_Velocity_Y();
        const float target_w = (-1) * Orin.Get_Target_Omega();

//        Set_Pitch_Target_Angle(Pitch_Level_To_Target_Angle(Orin.Get_Pitch_Target_Angle()));
        motor_power_level = Orin.Get_Hit_Power_Level();

        Chassis.Set_Chassis_Control_Type(Chassis_Control_Type_FLLOW);
        Chassis.Set_Target_Velocity_X(target_vx);
        Chassis.Set_Target_Velocity_Y(target_vy);
        Chassis.Set_Target_Omega(target_w);
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_0, GPIO_PIN_RESET);
        return;
    }

    if (SBUS.Get_Switch_C() == SBUS_Switch_Status_MIDDLE)
    {
        const float sbus_l_x = (Math_Abs(SBUS.Get_Left_X()) > Dead_Zone) ? SBUS.Get_Left_X() : 0.0f;
        const float sbus_l_y = (Math_Abs(SBUS.Get_Left_Y()) > Dead_Zone) ? SBUS.Get_Left_Y() : 0.0f;
        const float sbus_yaw = (Math_Abs(SBUS.Get_Right_X()) > Dead_Zone) ? SBUS.Get_Right_X() : 0.0f;
        const float sbus_vra = SBUS.Get_VRA();

        chassis_velocity_x = sbus_l_y * sqrt(1.0f - sbus_l_x * sbus_l_x / 2.0f) * Chassis.Get_Velocity_X_Max();
        chassis_velocity_y = -sbus_l_x * sqrt(1.0f - sbus_l_y * sbus_l_y / 2.0f) * Chassis.Get_Velocity_Y_Max();
        chassis_omega = sbus_yaw * Chassis.Get_Omega_Max();

//        Set_Pitch_Target_Angle(SBUS_VRA_To_Target_Angle(sbus_vra));

        Chassis.Set_Chassis_Control_Type(Chassis_Control_Type_FLLOW);
        Chassis.Set_Target_Velocity_X(chassis_velocity_x);
        Chassis.Set_Target_Velocity_Y(chassis_velocity_y);
        Chassis.Set_Target_Omega(chassis_omega);
        return;
    }

    if (Active_Controller == Controller_SBUS && SBUS_Control_Type == SBUS_Control_Type_REMOTE)
    {
        const float sbus_l_x = (Math_Abs(SBUS.Get_Left_X()) > Dead_Zone) ? SBUS.Get_Left_X() : 0.0f;
        const float sbus_l_y = (Math_Abs(SBUS.Get_Left_Y()) > Dead_Zone) ? SBUS.Get_Left_Y() : 0.0f;
        const float sbus_yaw = (Math_Abs(SBUS.Get_Right_X()) > Dead_Zone) ? SBUS.Get_Right_X() : 0.0f;
        const float sbus_vra = SBUS.Get_VRA();

        chassis_velocity_x = sbus_l_y * sqrt(1.0f - sbus_l_x * sbus_l_x / 2.0f) * Chassis.Get_Velocity_X_Max();
        chassis_velocity_y = -sbus_l_x * sqrt(1.0f - sbus_l_y * sbus_l_y / 2.0f) * Chassis.Get_Velocity_Y_Max();
        chassis_omega = sbus_yaw * Chassis.Get_Omega_Max();
        chassis_angle += chassis_omega;

//        Set_Pitch_Target_Angle(SBUS_VRA_To_Target_Angle(sbus_vra));

        if (SBUS.Get_Switch_C() == SBUS_Switch_Status_UP)
        {
            Chassis.Set_Chassis_Control_Type(Chassis_Control_Type_FLLOW);
            Chassis.Set_Target_Velocity_X(chassis_velocity_x);
            Chassis.Set_Target_Velocity_Y(chassis_velocity_y);
            Chassis.Set_Target_Omega(chassis_omega);
        }
        return;
    }

    Chassis_Stop(Chassis);
}

void Class_Chariot::TIM_Control_Callback()
{
    _Chassis_Control();
}

void Class_Chariot::TIM_1ms_Hit_PeriodElapsedCallback()
{
    static uint16_t hit_delay_remaining_ms = 0U;
    static uint16_t hit_pulse_remaining_ms = 0U;
    static bool hit_notify_pending = false;
    static bool last_photo_hit_triggered = false;
    static bool last_manual_hit_pressed = false;

    const float sbus_r_y = (Math_Abs(SBUS.Get_Right_Y()) > Dead_Zone) ? SBUS.Get_Right_Y() : 0.0f;
    const bool raw_manual_hit_pressed =
        (SBUS.Get_Switch_D() == SBUS_Switch_Status_DOWN && sbus_r_y > 0.8f);
    const bool raw_photo_hit_triggered = Photo_Hit_Triggered();
    const bool orin_mode =
        (Orin.Get_Status() == Orin_Status_ENABLE && SBUS.Get_Switch_C() == SBUS_Switch_Status_UP);
    const bool middle_mode = (SBUS.Get_Switch_C() == SBUS_Switch_Status_MIDDLE);
    const bool sbus_manual_mode =
        (SBUS.Get_Switch_C() == SBUS_Switch_Status_UP && SBUS_Has_Remote_Input(SBUS) == true);
    const bool hit_mode_active =
        (SBUS.Get_SBUS_Status() != SBUS_Status_DISABLE &&
         (orin_mode == true || middle_mode == true || sbus_manual_mode == true));
    const bool manual_hit_pressed =
        (raw_manual_hit_pressed == true &&
         (orin_mode == true || middle_mode == true || sbus_manual_mode == true));
    const bool photo_hit_triggered =
        (raw_photo_hit_triggered == true && (orin_mode == true || middle_mode == true));
    const bool manual_hit_rising =
        (manual_hit_pressed == true && last_manual_hit_pressed == false);
    const bool photo_hit_rising =
        (photo_hit_triggered == true && last_photo_hit_triggered == false);

    auto reset_hit_state = [&]()
    {
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_2, GPIO_PIN_RESET);
        hit_delay_remaining_ms = 0U;
        hit_pulse_remaining_ms = 0U;
        hit_notify_pending = false;
    };

    auto start_hit_pulse = [&](bool send_notify)
    {
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_2, GPIO_PIN_SET);
        hit_pulse_remaining_ms = kHitPulseWidthMs;
        if (send_notify == true)
        {
            Orin.Send_Hit_Notify();
        }
    };

    if (hit_mode_active == false)
    {
        reset_hit_state();
        last_manual_hit_pressed = raw_manual_hit_pressed;
        last_photo_hit_triggered = raw_photo_hit_triggered;
        Orin.Clear_Immediate_Hit_State();
        return;
    }

    if (hit_pulse_remaining_ms > 0U)
    {
        hit_pulse_remaining_ms--;
        if (hit_pulse_remaining_ms == 0U)
        {
            HAL_GPIO_WritePin(GPIOA, GPIO_PIN_2, GPIO_PIN_RESET);
        }
        last_manual_hit_pressed = manual_hit_pressed;
        last_photo_hit_triggered = photo_hit_triggered;
        return;
    }

    if (hit_delay_remaining_ms > 0U)
    {
        hit_delay_remaining_ms--;
        if (hit_delay_remaining_ms == 0U)
        {
            start_hit_pulse(hit_notify_pending);
            hit_notify_pending = false;
        }
        last_manual_hit_pressed = manual_hit_pressed;
        last_photo_hit_triggered = photo_hit_triggered;
        return;
    }

    if (orin_mode == true && Orin.Get_Immediate_Hit_Pending() != 0U)
    {
        Orin.Mark_Immediate_Hit_Consumed();
        start_hit_pulse(true);
        last_manual_hit_pressed = manual_hit_pressed;
        last_photo_hit_triggered = photo_hit_triggered;
        return;
    }

    if (manual_hit_rising == true)
    {
        start_hit_pulse(false);
        last_manual_hit_pressed = manual_hit_pressed;
        last_photo_hit_triggered = photo_hit_triggered;
        return;
    }

    if (photo_hit_rising == true)
    {
        const uint16_t hit_delay_ms =
            (orin_mode == true) ? Orin.Get_Hit_Delay_ms() : kMiddlePhotoHitDelayMs;
        hit_notify_pending = orin_mode;
        if (hit_delay_ms == 0U)
        {
            start_hit_pulse(hit_notify_pending);
            hit_notify_pending = false;
        }
        else
        {
            hit_delay_remaining_ms = hit_delay_ms;
        }
    }

    last_manual_hit_pressed = manual_hit_pressed;
    last_photo_hit_triggered = photo_hit_triggered;
}
