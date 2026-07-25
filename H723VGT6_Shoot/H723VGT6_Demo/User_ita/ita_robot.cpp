/**
 * @file ita_robot.cpp
 * @author yssickjgd (1345578933@qq.com)
 * @author shanxun65 (2628232412@qq.com)
 * @brief Human-machine interaction control logic
 * @version 1.1
 * @date 2023-08-29 0.1 23 season release
 * @date 2024-01-17 1.1 Renamed to ita_robot and extended
 *
 * @date 2026-07-25 Project maintenance and cleanup
 * @copyright USTC-RoboWalker (c) 2023-2024
 * @copyright Copyright (c) 2026 shanxun65
 *
 */

/* Includes ------------------------------------------------------------------*/

#include "ita_robot.h"
#include "drv_math.h"
#include "MotorControl.h"

/* Private macros ------------------------------------------------------------*/
#define SERVE_TURN_CONTROL_DT 0.001f

/* Private types -------------------------------------------------------------*/
enum Enum_Serve_Turn_Mode_Local
{
    Serve_Turn_Mode_Local_NONE = 0,
    Serve_Turn_Mode_Local_LEFT,
    Serve_Turn_Mode_Local_RIGHT,
};

enum Enum_Serve_Turn_State_Local
{
    Serve_Turn_State_Local_IDLE = 0,
    Serve_Turn_State_Local_TURN_OUT,
    Serve_Turn_State_Local_WAIT_SHOT_DONE,
    Serve_Turn_State_Local_TURN_BACK,
};

/* Private variables ---------------------------------------------------------*/
static Enum_Serve_Turn_Mode_Local serve_turn_mode = Serve_Turn_Mode_Local_NONE;
static Enum_Serve_Turn_State_Local serve_turn_state = Serve_Turn_State_Local_IDLE;
static Enum_MotorControl_Action pending_serve_action = MotorControl_Action_None;
static float serve_turn_angle_remain = 0.0f;
static bool serve_turn_shot_started = false;

/* Private function declarations ---------------------------------------------*/
static Enum_Serve_Turn_Mode_Local Get_Serve_Turn_Mode(Class_SBUS *sbus);
static float Get_Serve_Turn_Omega_Command(Class_Omni_Chassis *chassis);
static void Update_Serve_Turn_State(Class_Omni_Chassis *chassis);
static Enum_MotorControl_Serve_Gear Get_Serve_Gear_From_Switch(Enum_SBUS_Switch_Status switch_status);

/* Function prototypes -------------------------------------------------------*/
void Class_Chariot::Init(float __Dead_Zone)
{
    SBUS.Init(&huart5);
    Chassis.Init();

    Dead_Zone = __Dead_Zone;
    Shot_Control_Mode = Shot_Control_Mode_DISABLE;
    Right_Y_Trigger_Released = true;
    serve_turn_mode = Serve_Turn_Mode_Local_NONE;
    serve_turn_state = Serve_Turn_State_Local_IDLE;
    pending_serve_action = MotorControl_Action_None;
    serve_turn_angle_remain = 0.0f;
    serve_turn_shot_started = false;
}


void Class_Chariot::TIM_100ms_Alive_PeriodElapsedCallback()
{
    SBUS.TIM1msMod100_Alive_PeriodElapsedCallback();
}

void Class_Chariot::TIM_Offline_Protect_PeriodElapsedCallback()
{
    if (SBUS.Get_SBUS_Status() == SBUS_Status_DISABLE)
    {
        Chassis.Set_Chassis_Control_Type(Chassis_Control_Type_DISABLE);
        Chassis.Set_Target_Velocity_X(0.0f);
        Chassis.Set_Target_Velocity_Y(0.0f);
        Chassis.Set_Target_Omega(0.0f);
        Shot_Control_Mode = Shot_Control_Mode_DISABLE;
        Right_Y_Trigger_Released = true;
        MotorControl_Clear_Request();
        MotorControl_Reset_State();
        serve_turn_mode = Serve_Turn_Mode_Local_NONE;
        serve_turn_state = Serve_Turn_State_Local_IDLE;
        pending_serve_action = MotorControl_Action_None;
        serve_turn_angle_remain = 0.0f;
        serve_turn_shot_started = false;
    }
}

/**
 * @brief 瀹氭椂鍣ㄨ绠楀嚱鏁?
 *
 */
void Class_Chariot::TIM_1ms_Calculate_PeriodElapsedCallback()
{
    Update_Serve_Turn_State(&Chassis);
    Chassis.TIM_Calculate_PeriodElapsedCallback(Sprint_Status_ENABLE);
}

static Enum_Serve_Turn_Mode_Local Get_Serve_Turn_Mode(Class_SBUS *sbus)
{
//    Enum_SBUS_Switch_Status Switch_B = sbus->Get_Switch_B();

//    switch (Switch_B)
//    {
//    case SBUS_Switch_Status_MIDDLE:
//    case SBUS_Switch_Status_TRIG_UP_MIDDLE:
//    case SBUS_Switch_Status_TRIG_DOWN_MIDDLE:
//        return Serve_Turn_Mode_Local_LEFT;

//    case SBUS_Switch_Status_DOWN:
//    case SBUS_Switch_Status_TRIG_MIDDLE_DOWN:
//        return Serve_Turn_Mode_Local_RIGHT;

//    case SBUS_Switch_Status_UP:
//    case SBUS_Switch_Status_TRIG_MIDDLE_UP:
//    default:
//        return Serve_Turn_Mode_Local_NONE;
//    }
	 (void)sbus;
   return Serve_Turn_Mode_Local_NONE;
}

static Enum_MotorControl_Serve_Gear Get_Serve_Gear_From_Switch(Enum_SBUS_Switch_Status switch_status)
{
    switch (switch_status)
    {
    case SBUS_Switch_Status_DOWN:
    case SBUS_Switch_Status_TRIG_MIDDLE_DOWN:
        return MotorControl_Serve_Gear_C3;

    case SBUS_Switch_Status_MIDDLE:
    case SBUS_Switch_Status_TRIG_UP_MIDDLE:
    case SBUS_Switch_Status_TRIG_DOWN_MIDDLE:
        return MotorControl_Serve_Gear_C2;

    case SBUS_Switch_Status_UP:
    case SBUS_Switch_Status_TRIG_MIDDLE_UP:
    default:
        return MotorControl_Serve_Gear_C1;
    }
}

static float Get_Serve_Turn_Omega_Command(Class_Omni_Chassis *chassis)
{
    float serve_turn_omega = chassis->Get_Omega_Max() * 0.05f;

    switch (serve_turn_state)
    {
    case Serve_Turn_State_Local_TURN_OUT:
        if (serve_turn_mode == Serve_Turn_Mode_Local_LEFT)
        {
            return serve_turn_omega;
        }
        if (serve_turn_mode == Serve_Turn_Mode_Local_RIGHT)
        {
            return -serve_turn_omega;
        }
        break;

    case Serve_Turn_State_Local_TURN_BACK:
        if (serve_turn_mode == Serve_Turn_Mode_Local_LEFT)
        {
            return -serve_turn_omega;
        }
        if (serve_turn_mode == Serve_Turn_Mode_Local_RIGHT)
        {
            return serve_turn_omega;
        }
        break;

    case Serve_Turn_State_Local_WAIT_SHOT_DONE:
    case Serve_Turn_State_Local_IDLE:
    default:
        break;
    }

    return 0.0f;
}

static void Update_Serve_Turn_State(Class_Omni_Chassis *chassis)
{
    float omega_abs = Math_Abs(chassis->Get_Now_Omega());
    bool shot_active = (MotorControl_Is_Action_Active() != 0U);

    switch (serve_turn_state)
    {
    case Serve_Turn_State_Local_TURN_OUT:
        serve_turn_angle_remain -= omega_abs * SERVE_TURN_CONTROL_DT;
        if (serve_turn_angle_remain <= 0.0f)
        {
            serve_turn_angle_remain = 0.0f;
            MotorControl_Request_Action(pending_serve_action);
            pending_serve_action = MotorControl_Action_None;
            serve_turn_shot_started = false;
            serve_turn_state = Serve_Turn_State_Local_WAIT_SHOT_DONE;
        }
        break;

    case Serve_Turn_State_Local_WAIT_SHOT_DONE:
        if (shot_active == true)
        {
            serve_turn_shot_started = true;
        }
        else if (serve_turn_shot_started == true)
        {
            serve_turn_angle_remain = SERVE_TURN_ANGLE_RAD;
            serve_turn_state = Serve_Turn_State_Local_TURN_BACK;
        }
        break;

    case Serve_Turn_State_Local_TURN_BACK:
        serve_turn_angle_remain -= omega_abs * SERVE_TURN_CONTROL_DT;
        if (serve_turn_angle_remain <= 0.0f)
        {
            serve_turn_angle_remain = 0.0f;
            serve_turn_mode = Serve_Turn_Mode_Local_NONE;
            serve_turn_state = Serve_Turn_State_Local_IDLE;
            serve_turn_shot_started = false;
        }
        break;

    case Serve_Turn_State_Local_IDLE:
    default:
        break;
    }
}

void Class_Chariot::Judge_SBUS_Control_Type()
{
    if (SBUS.Get_SBUS_Status() == SBUS_Status_DISABLE)
    {
        SBUS_Control_Type = SBUS_Control_Type_NONE;
        return;
    }

    SBUS_Control_Type = SBUS_Control_Type_REMOTE;
}

void Class_Chariot::Judge_Active_Controller()
{
    Judge_SBUS_Control_Type();

    if (SBUS_Control_Type != SBUS_Control_Type_NONE)
    {
        Active_Controller = Controller_SBUS;
    }
    else
    {
        Active_Controller = Controller_NONE;
    }
}

void Class_Chariot::_Shot_Control()
{
    Enum_SBUS_Switch_Status switch_b = SBUS.Get_Switch_B();
    Enum_SBUS_Switch_Status switch_c = SBUS.Get_Switch_C();
    float right_y = SBUS.Get_Right_Y();
    bool up_trigger = (right_y > 0.9f);
    bool down_trigger = (right_y < -0.9f);
    bool center_released = (Math_Abs(right_y) < 0.2f);

    if (switch_b == SBUS_Switch_Status_MIDDLE)
    {
        Shot_Control_Mode = Shot_Control_Mode_SERVE;
    }
    else if (switch_b == SBUS_Switch_Status_DOWN)
    {
        Shot_Control_Mode = Shot_Control_Mode_CATCH;
    }
    else
    {
        Shot_Control_Mode = Shot_Control_Mode_DISABLE;
    }

    MotorControl_Set_Catch_Mode((Shot_Control_Mode == Shot_Control_Mode_CATCH) ? 1U : 0U);

    if (Shot_Control_Mode == Shot_Control_Mode_SERVE)
    {
        MotorControl_Set_Serve_Gear(Get_Serve_Gear_From_Switch(switch_c));
    }

    if (Shot_Control_Mode == Shot_Control_Mode_DISABLE)
    {
        Right_Y_Trigger_Released = true;
        MotorControl_Clear_Request();
        if (serve_turn_state != Serve_Turn_State_Local_WAIT_SHOT_DONE)
        {
            serve_turn_mode = Serve_Turn_Mode_Local_NONE;
            serve_turn_state = Serve_Turn_State_Local_IDLE;
            pending_serve_action = MotorControl_Action_None;
            serve_turn_angle_remain = 0.0f;
            serve_turn_shot_started = false;
        }
        return;
    }

    if (center_released == true)
    {
        Right_Y_Trigger_Released = true;
        return;
    }

    if (Right_Y_Trigger_Released == false)
    {
        return;
    }

    if (Shot_Control_Mode == Shot_Control_Mode_SERVE)
    {
        if (serve_turn_state != Serve_Turn_State_Local_IDLE)
        {
            return;
        }

        if (up_trigger == true)
        {
            Enum_Serve_Turn_Mode_Local shot_turn_mode = Get_Serve_Turn_Mode(&SBUS);

            if (shot_turn_mode == Serve_Turn_Mode_Local_NONE)
            {
                MotorControl_Request_Action(MotorControl_Action_Serve_High);
            }
            else
            {
                serve_turn_mode = shot_turn_mode;
                serve_turn_state = Serve_Turn_State_Local_TURN_OUT;
                pending_serve_action = MotorControl_Action_Serve_High;
                serve_turn_angle_remain = SERVE_TURN_ANGLE_RAD;
                serve_turn_shot_started = false;
            }
            Right_Y_Trigger_Released = false;
        }
        else if (down_trigger == true)
        {
            Enum_Serve_Turn_Mode_Local shot_turn_mode = Get_Serve_Turn_Mode(&SBUS);

            if (shot_turn_mode == Serve_Turn_Mode_Local_NONE)
            {
                MotorControl_Request_Action(MotorControl_Action_Serve_Low);
            }
            else
            {
                serve_turn_mode = shot_turn_mode;
                serve_turn_state = Serve_Turn_State_Local_TURN_OUT;
                pending_serve_action = MotorControl_Action_Serve_Low;
                serve_turn_angle_remain = SERVE_TURN_ANGLE_RAD;
                serve_turn_shot_started = false;
            }
            Right_Y_Trigger_Released = false;
        }
    }
    else if (Shot_Control_Mode == Shot_Control_Mode_CATCH)
    {
        if (up_trigger == true || down_trigger == true)
        {
            MotorControl_Request_Action(MotorControl_Action_Catch);
            Right_Y_Trigger_Released = false;
        }
    }
}

void Class_Chariot::_Chassis_Control()
{
    Judge_Active_Controller();

    float chassis_velocity_x = 0.0f;
    float chassis_velocity_y = 0.0f;
    float chassis_omega = 0.0f;

    if (Active_Controller == Controller_SBUS &&
        SBUS_Control_Type == SBUS_Control_Type_REMOTE)
    {
        if (SBUS.Get_Switch_A() != SBUS_Switch_Status_DOWN)
        {
            Chassis.Set_Chassis_Control_Type(Chassis_Control_Type_DISABLE);
            Chassis.Set_Target_Velocity_X(0.0f);
            Chassis.Set_Target_Velocity_Y(0.0f);
            Chassis.Set_Target_Omega(0.0f);
            return;
        }

        float sbus_l_x = (Math_Abs(SBUS.Get_Left_X()) > Dead_Zone) ? SBUS.Get_Left_X() : 0.0f;
        float sbus_l_y = (Math_Abs(SBUS.Get_Left_Y()) > Dead_Zone) ? SBUS.Get_Left_Y() : 0.0f;
        float sbus_w = (Math_Abs(SBUS.Get_Right_X()) > Dead_Zone) ? SBUS.Get_Right_X() : 0.0f;

        if (serve_turn_state != Serve_Turn_State_Local_IDLE)
        {
            sbus_w = 0.0f;
        }
        else if (MotorControl_Is_Action_Active() != 0U)
        {
            sbus_w = 0.0f;
        }

        chassis_velocity_x = sbus_l_y * sqrt(1.0f - sbus_l_x * sbus_l_x / 2.0f) * Chassis.Get_Velocity_X_Max();
        chassis_velocity_y = sbus_l_x * sqrt(1.0f - sbus_l_y * sbus_l_y / 2.0f) * Chassis.Get_Velocity_Y_Max();
        chassis_omega = -sbus_w * Chassis.Get_Omega_Max();

        if (serve_turn_state != Serve_Turn_State_Local_IDLE)
        {
            chassis_omega = Get_Serve_Turn_Omega_Command(&Chassis);
        }

        Chassis.Set_Chassis_Control_Type(Chassis_Control_Type_FOLLOW);
        Chassis.Set_Target_Velocity_X(chassis_velocity_x);
        Chassis.Set_Target_Velocity_Y(chassis_velocity_y);
        Chassis.Set_Target_Omega(chassis_omega);

    }
    else
    {
        Chassis.Set_Chassis_Control_Type(Chassis_Control_Type_DISABLE);
        Chassis.Set_Target_Velocity_X(0.0f);
        Chassis.Set_Target_Velocity_Y(0.0f);
        Chassis.Set_Target_Omega(0.0f);
    }
}

void Class_Chariot::TIM_Control_Callback()
{
    //搴曠洏锛屼簯鍙帮紝鍙戝皠鏈烘瀯鎺у埗閫昏緫
    _Chassis_Control();
    _Shot_Control();
}
