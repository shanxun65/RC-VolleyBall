#include "MotorControl.h"

MOTOR_send cmd_1 = {
    cmd_1.id   = 0,
    cmd_1.mode = 1,
    cmd_1.T    = 0.0f,
    cmd_1.W    = 0.0f,
    cmd_1.Pos  = 1.60f,
    cmd_1.K_P  = 1.2f,
    cmd_1.K_W  = 0.04f
};
MOTOR_send cmd_2 = {
    cmd_2.id   = 1,
    cmd_2.mode = 1,
    cmd_2.T    = 0.0f,
    cmd_2.W    = 0.0f,
    cmd_2.Pos  = 1.13f ,
    cmd_2.K_P  = 1.0f,
    cmd_2.K_W  = 0.04f
};
MOTOR_send cmd_3 = {
    cmd_3.id   = 2,
    cmd_3.mode = 1,
    cmd_3.T    = 0.0f,
    cmd_3.W    = 0.0f,
    cmd_3.Pos  = 4.70f,
    cmd_3.K_P  = 1.0f,
    cmd_3.K_W  = 0.04f
};
MOTOR_send cmd_4 = {
    cmd_4.id   = 3,
    cmd_4.mode = 1,
    cmd_4.T    = 0.0f,
    cmd_4.W    = 0.0f,
    cmd_4.Pos  = 2.86f,
    cmd_4.K_P  = 1.5f,
    cmd_4.K_W  = 0.04f
};
MOTOR_send cmd_5 = {
    cmd_5.id   = 4,
    cmd_5.mode = 1,
    cmd_5.T    = 0.0f,
    cmd_5.W    = 0.0f,
    cmd_5.Pos  = -3.25f,
    cmd_5.K_P  = 3.0f,
    cmd_5.K_W  = 0.05f
};

MOTOR_recv data_1 = {0};
MOTOR_recv data_2 = {0};
MOTOR_recv data_3 = {0};
MOTOR_recv data_4 = {0};
MOTOR_recv data_5 = {0};

static uint8_t motor_state = 0;
static int32_t state_start_time = 0;
static int32_t state_start_time_2 = 0;
static int32_t state_start_time_3 = 0;
static int32_t state_start_time_4 = 0;
static uint8_t last_photo_hit_state = 0U;
static Enum_MotorControl_Action requested_action = MotorControl_Action_None;
static Enum_MotorControl_Action current_action = MotorControl_Action_None;
static Enum_MotorControl_Serve_Gear current_serve_gear = MotorControl_Serve_Gear_C1;
static uint8_t catch_mode_enabled = 0U;
static uint8_t catch_transition_active = 0U;
static uint8_t catch_transition_target_enabled = 0U;
static uint16_t catch_transition_time_ms = 0U;

uint8_t count = 0;
uint8_t motor_power_level = 2;

#define MOTOR123_SERVE_READY_POS_1  1.40f //零点位置1.60
#define MOTOR123_SERVE_READY_POS_2  0.93f//零点位置1.13
#define MOTOR123_SERVE_READY_POS_3  4.50f //零点位置4.70 
#define MOTOR123_SERVE_HIT_POS_1   (-1.90f)
#define MOTOR123_SERVE_HIT_POS_2   (-2.37f)
#define MOTOR123_SERVE_HIT_POS_3   (1.20f)

#define MOTOR123_CATCH_READY_POS_1  0.10f
#define MOTOR123_CATCH_READY_POS_2  (-0.37f)
#define MOTOR123_CATCH_READY_POS_3  3.20f
#define MOTOR123_CATCH_HIT_POS_1   (-5.90f)
#define MOTOR123_CATCH_HIT_POS_2   (-6.37f)
#define MOTOR123_CATCH_HIT_POS_3   (-2.80f)

#define MOTOR4_HOME_POS              3.85f
#define MOTOR4_CATCH_POS             10.59f
#define MOTOR4_CATCH_TRANSITION_POS  7.00f
#define MOTOR4_TRANSITION_TIME_MS    100U

#define MOTOR5_HOME_POS              (-4.96f)
#define MOTOR5_RESET_POS             2.96f
#define MOTOR5_HOLD_POS              0.96f
#define C1_MOTOR5_HIGH_POS           12.35f
#define C1_MOTOR5_LOW_POS            12.34f
#define C1_HIGH_DELAY_TIME           300U
#define C1_LOW_DELAY_TIME            280U

#define C2_MOTOR5_HIGH_POS           12.35f
#define C2_MOTOR5_LOW_POS            12.34f
#define C2_HIGH_DELAY_TIME           320U
#define C2_LOW_DELAY_TIME            260U

#define C3_MOTOR5_HIGH_POS           12.35f
#define C3_MOTOR5_LOW_POS            12.34f
#define C3_HIGH_DELAY_TIME           330U
#define C3_LOW_DELAY_TIME            250U

#define MOTOR4_SWITCH_KP             0.2f
#define MOTOR4_HOLD_KP               1.5f

static void MotorControl_ResetTimers(void)
{
    state_start_time = 0;
    state_start_time_2 = 0;
    state_start_time_3 = 0;
    state_start_time_4 = 0;
    catch_transition_time_ms = 0U;
}
static uint8_t Photo_Hit_Triggered(void)
{
    return (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_5) == GPIO_PIN_SET ||
            HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_11) == GPIO_PIN_SET ||
            HAL_GPIO_ReadPin(GPIOD, GPIO_PIN_10) == GPIO_PIN_SET) ? 1U : 0U;
}

static float MotorControl_GetServeHighPos(void)
{
    switch (current_serve_gear)
    {
    case MotorControl_Serve_Gear_C2:
        return C2_MOTOR5_HIGH_POS;
    case MotorControl_Serve_Gear_C3:
        return C3_MOTOR5_HIGH_POS;
    case MotorControl_Serve_Gear_C1:
    default:
        return C1_MOTOR5_HIGH_POS;
    }
}

static float MotorControl_GetServeLowPos(void)
{
    switch (current_serve_gear)
    {
    case MotorControl_Serve_Gear_C2:
        return C2_MOTOR5_LOW_POS;
    case MotorControl_Serve_Gear_C3:
        return C3_MOTOR5_LOW_POS;
    case MotorControl_Serve_Gear_C1:
    default:
        return C1_MOTOR5_LOW_POS;
    }
}

static uint16_t MotorControl_GetServeHighDelay(void)
{
    switch (current_serve_gear)
    {
    case MotorControl_Serve_Gear_C2:
        return C2_HIGH_DELAY_TIME;
    case MotorControl_Serve_Gear_C3:
        return C3_HIGH_DELAY_TIME;
    case MotorControl_Serve_Gear_C1:
    default:
        return C1_HIGH_DELAY_TIME;
    }
}

static uint16_t MotorControl_GetServeLowDelay(void)
{
    switch (current_serve_gear)
    {
    case MotorControl_Serve_Gear_C2:
        return C2_LOW_DELAY_TIME;
    case MotorControl_Serve_Gear_C3:
        return C3_LOW_DELAY_TIME;
    case MotorControl_Serve_Gear_C1:
    default:
        return C1_LOW_DELAY_TIME;
    }
}

static float MotorControl_GetMotor4TargetPos(void)
{
    if (catch_transition_active != 0U)
    {
        return MOTOR4_CATCH_TRANSITION_POS;
    }

    if (catch_mode_enabled != 0U)
    {
        return MOTOR4_CATCH_POS;
    }

    return MOTOR4_HOME_POS;
}

static void MotorControl_SetMotor123ReadyPose(uint8_t catch_ready)
{
    if (catch_ready != 0U)
    {
        cmd_1.Pos = MOTOR123_CATCH_READY_POS_1;
        cmd_2.Pos = MOTOR123_CATCH_READY_POS_2;
        cmd_3.Pos = MOTOR123_CATCH_READY_POS_3;
    }
    else
    {
        cmd_1.Pos = MOTOR123_SERVE_READY_POS_1;
        cmd_2.Pos = MOTOR123_SERVE_READY_POS_2;
        cmd_3.Pos = MOTOR123_SERVE_READY_POS_3;
    }
}

static void MotorControl_SetMotor123HitPose(uint8_t catch_hit)
{
    if (catch_hit != 0U)
    {
        cmd_1.Pos = MOTOR123_CATCH_HIT_POS_1;
        cmd_2.Pos = MOTOR123_CATCH_HIT_POS_2;
        cmd_3.Pos = MOTOR123_CATCH_HIT_POS_3;

        cmd_1.K_P = 0.3f;
        cmd_2.K_P = 0.3f;
        cmd_3.K_P = 0.3f;
        return;
    }
		cmd_1.Pos = MOTOR123_SERVE_HIT_POS_1;
    cmd_2.Pos = MOTOR123_SERVE_HIT_POS_2;
    cmd_3.Pos = MOTOR123_SERVE_HIT_POS_3;
    switch (motor_power_level)
    {
    case 1:
        cmd_1.K_P = 0.4f;
        cmd_2.K_P = 0.4f;
        cmd_3.K_P = 0.4f;
        break;
    case 2:
        cmd_1.K_P = 2.3f;
        cmd_2.K_P = 2.3f;
        cmd_3.K_P = 2.3f;
        break;
    case 3:
        cmd_1.K_P = 0.8f;
        cmd_2.K_P = 0.8f;
        cmd_3.K_P = 0.8f;
        break;
    default:
        cmd_1.K_P = 0.6f;
        cmd_2.K_P = 0.6f;
        cmd_3.K_P = 0.6f;
        break;
    }
}

static void MotorControl_SetHomePose(void)
{
    MotorControl_SetMotor123ReadyPose((catch_mode_enabled != 0U || catch_transition_active != 0U) ? 1U : 0U);
    cmd_4.Pos = MotorControl_GetMotor4TargetPos();
    cmd_5.Pos = (catch_mode_enabled != 0U || catch_transition_active != 0U) ? MOTOR5_HOLD_POS : MOTOR5_HOME_POS;
    cmd_1.K_P = 1.0f;
    cmd_2.K_P = 1.0f;
    cmd_3.K_P = 1.0f;
    cmd_4.K_P = MOTOR4_HOLD_KP;
    cmd_5.K_P = 1.0f;
}

void MotorControl_Request_Action(Enum_MotorControl_Action action)
{
    if (action != MotorControl_Action_None && motor_state == 0U)
    {
        requested_action = action;
    }
}

void MotorControl_Clear_Request(void)
{
    requested_action = MotorControl_Action_None;
}

void MotorControl_Set_Serve_Gear(Enum_MotorControl_Serve_Gear gear)
{
    switch (gear)
    {
    case MotorControl_Serve_Gear_C2:
    case MotorControl_Serve_Gear_C3:
        current_serve_gear = gear;
        break;
    case MotorControl_Serve_Gear_C1:
    default:
        current_serve_gear = MotorControl_Serve_Gear_C1;
        break;
    }
}

void MotorControl_Reset_State(void)
{
    motor_state = 0;
    current_action = MotorControl_Action_None;
    MotorControl_Clear_Request();
    MotorControl_ResetTimers();
    catch_transition_active = 0U;
    catch_transition_target_enabled = catch_mode_enabled;
}

void MotorControl_Set_Catch_Mode(uint8_t enabled)
{
    uint8_t target_enabled = (enabled != 0U) ? 1U : 0U;

    if (catch_transition_active != 0U)
    {
        if (catch_transition_target_enabled != target_enabled)
        {
            catch_transition_target_enabled = target_enabled;
            catch_transition_time_ms = 0U;
        }
        return;
    }

    if (catch_mode_enabled != target_enabled)
    {
        catch_transition_active = 1U;
        catch_transition_target_enabled = target_enabled;
        catch_transition_time_ms = 0U;
    }
    else
    {
        catch_transition_target_enabled = target_enabled;
    }
}

uint8_t MotorControl_Is_Action_Active(void)
{
    return (motor_state == 1U || motor_state == 2U || motor_state == 21U) ? 1U : 0U;
}

void MotorControl_Init(void)
{
    HAL_GPIO_WritePin(GPIOD, GPIO_PIN_4, GPIO_PIN_RESET);
    last_photo_hit_state = Photo_Hit_Triggered();
    MotorControl_Reset_State();
    MotorControl_SetHomePose();
}

void MotorControl_Update(void)
{
    uint8_t current_photo_hit_state = Photo_Hit_Triggered();

    if (catch_transition_active != 0U)
    {
        if (catch_transition_time_ms < MOTOR4_TRANSITION_TIME_MS)
        {
            catch_transition_time_ms++;
        }
        else
        {
            catch_transition_active = 0U;
            catch_mode_enabled = catch_transition_target_enabled;
        }
    }

    if ((last_photo_hit_state == 0U) &&
        (current_photo_hit_state != 0U) &&
        (catch_mode_enabled != 0U) &&
        (motor_state == 0U))
    {
        requested_action = MotorControl_Action_Catch;
    }

    if (requested_action != MotorControl_Action_None)
    {
        if (motor_state == 0U)
        {
            current_action = requested_action;
            requested_action = MotorControl_Action_None;
            motor_state = 1U;
            MotorControl_ResetTimers();
        }
    }
    last_photo_hit_state = current_photo_hit_state;

    switch (motor_state)
    {
    case 0: /* idle */
        MotorControl_SetHomePose();
        current_action = MotorControl_Action_None;
        break;

    case 1: /* hit */
        MotorControl_SetMotor123HitPose((current_action == MotorControl_Action_Catch) ? 1U : 0U);

        if (current_action == MotorControl_Action_Catch)
        {
            cmd_4.Pos = MotorControl_GetMotor4TargetPos();
            cmd_4.K_P = MOTOR4_SWITCH_KP;
            cmd_5.Pos = MOTOR5_HOLD_POS;
            cmd_5.K_P = 1.0f;
        }
        else
        {
            cmd_4.Pos = MOTOR4_HOME_POS;
            cmd_4.K_P = MOTOR4_HOLD_KP;
            cmd_5.Pos = MOTOR5_HOME_POS;
            cmd_5.K_P = 1.0f;
        }

        state_start_time++;
        if (state_start_time >= MOVE_TIME_MS)
        {
            motor_state = (current_action == MotorControl_Action_Catch) ? 3U : 2U;
            state_start_time = 0;
        }
        break;

    case 2: /* serve delay */
        MotorControl_SetMotor123ReadyPose(0U);
        cmd_1.K_P = 0.4f;
        cmd_2.K_P = 0.4f;
        cmd_3.K_P = 0.4f;
        cmd_4.Pos = MOTOR4_HOME_POS;
        cmd_4.K_P = MOTOR4_HOLD_KP;
        cmd_5.Pos = MOTOR5_HOME_POS;
        cmd_5.K_P = 3.0f;

        state_start_time_2++;
				if(current_action != MotorControl_Action_Serve_Low)
				{
        if (state_start_time_2 >= MotorControl_GetServeHighDelay())
					{
            motor_state = 21;
            state_start_time_2 = 0;
					}
        break;
				}
				else
				{
					if (state_start_time_2 >= MotorControl_GetServeLowDelay())
					{
            motor_state = 21;
            state_start_time_2 = 0;
					}
        break;
				}

    case 21: /* serve hammer hit */
        MotorControl_SetMotor123ReadyPose(0U);
        cmd_1.K_P = 0.5f;
        cmd_2.K_P = 0.5f;
        cmd_3.K_P = 0.5f;
        cmd_4.Pos = MOTOR4_HOME_POS;
        cmd_4.K_P = MOTOR4_HOLD_KP;
        cmd_5.Pos = (current_action == MotorControl_Action_Serve_Low) ? MotorControl_GetServeLowPos() : MotorControl_GetServeHighPos();
        cmd_5.K_P = 5.0f;

        state_start_time_3++;
        if (state_start_time_3 >= 300)
        {
            motor_state = 3;
            state_start_time_3 = 0;
        }
        break;

    case 3: /* reset */
        MotorControl_SetMotor123ReadyPose((current_action == MotorControl_Action_Catch || catch_mode_enabled != 0U || catch_transition_active != 0U) ? 1U : 0U);
        cmd_1.K_P = 0.1f;
        cmd_2.K_P = 0.1f;
        cmd_3.K_P = 0.1f;
        cmd_4.Pos = MotorControl_GetMotor4TargetPos();
        cmd_4.K_P = (catch_transition_active != 0U || catch_mode_enabled != 0U || current_action == MotorControl_Action_Catch) ? MOTOR4_SWITCH_KP : MOTOR4_HOLD_KP;
        cmd_5.Pos = (current_action == MotorControl_Action_Catch) ? MOTOR5_HOLD_POS : MOTOR5_RESET_POS;
        cmd_5.K_P = (current_action == MotorControl_Action_Catch) ? 1.0f : 0.5f;

        state_start_time_4++;
        if (state_start_time_4 >= MOVE_TIME_MS_4)
        {
            motor_state = (current_action == MotorControl_Action_Catch) ? 4U : 0U;
            state_start_time_4 = 0;
        }
        break;

    case 4: /* catch hold */
        MotorControl_SetMotor123ReadyPose((catch_mode_enabled != 0U || catch_transition_active != 0U) ? 1U : 0U);
        cmd_1.K_P = 1.0f;
        cmd_2.K_P = 1.0f;
        cmd_3.K_P = 1.0f;
        cmd_4.Pos = MotorControl_GetMotor4TargetPos();
        cmd_4.K_P = (catch_transition_active != 0U || catch_mode_enabled != 0U) ? MOTOR4_SWITCH_KP : MOTOR4_HOLD_KP;
        cmd_5.Pos = MOTOR5_HOLD_POS;
        cmd_5.K_P = 1.0f;

        state_start_time_4++;
        if (state_start_time_4 >= MOVE_TIME_MS_4)
        {
            motor_state = 0;
            state_start_time_4 = 0;
        }
        break;

    default:
        MotorControl_Reset_State();
        MotorControl_SetHomePose();
        break;
    }

    static uint8_t poll_step = 0;
    switch (poll_step)
    {
    case 0:
        if (SERVO_Send_recv_Motor1(&cmd_1, &data_1) == HAL_OK)
        {
            SERVO_Send_recv_Motor3(&cmd_5, &data_5);
        }
        poll_step = 1;
        break;

    case 1:
        if (SERVO_Send_recv_Motor1(&cmd_2, &data_2) == HAL_OK)
        {
            SERVO_Send_recv_Motor3(&cmd_5, &data_5);
        }
        poll_step = 2;
        break;

    case 2:
        if (SERVO_Send_recv_Motor1(&cmd_3, &data_3) == HAL_OK)
        {
            SERVO_Send_recv_Motor3(&cmd_5, &data_5);
        }
        poll_step = 3;
        break;

    case 3:
        if (SERVO_Send_recv_Motor1(&cmd_4, &data_4) == HAL_OK)
        {
            SERVO_Send_recv_Motor3(&cmd_5, &data_5);
        }
        poll_step = 0;
        break;

    default:
        poll_step = 0;
        break;
    }
}
