#include "MotorControl.h"
#include <math.h>   // 用于 fabsf

// 三个电机变量（保持原样）
MOTOR_send cmd_1 = {
    cmd_1.id   = 1,
    cmd_1.mode = 1,
    cmd_1.T    = 0.0f,
    cmd_1.W    = 0.0f,
    cmd_1.Pos  = 4.46f,
    cmd_1.K_P  = 0.6f,
    cmd_1.K_W  = 0.04f
};
MOTOR_send cmd_2 = {
    cmd_2.id   = 2,
    cmd_2.mode = 1,
    cmd_2.T    = 0.0f,
    cmd_2.W    = 0.0f,
    cmd_2.Pos  = 1.22f,
    cmd_2.K_P  = 0.6f,
    cmd_2.K_W  = 0.04f
};
MOTOR_send cmd_3 = {
    cmd_3.id   = 3,
    cmd_3.mode = 1,
    cmd_3.T    = 0.0f,
    cmd_3.W    = 0.0f,
    cmd_3.Pos  = 5.45f,
    cmd_3.K_P  = 0.6f,
    cmd_3.K_W  = 0.04f
};


MOTOR_recv data_1 = {0};
MOTOR_recv data_2 = {0};
MOTOR_recv data_3 = {0};

static uint32_t last_check_time = 0;
static uint8_t  motor_state = 0;
static int32_t  motor_state_re = 0;
static int32_t  state_start_time = 0;
static int32_t  state_start_time_2 = 0;
static int32_t  state_start_time_3 = 0;
static int32_t  state_start_time_4 = 0;
static int32_t  state_start_time_re = 0;
static uint8_t  last_pin_state = 0xFF;
static uint8_t  last_pin_state_re = 0xFF;
uint8_t count = 0;
uint8_t motor_power_level = 2;  // 默认中等力度
uint8_t volatile delay_1 = 0;
static uint64_t delay_2;

// 位置误差容限（弧度或工程单位）
#define POS_TOLERANCE   4.00f
// 第四电机的固定位置
#define MOTOR4_HOME_POS  3.19f

//接球函数
void MotorControl_Receieve_Init(void)
{
    HAL_GPIO_WritePin(GPIOD, GPIO_PIN_4, GPIO_PIN_RESET);
    last_pin_state_re = HAL_GPIO_ReadPin(GPIOA,GPIO_PIN_2);
    motor_state_re = 0;
    state_start_time_re = 0;
}

void MotorControl_Update_receieve(void)
{
    uint8_t current_pin_state_re = HAL_GPIO_ReadPin(GPIOA,GPIO_PIN_2);
    if (last_pin_state_re == GPIO_PIN_RESET && current_pin_state_re == GPIO_PIN_SET)
    {
        if (motor_state_re == 0)
        {
            motor_state_re = 3;
            state_start_time_re = 0;
					  delay_2 = delay_1 ;
        }
    }
    last_pin_state_re = current_pin_state_re;

    switch (motor_state_re)
    {
        case 0:
            cmd_1.Pos = 4.46f;
            cmd_2.Pos = 1.22f;
            cmd_3.Pos = 5.45f;
            cmd_1.K_P = 0.3f;
            cmd_2.K_P = 0.3f;
            cmd_3.K_P = 0.3f;
				
            break;
            
		 case 3:
            // 延时期间电机保持待机位置不动
            cmd_1.Pos = 4.46f;
            cmd_2.Pos = 1.22f;
            cmd_3.Pos = 5.45f;
            cmd_1.K_P = 0.3f;
            cmd_2.K_P = 0.3f;
            cmd_3.K_P = 0.3f;
            state_start_time_re++;
            if (state_start_time_re >= delay_2)   // 延时时间到
            {
                motor_state_re = 1;           // 进入击打状态
                state_start_time_re = 0;
            }
            break;
		
        case 1:
					switch (motor_power_level)
					{case 1:
            cmd_1.Pos = 12.25f;
            cmd_2.Pos = 9.01f;
            cmd_3.Pos = 13.24f;
            cmd_1.K_P = 0.8f;
            cmd_2.K_P = 0.8f;
            cmd_3.K_P = 0.8f;
						break;                               
						case 2:
						cmd_1.Pos = 12.25f;
            cmd_2.Pos = 9.01f;
            cmd_3.Pos = 13.24f;
            cmd_1.K_P = 2.3f;
            cmd_2.K_P = 2.3f;
            cmd_3.K_P = 2.3f;
						break;
						case 3:
						cmd_1.Pos = 12.25f;
            cmd_2.Pos = 9.01f;
            cmd_3.Pos = 13.24f;
            cmd_1.K_P = 1.2f;
            cmd_2.K_P = 1.2f;
            cmd_3.K_P = 1.2f;
            break;
					}
            state_start_time_re++;
            if (state_start_time_re >= MOVE_TIME_MS)
            {
                motor_state_re = 2;          
                state_start_time_re = 0;     
            }
            break;
						
        case 2:
            cmd_1.Pos = 4.46f;
            cmd_2.Pos = 1.22f;
            cmd_3.Pos = 5.45f;
            cmd_1.K_P = 0.3f;
            cmd_2.K_P = 0.3f;
            cmd_3.K_P = 0.3f;
	
				    state_start_time_re++;
            if (state_start_time_re >= MOVE_TIME_MS)
            {
                motor_state_re = 0;
							  state_start_time_re=0;
            }
            break;

        default:
            motor_state_re = 0;
            break;
    }
		static uint8_t poll_step_re = 0;
    switch (poll_step_re)
    {
        case 0:
            if (SERVO_Send_recv_Motor1(&cmd_1, &data_1) == HAL_OK)						  
            poll_step_re = 1;
            break;

        case 1:
            if (SERVO_Send_recv_Motor1(&cmd_2, &data_2) == HAL_OK)
						poll_step_re = 2;
            break;
        case 2:
            if (SERVO_Send_recv_Motor1(&cmd_3, &data_3) == HAL_OK)
            poll_step_re = 0;
            break;
        default:
            poll_step_re = 0;
            break;
    }
}

