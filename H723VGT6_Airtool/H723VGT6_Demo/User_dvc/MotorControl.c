#include "MotorControl.h"

// 三个电机变量
MOTOR_send cmd_1 = {
    cmd_1.id   = 4,
    cmd_1.mode = 1,
    cmd_1.T    = 0.0f,
    cmd_1.W    = 0.0f,
    cmd_1.Pos  = 4.31f,
    cmd_1.K_P  = 0.6f,
    cmd_1.K_W  = 0.04f
};
MOTOR_send cmd_2 = {
    cmd_2.id   = 5,
    cmd_2.mode = 1,
    cmd_2.T    = 0.0f,
    cmd_2.W    = 0.0f,
    cmd_2.Pos  = 5.56f,
    cmd_2.K_P  = 0.6f,
    cmd_2.K_W  = 0.04f
};
MOTOR_send cmd_3 = {
    cmd_3.id   = 6,
    cmd_3.mode = 1,
    cmd_3.T    = 0.0f,
    cmd_3.W    = 0.0f,
    cmd_3.Pos  = 1.07f,
    cmd_3.K_P  = 0.6f,
    cmd_3.K_W  = 0.04f
};

MOTOR_recv data_1 = {0};
MOTOR_recv data_2 = {0};
MOTOR_recv data_3 = {0};

static uint32_t last_check_time = 0;
static uint8_t  motor_state = 0;
static int32_t state_start_time = 0;
static uint8_t  last_pin_state = 0xFF;
uint8_t count = 0;
// 在文件开头，其他全局变量附近添加
uint8_t motor_power_level = 2;  // 默认中等力度

void MotorControl_Init(void)
{
    HAL_GPIO_WritePin(GPIOD, GPIO_PIN_4, GPIO_PIN_RESET);
    last_pin_state = HAL_GPIO_ReadPin(E18_PORT, E18_PIN);
    motor_state = 0;
    state_start_time = 0;
}

void MotorControl_Update(void)
{
    // 读取当前引脚状态
    uint8_t current_pin_state = HAL_GPIO_ReadPin(E18_PORT, E18_PIN);

    // 上升沿检测（由低变高）
    if (last_pin_state == GPIO_PIN_RESET && current_pin_state == GPIO_PIN_SET)
    {
        // 仅在空闲状态下触发
        if (motor_state == 0)
        {
            motor_state = 1;          // 开始运动
            state_start_time = 0;     // 复位计时器
        }
    }
    last_pin_state = current_pin_state;

    // 状态机（不再依赖引脚电平进行计时）
    switch (motor_state)
    {
        case 0:   // 空闲，等待触发
            cmd_1.Pos = 4.31f;
            cmd_2.Pos = 5.56f;
            cmd_3.Pos = 1.07f;
            cmd_1.K_P = 0.0f;
            cmd_2.K_P = 0.0f;
            cmd_3.K_P = 0.0f;
            break;

        case 1:   // 运动到目标位置
            cmd_1.Pos = -1.6f;
            cmd_2.Pos = -2.0f;
            cmd_3.Pos = -6.49f;
		
            // 根据力度等级选择位置环增益（KP）
       switch (motor_power_level) {
		   
        case 1:  // 小力度
            cmd_1.K_P = 0.4f;
            cmd_2.K_P = 0.4f;
            cmd_3.K_P = 0.4f;
            break;
        case 2:  // 中力度（原值）
            cmd_1.K_P = 0.6f;
            cmd_2.K_P = 0.6f;
            cmd_3.K_P = 0.6f;
            break;
        case 3:  // 大力度
            cmd_1.K_P = 1.0f;
            cmd_2.K_P = 1.0f;
            cmd_3.K_P = 1.0f;
            break;
        
    }

            state_start_time++;
            if (state_start_time >= MOVE_TIME_MS)
            {
                motor_state = 2;          // 运动完成，进入归位状态
                state_start_time = 0;     // 复位计时器
            }
            break;

        case 2:   // 归位
            cmd_1.Pos = 4.31f;
            cmd_2.Pos = 5.56f;
            cmd_3.Pos = 1.07f;
            cmd_1.K_P = 0.3f;
            cmd_2.K_P = 0.3f;
            cmd_3.K_P = 0.3f;

            state_start_time++;
            if (state_start_time >= MOVE_TIME_MS)
            {
                motor_state = 0;          // 归位完成，回到空闲状态
                state_start_time = 0;     // 复位计时器
            }
            break;

        default:
            motor_state = 0;
            state_start_time = 0;
            break;
    }

    // 轮询发送电机指令（保持原有逻辑不变）
    static uint8_t poll_step = 0;
    switch (poll_step)
    {
        case 0:
            if (SERVO_Send_recv_Motor1(&cmd_1, &data_1) == HAL_OK)
                poll_step = 1;
            break;

        case 1:
            if (SERVO_Send_recv_Motor1(&cmd_2, &data_2) == HAL_OK)
                poll_step = 2;
            break;

        case 2:
            if (SERVO_Send_recv_Motor1(&cmd_3, &data_3) == HAL_OK)
                poll_step = 0;
            break;

        default:
            poll_step = 0;
            break;
    }
}
