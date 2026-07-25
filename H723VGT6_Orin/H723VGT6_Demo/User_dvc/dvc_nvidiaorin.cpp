/**
 * @file dvc_nvidiaorin.cpp
 * @author shanxun65 (2628232412@qq.com)
 * @brief Orin 上位机 FDCAN 通信
 * @version 0.2
 * @date 2026-07-25
 *
 * @copyright Copyright (c) 2026 shanxun65
 *
 */

/* Includes ------------------------------------------------------------------*/

#include "dvc_nvidiaorin.h"

#include "drv_math.h"
#include "drv_uart.h"

/* Private macros ------------------------------------------------------------*/

/* Private types -------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/

/* Private function declarations ---------------------------------------------*/
// 新协议量化范围直接绑定当前底盘控制上限，便于上下位机保持同一套标定口径
static constexpr float ORIN_RX_VELOCITY_MIN = -4.0f;
static constexpr float ORIN_RX_VELOCITY_MAX = 4.0f;
static constexpr float ORIN_RX_OMEGA_MIN = -8.0f;
static constexpr float ORIN_RX_OMEGA_MAX = 8.0f;
static constexpr int32_t ORIN_RX_INT16_MIN = -32768;
static constexpr int32_t ORIN_RX_INT16_MAX = 32767;
static constexpr int16_t ORIN_PITCH_LEVEL_MIN = 1;
static constexpr int16_t ORIN_PITCH_LEVEL_MAX = 3;

static int16_t Orin_Parse_Little_Endian_Int16(const uint8_t *data)
{
    return static_cast<int16_t>(static_cast<uint16_t>(data[0]) | (static_cast<uint16_t>(data[1]) << 8));
}

static int16_t Orin_Parse_Big_Endian_Int16(const uint8_t *data)
{
    return static_cast<int16_t>((static_cast<uint16_t>(data[0]) << 8) | static_cast<uint16_t>(data[1]));
}

static uint8_t Orin_Clamp_Hit_Power_Level(int16_t power_level)
{
    if (power_level < 1)
    {
        return 1U;
    }

    if (power_level > 3)
    {
        return 3U;
    }

    return static_cast<uint8_t>(power_level);
}

static int16_t Orin_Clamp_Pitch_Level(int16_t pitch_level)
{
    if (pitch_level < ORIN_PITCH_LEVEL_MIN)
    {
        return ORIN_PITCH_LEVEL_MIN;
    }

    if (pitch_level > ORIN_PITCH_LEVEL_MAX)
    {
        return ORIN_PITCH_LEVEL_MAX;
    }

    return pitch_level;
}

/* Function prototypes -------------------------------------------------------*/

void Class_Orin::Init(FDCAN_HandleTypeDef *hfdcan)
{
    if (hfdcan->Instance == FDCAN1)
    {
        FDCAN_Manage_Object = &FDCAN1_Manage_Object;
    }
    else if (hfdcan->Instance == FDCAN2)
    {
        FDCAN_Manage_Object = &FDCAN2_Manage_Object;
    }
    else if (hfdcan->Instance == FDCAN3)
    {
        FDCAN_Manage_Object = &FDCAN3_Manage_Object;
    }
    else
    {
        FDCAN_Manage_Object = nullptr;
    }

    Clear_Rx_Data();
    Flag = 0;
    Pre_Flag = 0;
    Orin_Status = Orin_Status_DISABLE;
}

void Class_Orin::FDCAN_RxCpltCallback(Struct_FDCAN_Rx_Buffer *Rx_Message)
{
    // 当前协议仅接受标准 8 字节数据帧。
    if (Is_Valid_Frame(Rx_Message) == false)
    {
        return;
    }
    switch (Rx_Message->Header.Identifier)
    {
        // 立即击打指令 (0x90)
        case CAN_ID_RX_IMMEDIATE_HIT:
        {
            Rx_Data.Immediate_Hit_Pending = 1U;
            Rx_Data.Immediate_Hit_Consumed = 0U;
            break;
        }
        // 击打参数配置 (0x290)
        case CAN_ID_RX_HIT:
        {
            const int16_t pitch_target_angle = Orin_Parse_Little_Endian_Int16(&Rx_Message->Data[0]);
            const int16_t hit_power_level = Orin_Parse_Little_Endian_Int16(&Rx_Message->Data[2]);
            const int16_t hit_delay_ms = Orin_Parse_Little_Endian_Int16(&Rx_Message->Data[4]);

            Rx_Data.Pitch_Target_Angle = Orin_Clamp_Pitch_Level(pitch_target_angle);
            Rx_Data.Hit_Power_Level = Orin_Clamp_Hit_Power_Level(hit_power_level);
            Rx_Data.Hit_Delay_ms = (hit_delay_ms < 0) ? 0U : static_cast<uint16_t>(hit_delay_ms);
            break;
        }
        // 底盘速度指令 (0x310)
        case CAN_ID_RX_VELOCITY:
        {
            // 当前协议固定为 3 个 int16_t：Vx | Vy | w | reserve
            const int16_t velocity_x = Orin_Parse_Little_Endian_Int16(&Rx_Message->Data[0]);
            const int16_t velocity_y = Orin_Parse_Little_Endian_Int16(&Rx_Message->Data[2]);
            const int16_t omega = Orin_Parse_Little_Endian_Int16(&Rx_Message->Data[4]);

            Rx_Data.Target_Velocity_X = Math_Int_To_Float(velocity_x,
                                                          ORIN_RX_INT16_MIN,
                                                          ORIN_RX_INT16_MAX,
                                                          ORIN_RX_VELOCITY_MIN,
                                                          ORIN_RX_VELOCITY_MAX);
            Rx_Data.Target_Velocity_Y = Math_Int_To_Float(velocity_y,
                                                          ORIN_RX_INT16_MIN,
                                                          ORIN_RX_INT16_MAX,
                                                          ORIN_RX_VELOCITY_MIN,
                                                          ORIN_RX_VELOCITY_MAX);
            Rx_Data.Target_Omega = Math_Int_To_Float(omega,
                                                     ORIN_RX_INT16_MIN,
                                                     ORIN_RX_INT16_MAX,
                                                     ORIN_RX_OMEGA_MIN,
                                                     ORIN_RX_OMEGA_MAX);
            // 当前协议暂不使用 Yaw / Pitch，应用层先清零
            Rx_Data.Yaw_Target_Omega = 0.0f;
            Rx_Data.Pitch_Target_Omega = 0.0f;
            break;
        }
        default:
        {
            return;
        }
    }

    Flag += 1;
    Orin_Status = Orin_Status_ENABLE;
}

void Class_Orin::TIM_101ms_Alive_PeriodElapsedCallback()
{
    if (Flag == Pre_Flag)
    {
        Orin_Status = Orin_Status_DISABLE;
        Clear_Rx_Data();
    }
    else
    {
        Orin_Status = Orin_Status_ENABLE;
    }

    Pre_Flag = Flag;
}

void Class_Orin::Send_Hit_Notify()
{
    if (FDCAN_Manage_Object == nullptr || FDCAN_Manage_Object->FDCAN_Handler == nullptr)
    {
        return;
    }

    uint8_t notify_frame[4] = {0xffU, 0x00U, 0xffU, 0x00U};

    FDCAN_Send_Data(FDCAN_Manage_Object->FDCAN_Handler,
                    CAN_ID_TX_HIT_NOTIFY,
                    notify_frame,
                    FDCAN_ID_Standard,
                    4);
}

void Class_Orin::Send_Odom_Reset()
{
    if (FDCAN_Manage_Object == nullptr || FDCAN_Manage_Object->FDCAN_Handler == nullptr)
    {
        return;
    }

    uint8_t reset_frame[4] = {0x00U, 0x00U, 0x00U, 0x00U};

    FDCAN_Send_Data(FDCAN_Manage_Object->FDCAN_Handler,
                    CAN_ID_TX_ODOM_RESET,
                    reset_frame,
                    FDCAN_ID_Standard,
                    4);
}

void Class_Orin::Clear_Rx_Data()
{
    Rx_Data = Struct_Orin_CAN_Rx_Data();
}

void Class_Orin::Parse_Flag_Mask(uint16_t flag_mask)
{
    Rx_Data.Flag_Todo1 = (flag_mask & (1U << 0)) ? 1U : 0U;
    Rx_Data.Flag_Todo2 = (flag_mask & (1U << 1)) ? 1U : 0U;
    Rx_Data.Flag_Todo3 = (flag_mask & (1U << 2)) ? 1U : 0U;
    Rx_Data.Flag_Todo4 = (flag_mask & (1U << 3)) ? 1U : 0U;
    Rx_Data.Flag_Todo5 = (flag_mask & (1U << 4)) ? 1U : 0U;
    Rx_Data.Flag_Todo6 = (flag_mask & (1U << 5)) ? 1U : 0U;
}

bool Class_Orin::Is_Valid_Frame(const Struct_FDCAN_Rx_Buffer *Rx_Message) const
{
    if (Rx_Message == nullptr)
    {
        return false;
    }

    if (Rx_Message->Header.IdType != FDCAN_STANDARD_ID)
    {
        return false;
    }

    if (Rx_Message->Header.DataLength != FDCAN_DLC_BYTES_8)
    {
        return false;
    }

    return true;
}

/************************ COPYRIGHT(C) SHANXUN65 **************************/
