/**
 * @file dvc_nvidiaorin.cpp
 * @author Lucy (2478427315@qq.com)
 * @brief Orin host communication over FDCAN
 * @version 0.2
 * @date 2026-04-02
 *
 * @copyright ROBOPIONEER (c) 2024
 *
 */

/* Includes ------------------------------------------------------------------*/

#include "dvc_nvidiaorin.h"

#include "string.h"

/* Private macros ------------------------------------------------------------*/

/* Private types -------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/

/* Private function declarations ---------------------------------------------*/

static inline float Orin_Buffer_To_Float(const uint8_t *buffer)
{
    float value = 0.0f;
    memcpy(&value, buffer, sizeof(value));
    return value;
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
    Tx_Data = Struct_Orin_CAN_Tx_Data();
    Flag = 0;
    Pre_Flag = 0;
    Tx_Sequence = 0;
    Orin_Status = Orin_Status_DISABLE;
}

void Class_Orin::FDCAN_RxCpltCallback(Struct_FDCAN_Rx_Buffer *Rx_Message)
{
    if (Is_Valid_Frame(Rx_Message) == false)
    {
        return;
    }

    switch (Rx_Message->Header.Identifier)
    {
        case CAN_ID_RX_VELOCITY:
        {
            Rx_Data.Target_Velocity_X = Orin_Buffer_To_Float(&Rx_Message->Data[0]);
            Rx_Data.Target_Velocity_Y = Orin_Buffer_To_Float(&Rx_Message->Data[4]);
            break;
        }
        case CAN_ID_RX_OMEGA:
        {
            Rx_Data.Target_Omega = Orin_Buffer_To_Float(&Rx_Message->Data[0]);
            Rx_Data.Yaw_Target_Omega = Orin_Buffer_To_Float(&Rx_Message->Data[4]);
            break;
        }
        case CAN_ID_RX_PITCH:
        {
            uint16_t flag_mask = 0;

            Rx_Data.Pitch_Target_Omega = Orin_Buffer_To_Float(&Rx_Message->Data[0]);
            memcpy(&flag_mask, &Rx_Message->Data[4], sizeof(flag_mask));
            Parse_Flag_Mask(flag_mask);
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

void Class_Orin::TIM_1000ms_Alive_PeriodElapsedCallback()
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

void Class_Orin::TIM_10ms_Send_PeriodElapsedCallback()
{
    if (FDCAN_Manage_Object == nullptr)
    {
        return;
    }

    Struct_Orin_CAN_Float2_Frame velocity_frame = {Tx_Data.Now_Velocity_X, Tx_Data.Now_Velocity_Y};
    Struct_Orin_CAN_FloatFlag_Frame omega_frame = {Tx_Data.Now_Omega, Get_Tx_Flag_Mask(), Tx_Sequence};

    FDCAN_Send_Data(FDCAN_Manage_Object->FDCAN_Handler,
                    CAN_ID_TX_VELOCITY,
                    reinterpret_cast<uint8_t *>(&velocity_frame),
                    FDCAN_ID_Standard,
                    8);

    FDCAN_Send_Data(FDCAN_Manage_Object->FDCAN_Handler,
                    CAN_ID_TX_OMEGA,
                    reinterpret_cast<uint8_t *>(&omega_frame),
                    FDCAN_ID_Standard,
                    8);

    Tx_Sequence += 1;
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

uint16_t Class_Orin::Get_Tx_Flag_Mask() const
{
    uint16_t flag_mask = 0;

    flag_mask |= (Tx_Data.Flag_Todo1 ? 1U : 0U) << 0;
    flag_mask |= (Tx_Data.Flag_Todo2 ? 1U : 0U) << 1;
    flag_mask |= (Tx_Data.Flag_Todo3 ? 1U : 0U) << 2;
    flag_mask |= (Tx_Data.Flag_Todo4 ? 1U : 0U) << 3;
    flag_mask |= (Tx_Data.Flag_Todo5 ? 1U : 0U) << 4;
    flag_mask |= (Tx_Data.Flag_Todo6 ? 1U : 0U) << 5;

    return flag_mask;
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

/************************ COPYRIGHT(C) ROBOPIONEER **************************/
