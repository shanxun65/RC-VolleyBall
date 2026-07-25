/**
 * @file dvc_nvidiaorin.h
 * @author shanxun65 (2628232412@qq.com)
 * @brief Orin host communication over FDCAN
 * @version 0.2
 * @date 2026-07-25
 *
 * @copyright Copyright (c) 2026 shanxun65
 *
 */

#ifndef DVC_NVIDIAORIN_H
#define DVC_NVIDIAORIN_H

/* Includes ------------------------------------------------------------------*/

#include "stm32h7xx_hal.h"
#include "drv_can.h"

/* Exported types ------------------------------------------------------------*/

enum Enum_Orin_Status
{
    Orin_Status_DISABLE = 0,
    Orin_Status_ENABLE,
};

struct Struct_Orin_CAN_Rx_Data
{
    float Target_Velocity_X = 0.0f;
    float Target_Velocity_Y = 0.0f;
    float Target_Omega = 0.0f;
    float Yaw_Target_Omega = 0.0f;
    float Pitch_Target_Omega = 0.0f;
    int16_t Pitch_Target_Angle = 0;
    uint8_t Hit_Power_Level = 2;
    uint16_t Hit_Delay_ms = 0;
    uint8_t Immediate_Hit_Pending = 0;
    uint8_t Immediate_Hit_Consumed = 0;
    uint8_t Flag_Todo1 = 0;
    uint8_t Flag_Todo2 = 0;
    uint8_t Flag_Todo3 = 0;
    uint8_t Flag_Todo4 = 0;
    uint8_t Flag_Todo5 = 0;
    uint8_t Flag_Todo6 = 0;
};

struct Struct_Orin_CAN_Int16x3_Frame
{
    int16_t Velocity_X;
    int16_t Velocity_Y;
    int16_t Omega;
    int16_t Reserved;
} __attribute__((packed));

struct Struct_Orin_CAN_Hit_Frame
{
    int16_t Pitch_Target_Angle;
    int16_t Hit_Power_Level;
    int16_t Hit_Delay_ms;
    int16_t Reserved;
} __attribute__((packed));

class Class_Orin
{
public:
    static const uint16_t CAN_ID_RX_IMMEDIATE_HIT = 0x90;
    static const uint16_t CAN_ID_RX_HIT = 0x290;
    static const uint16_t CAN_ID_RX_VELOCITY = 0x310;
    static const uint16_t CAN_ID_RX_OMEGA = 0x311;
    static const uint16_t CAN_ID_RX_PITCH = 0x312;
    static const uint16_t CAN_ID_TX_HIT_NOTIFY = 0x300;
    static const uint16_t CAN_ID_TX_ODOM_RESET = 0x100;
    void Init(FDCAN_HandleTypeDef *__hfdcan);

    inline Enum_Orin_Status Get_Status();

    inline float Get_Target_Velocity_X();
    inline float Get_Target_Velocity_Y();
    inline float Get_Target_Omega();
    inline float Get_Pitch_Target_Omega();
    inline float Get_Yaw_Target_Omega();
    inline int16_t Get_Pitch_Target_Angle() const;
    inline uint8_t Get_Hit_Power_Level() const;
    inline uint16_t Get_Hit_Delay_ms() const;
    inline uint8_t Get_Immediate_Hit_Pending() const;
    inline uint8_t Get_Immediate_Hit_Consumed() const;
    inline void Mark_Immediate_Hit_Consumed();
    inline void Clear_Immediate_Hit_State();

    void FDCAN_RxCpltCallback(Struct_FDCAN_Rx_Buffer *Rx_Message);

    void TIM_101ms_Alive_PeriodElapsedCallback();
    void Send_Hit_Notify();
    void Send_Odom_Reset();

protected:
    Struct_FDCAN_Manage_Object *FDCAN_Manage_Object = nullptr;

    uint32_t Flag = 0;
    uint32_t Pre_Flag = 0;

    Enum_Orin_Status Orin_Status = Orin_Status_DISABLE;
    Struct_Orin_CAN_Rx_Data Rx_Data;

    void Clear_Rx_Data();
    void Parse_Flag_Mask(uint16_t flag_mask);
    bool Is_Valid_Frame(const Struct_FDCAN_Rx_Buffer *Rx_Message) const;
};

/* Exported function declarations --------------------------------------------*/

inline Enum_Orin_Status Class_Orin::Get_Status()
{
    return Orin_Status;
}

inline float Class_Orin::Get_Target_Velocity_X()
{
    return Rx_Data.Target_Velocity_X;
}

inline float Class_Orin::Get_Target_Velocity_Y()
{
    return Rx_Data.Target_Velocity_Y;
}

inline float Class_Orin::Get_Target_Omega()
{
    return Rx_Data.Target_Omega;
}

inline float Class_Orin::Get_Pitch_Target_Omega()
{
    return Rx_Data.Pitch_Target_Omega;
}

inline float Class_Orin::Get_Yaw_Target_Omega()
{
    return Rx_Data.Yaw_Target_Omega;
}

inline int16_t Class_Orin::Get_Pitch_Target_Angle() const
{
    return Rx_Data.Pitch_Target_Angle;
}

inline uint8_t Class_Orin::Get_Hit_Power_Level() const
{
    return Rx_Data.Hit_Power_Level;
}

inline uint16_t Class_Orin::Get_Hit_Delay_ms() const
{
    return Rx_Data.Hit_Delay_ms;
}

inline uint8_t Class_Orin::Get_Immediate_Hit_Pending() const
{
    return Rx_Data.Immediate_Hit_Pending;
}

inline uint8_t Class_Orin::Get_Immediate_Hit_Consumed() const
{
    return Rx_Data.Immediate_Hit_Consumed;
}

inline void Class_Orin::Mark_Immediate_Hit_Consumed()
{
    Rx_Data.Immediate_Hit_Pending = 0;
    Rx_Data.Immediate_Hit_Consumed = 1;
}

inline void Class_Orin::Clear_Immediate_Hit_State()
{
    Rx_Data.Immediate_Hit_Pending = 0;
    Rx_Data.Immediate_Hit_Consumed = 0;
}

#endif

/************************ COPYRIGHT(C) SHANXUN65 **************************/
