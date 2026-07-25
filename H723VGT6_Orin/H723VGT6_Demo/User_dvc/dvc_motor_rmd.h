/**
 * @file dvc_motor_rmd.h
 * @brief RMD motor driver.
 */

#ifndef DVC_MOTOR_RMD_H
#define DVC_MOTOR_RMD_H

#include "alg_filter.h"
#include "drv_can.h"

#include <stdint.h>

enum Enum_Motor_RMD_Status
{
    Motor_RMD_Status_DISABLE = 0,
    Motor_RMD_Status_ENABLE,
};

enum Enum_Motor_RMD_ID
{
    Motor_RMD_ID_0x141 = 1,
    Motor_RMD_ID_0x142,
    Motor_RMD_ID_0x143,
    Motor_RMD_ID_0x144,
    Motor_RMD_ID_0x145,
    Motor_RMD_ID_0x146,
    Motor_RMD_ID_0x147,
    Motor_RMD_ID_0x148,
    Motor_RMD_ID_0x149,
    Motor_RMD_ID_0x14A,
    Motor_RMD_ID_0x14B,
    Motor_RMD_ID_0x14C,
    Motor_RMD_ID_0x14D,
    Motor_RMD_ID_0x14E,
    Motor_RMD_ID_0x14F,
    Motor_RMD_ID_0x150,
};

enum Enum_Motor_RMD_Control_Method
{
    Motor_RMD_Control_Method_VOLTAGE = 0,
    Motor_RMD_Control_Method_CURRENT,
    Motor_RMD_Control_Method_TORQUE,
    Motor_RMD_Control_Method_OMEGA,
    Motor_RMD_Control_Method_ANGLE,
};

class Class_Motor_RMD
{
public:
    void Init(FDCAN_HandleTypeDef *hfdcan,
              Enum_Motor_RMD_ID __FDCAN_Rx_ID,
              Enum_Motor_RMD_Control_Method __Motor_RMD_Control_Method = Motor_RMD_Control_Method_ANGLE,
              int32_t __Encoder_Offset = 0);

    inline Enum_Motor_RMD_Status Get_Motor_Status();
    inline float Get_Now_Omega();
    inline float Get_Now_Current();
    inline float Get_Now_Temperature();
    inline float Get_Now_Angle_Degree();
    inline int32_t Get_Target_Angle();

    inline void Set_Control_Method(Enum_Motor_RMD_Control_Method __Motor_RMD_Control_Method);
    inline void Set_Target_angle(int32_t __angle);
    inline void Set_Target_speed(int32_t __speed);
    inline void Set_Status(Enum_Motor_RMD_Status __status);

    void position_control_command1(int32_t actual_angle, uint16_t maxSpeed);
    void Get_Now_Angle();
    void Enable_Motor();
    void Disable_Motor();

    void FDCAN_RxCpltCallback(uint8_t *Rx_Data);
    void TIM_100ms_Alive_PeriodElapsedCallback();
    void TIM_2ms_Enable_PeriodElapsedCallback();

protected:
    Struct_FDCAN_Manage_Object *FDCAN_Manage_Object = nullptr;
    Enum_Motor_RMD_ID FDCAN_ID = Motor_RMD_ID_0x141;
    uint8_t *Tx_Data = nullptr;
    int32_t Encoder_Offset = 0;
    float Current_Max = 0.0f;
    Enum_Motor_RMD_Status Motor_RMD_Status = Motor_RMD_Status_ENABLE;
    bool Motor_Enable_Flag = false;
    Enum_Motor_RMD_Control_Method Motor_RMD_Control_Method = Motor_RMD_Control_Method_ANGLE;

    uint32_t Flag = 0;
    uint32_t Pre_Flag = 0;
    float Out = 0.0f;

    int8_t Now_Temperature = 0;
    float Now_Iq = 0.0f;
    float Now_Omega = 0.0f;
    float Now_Angle = 0.0f;
    float Now_Encoder_angle_deg = 0.0f;

    int32_t Target_angle = 0;
    uint16_t Target_speed = 1500;

    void PID_Calculate();
    void Output();
    void Data_Process();
    void Get_Status();
};

inline Enum_Motor_RMD_Status Class_Motor_RMD::Get_Motor_Status()
{
    return Motor_RMD_Status;
}

inline float Class_Motor_RMD::Get_Now_Omega()
{
    return Now_Omega;
}

inline float Class_Motor_RMD::Get_Now_Current()
{
    return Now_Iq;
}

inline float Class_Motor_RMD::Get_Now_Temperature()
{
    return Now_Temperature;
}

inline float Class_Motor_RMD::Get_Now_Angle_Degree()
{
    return Now_Angle;
}

inline int32_t Class_Motor_RMD::Get_Target_Angle()
{
    return Target_angle;
}

inline void Class_Motor_RMD::Set_Control_Method(Enum_Motor_RMD_Control_Method __Motor_RMD_Control_Method)
{
    Motor_RMD_Control_Method = __Motor_RMD_Control_Method;
}

inline void Class_Motor_RMD::Set_Target_angle(int32_t __angle)
{
    Target_angle = __angle;
}

inline void Class_Motor_RMD::Set_Target_speed(int32_t __speed)
{
    Target_speed = static_cast<uint16_t>(__speed);
}

inline void Class_Motor_RMD::Set_Status(Enum_Motor_RMD_Status __status)
{
    Motor_RMD_Status = __status;
}

#endif
