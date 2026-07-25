/**
 * @file dvc_dr16.h
 * @brief DR16 compatibility wrapper implemented on top of SBUS.
 */

#ifndef DVC_DR16_H
#define DVC_DR16_H

#include "dvc_sbus.h"

#ifdef __cplusplus

#define DR16_UART_RX_FRAME_LENGTH (SBUS_FRAME_LENGTH)

enum Enum_DR16_Status
{
    DR16_Status_DISABLE = 0,
    DR16_Status_ENABLE,
};

enum Enum_DT7_Status
{
    DT7_Status_DISABLE = 0,
    DT7_Status_ENABLE,
};

enum Enum_Image_Status
{
    Image_Status_DISABLE = 0,
    Image_Status_ENABLE,
};

enum Enum_DR16_Updata_Status
{
    DR16_Status_DisUpdata = 0,
    DR16_Status_Updata,
};

enum Enum_DR16_Switch_Status
{
    DR16_Switch_Status_UP = 0,
    DR16_Switch_Status_TRIG_UP_MIDDLE,
    DR16_Switch_Status_TRIG_MIDDLE_UP,
    DR16_Switch_Status_MIDDLE,
    DR16_Switch_Status_TRIG_MIDDLE_DOWN,
    DR16_Switch_Status_TRIG_DOWN_MIDDLE,
    DR16_Switch_Status_DOWN,
};

class Class_DR16
{
public:
    void Init(UART_HandleTypeDef *huart_1);

    inline Enum_DR16_Status Get_DR16_Status();
    inline Enum_DR16_Updata_Status Get_DR16_Updata_Status();
    inline Enum_Image_Status Get_Image_Status() { return Image_Status_DISABLE; }
    inline Enum_DT7_Status Get_DT7_Status() { return (Get_DR16_Status() == DR16_Status_ENABLE) ? DT7_Status_ENABLE : DT7_Status_DISABLE; }
    inline uint16_t Get_Circle_Index(uint16_t index)
    {
        return (UART_Manage_Object == nullptr || UART_Manage_Object->Rx_Buffer_Length == 0U) ? 0U : (index % UART_Manage_Object->Rx_Buffer_Length);
    }

    inline float Get_Right_X();
    inline float Get_Right_Y();
    inline float Get_Left_X();
    inline float Get_Left_Y();
    inline Enum_DR16_Switch_Status Get_Left_Switch();
    inline Enum_DR16_Switch_Status Get_Right_Switch();
    inline float Get_Yaw();

    void DR16_UART_RxCpltCallback(uint8_t *Rx_Data, uint16_t Length);
    void TIM1msMod50_Alive_PeriodElapsedCallback();

protected:
    Class_SBUS SBUS;
    Struct_UART_Manage_Object *UART_Manage_Object = nullptr;

    Enum_DR16_Switch_Status Convert_Switch_Status(Enum_SBUS_Switch_Status status) const;
};

inline Enum_DR16_Status Class_DR16::Get_DR16_Status()
{
    return (SBUS.Get_SBUS_Status() == SBUS_Status_ENABLE) ? DR16_Status_ENABLE : DR16_Status_DISABLE;
}

inline Enum_DR16_Updata_Status Class_DR16::Get_DR16_Updata_Status()
{
    return (SBUS.Get_SBUS_Update_Status() == SBUS_Status_Update) ? DR16_Status_Updata : DR16_Status_DisUpdata;
}

inline float Class_DR16::Get_Right_X()
{
    return SBUS.Get_Right_X();
}

inline float Class_DR16::Get_Right_Y()
{
    return SBUS.Get_Right_Y();
}

inline float Class_DR16::Get_Left_X()
{
    return SBUS.Get_Left_X();
}

inline float Class_DR16::Get_Left_Y()
{
    return SBUS.Get_Left_Y();
}

inline Enum_DR16_Switch_Status Class_DR16::Get_Left_Switch()
{
    return Convert_Switch_Status(SBUS.Get_Switch_A());
}

inline Enum_DR16_Switch_Status Class_DR16::Get_Right_Switch()
{
    return Convert_Switch_Status(SBUS.Get_Switch_C());
}

inline float Class_DR16::Get_Yaw()
{
    return SBUS.Get_Yaw();
}

#endif
#endif
