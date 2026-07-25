#include "dvc_dr16.h"

void Class_DR16::Init(UART_HandleTypeDef *huart_1)
{
    SBUS.Init(huart_1);

    if (huart_1->Instance == USART1)
    {
        UART_Manage_Object = &UART1_Manage_Object;
    }
    else if (huart_1->Instance == USART2)
    {
        UART_Manage_Object = &UART2_Manage_Object;
    }
    else if (huart_1->Instance == USART3)
    {
        UART_Manage_Object = &UART3_Manage_Object;
    }
    else if (huart_1->Instance == UART4)
    {
        UART_Manage_Object = &UART4_Manage_Object;
    }
    else if (huart_1->Instance == UART5)
    {
        UART_Manage_Object = &UART5_Manage_Object;
    }
    else if (huart_1->Instance == USART6)
    {
        UART_Manage_Object = &UART6_Manage_Object;
    }
}

Enum_DR16_Switch_Status Class_DR16::Convert_Switch_Status(Enum_SBUS_Switch_Status status) const
{
    switch (status)
    {
    case SBUS_Switch_Status_UP:
        return DR16_Switch_Status_UP;
    case SBUS_Switch_Status_TRIG_UP_MIDDLE:
        return DR16_Switch_Status_TRIG_UP_MIDDLE;
    case SBUS_Switch_Status_TRIG_MIDDLE_UP:
        return DR16_Switch_Status_TRIG_MIDDLE_UP;
    case SBUS_Switch_Status_MIDDLE:
        return DR16_Switch_Status_MIDDLE;
    case SBUS_Switch_Status_TRIG_MIDDLE_DOWN:
        return DR16_Switch_Status_TRIG_MIDDLE_DOWN;
    case SBUS_Switch_Status_TRIG_DOWN_MIDDLE:
        return DR16_Switch_Status_TRIG_DOWN_MIDDLE;
    case SBUS_Switch_Status_DOWN:
    default:
        return DR16_Switch_Status_DOWN;
    }
}

void Class_DR16::DR16_UART_RxCpltCallback(uint8_t *Rx_Data, uint16_t Length)
{
    SBUS.SBUS_UART_RxCpltCallback(Rx_Data, Length);
}

void Class_DR16::TIM1msMod50_Alive_PeriodElapsedCallback()
{
    SBUS.TIM1msMod100_Alive_PeriodElapsedCallback();
}
