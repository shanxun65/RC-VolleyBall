/**
 * @file ita_robot.h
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

#ifndef ITA_ROBOT_H
#define ITA_ROBOT_H

/* Includes -----------------------------------------------------------------*/
#include "crt_chassis.h"
#include "dvc_sbus.h"
#include "dvc_motor_dji.h"

/* Exported macros -----------------------------------------------------------*/

/* Exported types ------------------------------------------------------------*/
/**
 * @brief SBUS鎺у埗鏁版嵁鏉ユ簮
 *
 */
enum Enum_SBUS_Control_Type
{
    SBUS_Control_Type_REMOTE = 0,
    SBUS_Control_Type_NONE,
};

enum Enum_Control_Source
{
    // Reserved for adding non-SBUS control sources.
    SBUS_Control,
    Control_DISABLE,
};

enum Enum_Shot_Control_Mode
{
    Shot_Control_Mode_DISABLE = 0,
    Shot_Control_Mode_SERVE,
    Shot_Control_Mode_CATCH,
};

// 娣诲姞娲诲姩鎺у埗鍣ㄦ灇涓剧被鍨?
enum Enum_Active_Controller
{
    Controller_NONE = 0,
    Controller_SBUS,
};

class Class_Chariot
{
public:
    void Init(float _Dead_Zone);
    //閬ユ帶鍣?
    Class_SBUS SBUS;
    //鍏ㄥ悜杞簳鐩?
    Class_Omni_Chassis Chassis;

    inline float Get_Chassis_Target_Angle_Yaw();

    // Reserved periodic interfaces for future modules.
    void TIM_1000ms_Alive_PeriodElapsedCallback();

    void TIM_100ms_Alive_PeriodElapsedCallback();

    void TIM_100ms_Calculate_Callback();

    void TIM_10ms_Calculate_PeriodElapsedCallback();

    void TIM_1ms_Calculate_PeriodElapsedCallback();

    void TIM_1ms_Calculate_Callback();

    void Judge_SBUS_Control_Type();
    void Judge_Active_Controller();
    void TIM_Control_Callback();
    void TIM_Offline_Protect_PeriodElapsedCallback();

protected:
    //SBUS鎺у埗鏁版嵁鏉ユ簮
    Enum_SBUS_Control_Type SBUS_Control_Type = SBUS_Control_Type_NONE;

    // 褰撳墠娲诲姩鐨勬帶鍒跺櫒
    Enum_Active_Controller Active_Controller = Controller_NONE;

    Enum_Control_Source Control_Source = Control_DISABLE;

    //閬ユ帶鍣ㄦ嫧鍔ㄧ殑姝诲尯, 0~1
    float Dead_Zone = 0.0f;
    Enum_Shot_Control_Mode Shot_Control_Mode = Shot_Control_Mode_DISABLE;
    bool Right_Y_Trigger_Released = true;

    void _Status_Control();

    void _Chassis_Control();

    void _Shot_Control();

    void _Dribble_Control();
};
#endif
