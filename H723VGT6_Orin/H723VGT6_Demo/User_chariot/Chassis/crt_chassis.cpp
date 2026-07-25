/**
 * @file crt_chassis.cpp
 * @author Lucy (2478427315@qq.com)
 * @brief 全向轮底盘电控
 * @version 0.1
 * @date 2024-11-29 
 *
 * @copyright Robopioneer (c) 2024-2025
 *
 */

/**
 * @brief 轮组编号

 */

/* Includes ------------------------------------------------------------------*/

#include "crt_chassis.h"

/* Private macros ------------------------------------------------------------*/

/* Private types -------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/

/* Private function declarations ---------------------------------------------*/

/* Function prototypes -------------------------------------------------------*/

/**
 * @brief 底盘初始化
 *
 * @param __Velocity_X_Max X 方向最大速度
 * @param __Velocity_Y_Max Y 方向最大速度
 * @param __Omega_Max 最大角速度
 */
void Class_Omni_Chassis::Init(float __Velocity_X_Max, float __Velocity_Y_Max, float __Omega_Max)
{
    Velocity_X_Max = __Velocity_X_Max;
    Velocity_Y_Max = __Velocity_Y_Max;
    Omega_Max = __Omega_Max;
    //斜坡函数加减速速度X  控制周期1ms
    Slope_Velocity_X.Init(0.006f,0.010f,Slope_First_REAL);
    //斜坡函数加减速速度Y  控制周期1ms
    Slope_Velocity_Y.Init(0.006f,0.010f,Slope_First_REAL);
    //斜坡函数加减速角速度
    Slope_Omega.Init(0.010f, 0.010f,Slope_First_REAL);

    
    //电机PID批量初始化
  
    Motor_Wheel[0].PID_Omega.Init(5.0f, 0.1f, 0.0f, 0.0f, 50.0f, 2500.0f); // 5.0 0.1 0.0
    Motor_Wheel[1].PID_Omega.Init(5.0f, 0.1f, 0.0f, 0.0f, 50.0f, 2500.0f);
    Motor_Wheel[2].PID_Omega.Init(5.0f, 0.1f, 0.0f, 0.0f, 50.0f, 2500.0f);
    Motor_Wheel[3].PID_Omega.Init(5.0f, 0.1f, 0.0f, 0.0f, 50.0f, 2500.0f);
    //轮向电机ID初始化
    Motor_Wheel[0].Init(&hfdcan1, Motor_DJI_ID_0x201);
    Motor_Wheel[1].Init(&hfdcan1, Motor_DJI_ID_0x202);
    Motor_Wheel[2].Init(&hfdcan1, Motor_DJI_ID_0x203);
    Motor_Wheel[3].Init(&hfdcan1, Motor_DJI_ID_0x204);
    
}

/**
 * @brief 全向轮运动学逆解算
 *
 */
float temp_test_1 = 0.0f,temp_test_2 = 0.0f,temp_test_3 = 0.0f, temp_test_4 = 0.0f;
void Class_Omni_Chassis::Kinematics_Inverse_Resolution(){
    //获取当前速度值，用于速度解算初始值获取
    switch (Chassis_Control_Type)
    {
        case (Chassis_Control_Type_DISABLE):
        case (Chassis_Control_Type_SPIN_Positive):
        case (Chassis_Control_Type_SPIN_Negative):
        case (Chassis_Control_Type_Lift):
        default:
        {
            // 未实现的预留模式按失能处理，避免沿用上一次目标值。
            for (int i = 0; i < 4; i++)
            {
                Motor_Wheel[i].Set_Control_Method(Motor_DJI_Control_Method_OMEGA);
                Motor_Wheel[i].PID_Angle.Set_Integral_Error(0.0f);
                Motor_Wheel[i].Set_Target_Omega(0.0f);
                Motor_Wheel[i].Set_Out(0.0f);
            }            
        }
        break;
        case (Chassis_Control_Type_FLLOW):
        {
            //底盘四电机模式配置
            for (int i = 0; i < 4; i++)
            {
                Motor_Wheel[i].Set_Control_Method(Motor_DJI_Control_Method_OMEGA);
            }
            //底盘限速
            if (Velocity_X_Max != 0) Math_Constrain(&Target_Velocity_X, -Velocity_X_Max, Velocity_X_Max);
 
            if (Velocity_Y_Max != 0) Math_Constrain(&Target_Velocity_Y, -Velocity_Y_Max, Velocity_Y_Max);

            if (Omega_Max != 0) Math_Constrain(&Target_Omega, -Omega_Max, Omega_Max);

            

            #ifdef SPEED_SLOPE
            //速度换算，逆运动学分解
            float motor1_temp_linear_vel = 0.5f*SQRT2*(  Slope_Velocity_X.Get_Out() + Slope_Velocity_Y.Get_Out()) + Slope_Omega.Get_Out()*WHEEL_TO_CORE_DISTANCE;
            float motor2_temp_linear_vel = 0.5f*SQRT2*(- Slope_Velocity_X.Get_Out() + Slope_Velocity_Y.Get_Out()) + Slope_Omega.Get_Out()*WHEEL_TO_CORE_DISTANCE;
            float motor3_temp_linear_vel = 0.5f*SQRT2*(- Slope_Velocity_X.Get_Out() - Slope_Velocity_Y.Get_Out()) + Slope_Omega.Get_Out()*WHEEL_TO_CORE_DISTANCE;
            float motor4_temp_linear_vel = 0.5f*SQRT2*(  Slope_Velocity_X.Get_Out() - Slope_Velocity_Y.Get_Out()) + Slope_Omega.Get_Out()*WHEEL_TO_CORE_DISTANCE;
            #else
            //速度换算，逆运动学分解
            float motor1_temp_linear_vel = 0.5f*SQRT2*(  Target_Velocity_X + Target_Velocity_Y) + Target_Omega*WHEEL_TO_CORE_DISTANCE;
            float motor2_temp_linear_vel = 0.5f*SQRT2*(- Target_Velocity_X + Target_Velocity_Y) + Target_Omega*WHEEL_TO_CORE_DISTANCE;
            float motor3_temp_linear_vel = 0.5f*SQRT2*(- Target_Velocity_X - Target_Velocity_Y) + Target_Omega*WHEEL_TO_CORE_DISTANCE;
            float motor4_temp_linear_vel = 0.5f*SQRT2*(  Target_Velocity_X - Target_Velocity_Y) + Target_Omega*WHEEL_TO_CORE_DISTANCE;
            #endif            
            //线速度 cm/s  转角速度  RAD 
            float motor1_temp_rad = motor1_temp_linear_vel * VEL2RAD;
            float motor2_temp_rad = motor2_temp_linear_vel * VEL2RAD;
            float motor3_temp_rad = motor3_temp_linear_vel * VEL2RAD;
            float motor4_temp_rad = motor4_temp_linear_vel * VEL2RAD;
						
						 
            //角速度*减速比  设定目标 直接给到电机输出轴
            Motor_Wheel[0].Set_Target_Omega(motor1_temp_rad);
            Motor_Wheel[1].Set_Target_Omega(motor2_temp_rad);
            Motor_Wheel[2].Set_Target_Omega(motor3_temp_rad);
            Motor_Wheel[3].Set_Target_Omega(motor4_temp_rad);
						
                         //test
                        //  Motor_Wheel[0].Set_Target_Omega_Radian(temp_test_1);
                        //  Motor_Wheel[1].Set_Target_Omega_Radian(temp_test_2);
                        //  Motor_Wheel[2].Set_Target_Omega_Radian(temp_test_3);
                        //  Motor_Wheel[3].Set_Target_Omega_Radian(temp_test_4);
            
        }
        break;
    }   
		//各个电机具体PID
		for (int i = 0; i < 4; i++){
				Motor_Wheel[i].TIM_Calculate_PeriodElapsedCallback();
		}
}

/**
 * @brief 自身解算
 * 
 */
void Class_Omni_Chassis::Self_Resolution()
{
    float temp_velocity_x_now = 0.0f, temp_velocity_y_now = 0.0f, temp_omega_now = 0.0f;
    
    float W[4] = {0.0f};
    for(int i = 0; i < 4; i++)
    {
        W[i] = Motor_Wheel[i].Get_Now_Omega();
    }
    //正运动学解算
    temp_velocity_x_now = (0.125f * SQRT2) * (  W[0] - W[1] - W[2] + W[3]) * WHEEL_DIAMETER;
    temp_velocity_y_now = (0.125f * SQRT2) * (  W[0] + W[1] - W[2] - W[3]) * WHEEL_DIAMETER;
    temp_omega_now = - 0.125*(W[0] + W[1] + W[2] + W[3]) * WHEEL_DIAMETER / WHEEL_TO_CORE_DISTANCE;

    Set_Now_Velocity_X(temp_velocity_x_now);
    Set_Now_Velocity_Y(temp_velocity_y_now);
    Set_Now_Omega(temp_omega_now);
}

/**
 * @brief TIM定时器中断计算回调函数
 *
 */
void Class_Omni_Chassis::TIM_Calculate_PeriodElapsedCallback(Enum_Sprint_Status __Sprint_Status)
{
    // 预留给后续冲刺模式的加速度配置。
    (void)__Sprint_Status;

    #ifdef SPEED_SLOPE

    //斜坡函数计算用于速度解算初始值获取
    Slope_Velocity_X.Set_Now_Real(Now_Velocity_X);
    Slope_Velocity_X.TIM_Calculate_PeriodElapsedCallback();
    Slope_Velocity_X.Set_Target(Target_Velocity_X);
    
    Slope_Velocity_Y.Set_Now_Real(Now_Velocity_Y);
    Slope_Velocity_Y.TIM_Calculate_PeriodElapsedCallback();
    Slope_Velocity_Y.Set_Target(Target_Velocity_Y);

    Slope_Omega.Set_Now_Real(Now_Omega);
    
    Slope_Omega.TIM_Calculate_PeriodElapsedCallback();
    Slope_Omega.Set_Target(Target_Omega);

    #endif
    //自身解算
    Self_Resolution();
    //运动学逆解算
    Kinematics_Inverse_Resolution();
    
    
}



/************************ COPYRIGHT(C) ROBOPIONEER **************************/
