/**
 ******************************************************************************
 * @file    app_demo.c
 * @brief   底盘自检流程 —— 依次走一遍六个动作，用于方向校准
 * @note    用法：在 main.c 的 while(1) 内调用 App_Demo_Loop();
 *          记得先声明：extern void App_Demo_Loop(void);
 ******************************************************************************
 */

#include "mecanum.h"

/* ----------------------------------------------------------------------------
 * 单轮点动测试（校准第一步用）
 * 用法：把下面的 USE_SINGLE_WHEEL_TEST 改成 1，编译烧录，观察每个轮子
 *       是否都朝"车前进方向"滚动；反了的轮子把 mecanum.c 里对应 invert 置 1。
 * -------------------------------------------------------------------------- */
#define USE_SINGLE_WHEEL_TEST   0

#if USE_SINGLE_WHEEL_TEST

void App_Demo_Loop(void)
{
    Motor_Set(MOTOR_FL, 300); HAL_Delay(2000);
    Motor_Set(MOTOR_FL, 0);

    Motor_Set(MOTOR_FR, 300); HAL_Delay(2000);
    Motor_Set(MOTOR_FR, 0);

    Motor_Set(MOTOR_RL, 300); HAL_Delay(2000);
    Motor_Set(MOTOR_RL, 0);

    Motor_Set(MOTOR_RR, 300); HAL_Delay(2000);
    Motor_Set(MOTOR_RR, 0);

    HAL_Delay(2000);
}

#else

/* ----------------------------------------------------------------------------
 * 整机自检流程：前进 → 左移 → 后退 → 右移 → 原地左转 → 原地右转 → 停
 * -------------------------------------------------------------------------- */
void App_Demo_Loop(void)
{
    Chassis_Forward(500);      HAL_Delay(2000);   /* 前进 */
    Chassis_StrafeLeft(500);   HAL_Delay(2000);   /* 左移 */
    Chassis_Backward(500);     HAL_Delay(2000);   /* 后退 */
    Chassis_StrafeRight(500);  HAL_Delay(2000);   /* 右移 */
    Chassis_SpinLeft(500);     HAL_Delay(1500);   /* 原地左转 */
    Chassis_SpinRight(500);    HAL_Delay(1500);   /* 原地右转 */

    Motor_StopAll();           HAL_Delay(2000);   /* 停 2 秒后循环 */
}

#endif /* USE_SINGLE_WHEEL_TEST */
