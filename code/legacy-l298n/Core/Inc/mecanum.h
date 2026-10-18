/**
 ******************************************************************************
 * @file    mecanum.h
 * @brief   四轮麦克纳姆底盘运动控制 —— STM32F103C8T6 + L298N x2
 *          目标：实现前进 / 后退 / 左移 / 右移 / 原地旋转（开环）
 * @note    使用前请先完成 CubeMX 配置（见实施手册第三节）：
 *          - TIM3 CH1~CH4 -> PA6 / PA7 / PB0 / PB1，ARR = 7199（10kHz）
 *          - PA0~PA5、PB12、PB13 -> GPIO_Output
 ******************************************************************************
 */

#ifndef __MECANUM_H
#define __MECANUM_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

/* ----------------------------------------------------------------------------
 * 电机编号：顺序不可改，与 mecanum.c 里的 motor_map[] 一一对应
 * -------------------------------------------------------------------------- */
typedef enum {
    MOTOR_FL = 0,   /* 左前 Front-Left    */
    MOTOR_FR = 1,   /* 右前 Front-Right   */
    MOTOR_RL = 2,   /* 左后 Rear-Left     */
    MOTOR_RR = 3    /* 右后 Rear-Right    */
} Motor_ID;

/* PWM 自动重载值，必须与 CubeMX 中 TIM3 的 Counter Period(ARR) 完全一致 */
#define MECANUM_PWM_ARR      7199U

/* 归一化速度上限，对应 100% 占空比 */
#define MECANUM_SPEED_MAX    1000

/* 原地旋转权重 (L+W)。先用 1.0 跑通，旋转漂移时再现场整定 */
#define MECANUM_K_ROTATE     1.0f

/* ----------------------------------------------------------------------------
 * 底层：单轮控制
 * -------------------------------------------------------------------------- */
void Motor_Init(void);                              /* 启动 4 路 PWM 并全部停转 */
void Motor_Set(Motor_ID id, int16_t speed);         /* speed: -1000 ~ +1000      */
void Motor_StopAll(void);                           /* 四轮停转                  */

/* ----------------------------------------------------------------------------
 * 上层：整车运动
 *   vx : 前进为正  (-1000 ~ +1000)
 *   vy : 左移为正  (-1000 ~ +1000)
 *   wz : 逆时针为正(-1000 ~ +1000)
 * -------------------------------------------------------------------------- */
void Chassis_Move(float vx, float vy, float wz);

void Chassis_Forward(float v);        /* 前进 */
void Chassis_Backward(float v);       /* 后退 */
void Chassis_StrafeLeft(float v);     /* 左移 */
void Chassis_StrafeRight(float v);    /* 右移 */
void Chassis_SpinLeft(float w);       /* 原地左转（逆时针） */
void Chassis_SpinRight(float w);      /* 原地右转（顺时针） */

#ifdef __cplusplus
}
#endif

#endif /* __MECANUM_H */
