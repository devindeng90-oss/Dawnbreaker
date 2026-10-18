/**
 ******************************************************************************
 * @file    vehicle_arm.h
 * @brief   整车固件里"机械臂跟着底盘一起跑"的那一层
 *
 *  为什么需要单独一层，而不是把 Arm_Loop() 直接塞进 while(1)：
 *    底盘和机械臂抢同一个 USART1。
 *      · 底盘：chassis_link.c 用 HAL_UART_Receive_IT() 逐字节收 8 字节帧；
 *      · 机械臂：arm.c 的 poll_serial() 用 HAL_UART_Receive(...,0) 轮询抢字节。
 *    两套同时在跑，谁先抢到谁吃掉这个字节 —— 帧会被撕碎，底盘判掉线。
 *    所以整车固件里**不调用 Arm_EnableSerial()**，机械臂的指令从帧的
 *    status 扩展位（AUX_*）取，串口自始至终只有底盘一个使用者。
 *
 *  时序：
 *    两套 20 ms 节拍各自独立（底盘在 Chassis_Loop() 里自管，机械臂在这里自管），
 *    互不等待，也不共用任何共享变量。
 ******************************************************************************
 */
#ifndef VEHICLE_ARM_H
#define VEHICLE_ARM_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 上电初始化：起 TIM4 三路 50 Hz，并把三只舵机锁在初始位。
 * @note  必须在 Chassis_Init() 之后调用（那一步才把 USART1 接收中断拉起来）；
 *        调用前须已跑完 HAL_Init() + SystemClock_Config() + MX_TIM4 相关时钟。
 *        本函数内部会自己开 TIM4 时钟，不需要 CubeMX 生成 TIM4 的初始化。
 */
void VehicleArm_Init(void);

/**
 * @brief 放进 while(1)，与 Chassis_Loop() 并列。内部自管 20 ms 节拍。
 */
void VehicleArm_Loop(void);

#ifdef __cplusplus
}
#endif

#endif /* VEHICLE_ARM_H */
