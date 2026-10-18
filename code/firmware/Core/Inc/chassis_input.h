/**
 ******************************************************************************
 * @file    chassis_input.h
 * @brief   输入层接口 —— 两种输入方式（UART 桥 / 板载 PS2）实现同一套接口，
 *          所以上层逻辑完全不用知道手柄是怎么接进来的。
 *
 *          对应 Arduino v6 里的 readInputs() 那一层。
 ******************************************************************************
 */
#ifndef CHASSIS_INPUT_H
#define CHASSIS_INPUT_H

#include "main.h"
#include "chassis_config.h"
#include <stdint.h>

/* ---- 按键位图：两种输入方式共用同一编码 ---- */
#define PAD_UP     0x01u
#define PAD_DOWN   0x02u
#define PAD_LEFT   0x04u
#define PAD_RIGHT  0x08u
#define PAD_L1     0x10u
#define PAD_R1     0x20u
#define PAD_R2     0x40u   /* 急停 */

/* ---- 扩展位（aux）：来自帧的 status 字节 bit1~7，等价 status >> 1 ----
 * 底盘只用到 status 的 bit0（在线标志），剩下 7 位一直是空的。
 * 机械臂正好需要"上 / 下 / 摆动开关"三个开关量，就借用这三位，
 * 不必加长帧、不必改校验（第 [6] 字节本来就覆盖了整个 status）。
 *
 * ⚠ 这三位只有走串口桥（Nano）时才有效：Nano 侧读 PS2 时需要把对应按键
 *   填进 status 的 bit1~3。板载 PS2 直读（CHASSIS_INPUT_PS2）没有外包装，
 *   恒为 0，机械臂就只能靠串口命令或台架例程动作。
 * ------------------------------------------------------------------------- */
#define AUX_ARM_UP     0x01u   /* status bit1 = 1 → 升降组向上 */
#define AUX_ARM_DOWN   0x02u   /* status bit2 = 1 → 升降组向下 */
#define AUX_ARM_DEMO   0x04u   /* status bit3 = 1 → 展示舵机来回摆（按下沿翻转） */

/* ---- 一帧手柄快照 ---- */
typedef struct {
    uint8_t btn;      /* PAD_* 位图 */
    uint8_t lx;       /* 左摇杆 X（0~255） */
    uint8_t ly;       /* 左摇杆 Y（0~255） */
    uint8_t rx;       /* 右摇杆 X（0~255） */
    uint8_t online;   /* 1 = 手柄在线 */
    uint8_t aux;      /* AUX_* 位图（status 字节 bit1~7），没有外包装时为 0 */
} Pad_State_t;

/* ---- 由具体实现（chassis_link.c 或 chassis_ps2.c）提供 ---- */
/**
 * @brief 初始化输入层。UART 模式：启动接收中断；PS2 模式：配好引脚 + 进模拟模式。
 */
void ChassisInput_Init(void);

/**
 * @brief 取最新的手柄快照。
 * @param out 输出快照
 * @retval 1 = 自上次调用后有新数据（或输入层主动更新了状态）；0 = 无新数据
 * @note  无论返回 0 还是 1，*out 始终被写入"目前已知的最新状态"。
 */
uint8_t ChassisInput_Read(Pad_State_t *out);

#if CHASSIS_INPUT_MODE == CHASSIS_INPUT_UART
/**
 * @brief 处理一个刚收到的串口字节（喂帧解析器 + 重新武装接收）。
 * @note  仅 UART 输入模式下存在。你的工程里若已有 HAL_UART_RxCpltCallback，
 *        请把 chassis_link.c 的 CHASSIS_LINK_OWN_RX_CALLBACK 置 0，
 *        改成在你自己回调里调本函数，避免弱符号冲突。
 */
void ChassisLink_OnByte(void);

/**
 * @brief 串口出现 ORE/FE/NE 时清标志并重新武装接收。
 * @note  仅 UART 输入模式下存在，仅在把 CHASSIS_LINK_OWN_ERROR_CALLBACK 置 0
 *        时需要自己调用（否则由 chassis_link.c 自带的 HAL_UART_ErrorCallback 调）。
 */
void ChassisLink_OnError(void);
#endif

#endif /* CHASSIS_INPUT_H */
