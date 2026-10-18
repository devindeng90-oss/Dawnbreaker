/**
 ******************************************************************************
 * @file    arm.h
 * @brief   机械臂（升降臂 + 展示舵机）—— 对外接口
 *
 *  分层位置：
 *      main_arm_check.c  ──演示脚本／串口键  →  arm.c（点动层）  →  servo_check.c（TIM4 50 Hz）
 *
 *  这一层只做三件事：
 *      ① 限位：任何指令先过 [MIN, MAX]；
 *      ② 推进：每个控制拍朝当前方向走一小步，走到限位或收到停止就停住；
 *      ③ 输出：每拍把当前角换算成脉宽写进比较寄存器。
 *  **不碰定时器、不加延时、不停 PWM** —— 输出层的事全部交给 servo_check.c。
 *
 *  两套互不牵连的控制：
 *      升降组（#0 大臂 + #1 小臂）
 *          Arm_Jog(ARM_DIR_UP)    向上，按住就一直走
 *          Arm_Jog(ARM_DIR_DOWN)  向下，按住就一直走
 *          Arm_Jog(ARM_DIR_STOP)  松手停住，停在哪儿就保持哪儿
 *      展示舵机（#2，只在 ARM_JOINT_COUNT ≥ 3 时存在）
 *          Arm_DemoSweep(1)       来回摆动（展示）
 *          Arm_DemoSweep(0)       停在当前角，不再摆
 *          Arm_DemoGo(deg)        直接摆到某个角并停住（⑤ 录像用）
 *
 *  关节（见 arm_config.h）：
 *      #0 大臂  升降主承力 ｜ #1 小臂  升降配合 ｜ #2 展示  独立摆动
 ******************************************************************************
 */
#ifndef ARM_H
#define ARM_H

#include <stdint.h>
#include "arm_config.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ================= 运动方向（只作用于升降组） ================= */
typedef enum {
    ARM_DIR_STOP = 0,    /* 停住并保持（松手）   */
    ARM_DIR_UP,          /* 向上                 */
    ARM_DIR_DOWN         /* 向下                 */
} Arm_Dir;

/* ================= 接口 ================= */

/* 上电调一次。内部先做 ServoCheck_Init()（起 TIM4 三路 50 Hz），
 * 再把所有关节固定到初始位。调用前须已跑完 HAL_Init() + SystemClock_Config()。 */
void     Arm_Init(void);

/* 打开串口：输出状态 + 接收单键命令。
 * 必须在 MX_USART1_UART_Init() 之后调用；不调用则串口相关全是空操作。
 * ⚠ 只调用本函数，**不要**再调用 ServoCheck_PollSerial() —— 两者键位重叠，
 *   同时开会变成"两套逻辑抢同一个比较寄存器"。 */
void     Arm_EnableSerial(void);

/* 裸一拍：请确保每 20 ms 调一次（嵌进别的 20 ms 任务时用这个） */
void     Arm_Tick20ms(void);

/* 自管 20 ms 节拍 + 串口轮询（推荐）。放进 while(1) 里即可。 */
void     Arm_Loop(void);

/* ---- 升降组点动（核心 API） ----
 * 语义就是"按住走、松手停"：调用 UP/DOWN 之后每个控制拍自动走一小步，
 * 直到收到 STOP、或走到该方向的角度限位。
 * 只驱动 ARM_LIFT_MASK 里的关节（大臂 + 小臂），展示舵机不受影响。
 * 典型用法（按键扫描里）：按下 -> Arm_Jog(ARM_DIR_UP)；松开 -> Arm_Jog(ARM_DIR_STOP)。 */
void     Arm_Jog(Arm_Dir dir);
Arm_Dir  Arm_GetDir(void);          /* 当前方向 */
uint8_t  Arm_AtLimit(void);         /* 1 = 已到当前方向的限位（顶到头了） */

/* ---- 展示舵机（ARM_JOINT_COUNT ≥ 3 时有效，否则全是空操作） ----
 * DemoSweep(1) 打开来回摆动，会自己往 ARM_DEMO_SWEEP_A/B 之间走；
 * DemoSweep(0) 就地停住（PWM 照旧输出，所以不掉力）；
 * DemoGo(deg)  自动关掉摆动，走到指定角并停住 —— ⑤ 录像时用这个。 */
void     Arm_DemoSweep(uint8_t on);
void     Arm_DemoGo(uint8_t deg);
uint8_t  Arm_DemoSweeping(void);    /* 1 = 正在来回摆 */

/* ---- 绝对目标（回初始位、逐关节标定用） ---- */
void     Arm_Home(void);                       /* 平滑回到初始位 */
void     Arm_SetJointTarget(uint8_t idx, uint8_t deg);   /* 单关节目标角（自动限幅） */
void     Arm_SetJogMask(uint8_t mask);         /* 哪几路跟着"上/下"动（bit i = 第 i 路） */

/* ---- 查询 ---- */
uint8_t  Arm_GetJoint(uint8_t idx);            /* 当前角（0~180） */
uint8_t  Arm_GetTarget(uint8_t idx);           /* 目标角（0~180） */
uint8_t  Arm_AtTarget(void);                   /* 1 = 全部到位 */
uint8_t  Arm_AtHome(void);                     /* 1 = 全部关节都在初始位 */

/* ---- 串口输出 ---- */
void     Arm_PrintStatus(void);                /* 打印一行：方向 + 各关节 角 */

#ifdef __cplusplus
}
#endif

#endif /* ARM_H */
