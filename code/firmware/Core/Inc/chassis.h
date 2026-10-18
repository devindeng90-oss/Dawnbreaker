/**
 ******************************************************************************
 * @file    chassis.h
 * @brief   STM32F103 四轮麦轮底盘控制 —— Arduino v6 的迁移版
 *
 *          结构（与 v6 一一对应）：
 *            输入层   ChassisInput_Read()      ← chassis_link.c / chassis_ps2.c
 *            决策层   decide_state()           ← 状态机 + 急停两步解锁
 *            运动学   ik_vector()              ← 麦轮逆解
 *            斜坡层   ramp_toward()
 *            输出层   output_all() → motor_set()（唯一写入口）
 *            节拍     Chassis_Loop()（20ms，HAL_GetTick 驱动）
 *
 *          用法：main() 里 Chassis_Init();  while(1){ Chassis_Loop(); }
 ******************************************************************************
 */
#ifndef CHASSIS_H
#define CHASSIS_H

#include "main.h"
#include "chassis_config.h"
#include "chassis_input.h"    /* Pad_State_t：Chassis_GetPad() 的形参类型 */
#include <stdint.h>

/* ---- 轮位（顺序与 motor_map[] 一一对应）---- */
typedef enum {
    CHASSIS_FL = 0,   /* 左前 */
    CHASSIS_FR = 1,   /* 右前 */
    CHASSIS_RL = 2,   /* 左后 */
    CHASSIS_RR = 3    /* 右后 */
} Chassis_Motor;

/* ---- 状态机（与 v6 的 enum State 同义）---- */
typedef enum {
    CH_IDLE = 0,
    CH_STARTING,
    CH_RUNNING,
    CH_REV_STARTING,
    CH_REV_RUNNING,
    CH_TURN_LEFT,
    CH_TURN_RIGHT,
    CH_STRAFE,        /* 仅 4 轮 */
    CH_BRAKING,
    CH_ESTOP
} Chassis_State;

/**
 * @brief 初始化：启动 4 路 PWM、上电刹车、初始化输入层、摇杆中点自校准。
 */
void Chassis_Init(void);

/**
 * @brief 主循环体：放进 while(1) 即可，内部自管 20ms 节拍。
 */
void Chassis_Loop(void);

/** @brief 当前状态（调试用） */
Chassis_State Chassis_GetState(void);

/** @brief 当前四轮输出（调试用），长度固定 4，2 轮模式下后两位无意义 */
const int16_t *Chassis_GetOutput(void);

/**
 * @brief 取当前手柄快照（只读，不消费 fresh）。
 * @param out 输出快照，可为 NULL
 * @retval 1 = 链路此刻有效（CHASSIS_LINK_TIMEOUT_MS 内有帧且 online）；0 = 已掉线
 * @note  给"同在一个 while(1) 里的其它模块"用（整车固件里机械臂就靠它读 aux 位）。
 *        **不要**改用 ChassisInput_Read()：那会抢走 fresh，底盘会永久判掉线。
 */
uint8_t Chassis_GetPad(Pad_State_t *out);

/**
 * @brief 现场校准：某轮转向与代码符号不一致时，把对应 invert 置 1。
 * @param id     轮位
 * @param invert 0=正常，1=反向
 */
void Chassis_SetMotorInvert(Chassis_Motor id, uint8_t invert);

/**
 * @brief 现场校准：直行跑偏时按千分比微调左右两侧输出。
 * @param left_pm  左侧补偿，千分比，正=加快、负=减慢（建议 ±30 一档试）
 * @param right_pm 右侧补偿，口径同上
 * @note  默认值取自 CHASSIS_TRIM_LEFT_PM / CHASSIS_TRIM_RIGHT_PM。
 *        与 Chassis_SetMotorInvert() 一样属于"只有上机才定得下来"的参数，
 *        放在运行期变量里，改完下一个 20 ms 周期即生效，不必重编。
 */
void Chassis_SetTrim(int16_t left_pm, int16_t right_pm);

/**
 * @brief 主动刹车（四轮短接），上电与急停时使用。
 */
void Chassis_BrakeAll(void);

/* ---------------- 台架调试用（跑通后可不再调用） ---------------- */

/**
 * @brief 台架直通：按 (vx, vy, w) 直接驱动，绕过状态机与斜坡。
 *        用于方向校准；传全 0 即停。
 * @note  vy 向右为正（与 v6 口径一致）。
 */
void Chassis_MoveOpen(int16_t vx, int16_t vy, int16_t w);

/**
 * @brief 单轮点动自检：逐个轮子先正转 2 秒、再反转 2 秒，用来核对
 *        "代码正方向 = 车前进方向"，并区分"某一方向完全不动"这类接线故障。
 *        DRV8833 的前进与后退走的是两个不同的输入脚，只测一个方向会漏掉
 *        "前进死、后退活"的接错。哪个轮子反了，把 motor_map 里对应 invert 改 1。
 * @note  阻塞约 17 秒，只在台架上用，不要放进正式循环。
 */
void Chassis_WheelTest(void);

/**
 * @brief 引脚直驱探针：把四路 PWM 引脚临时改成普通 GPIO，用软件方波直接
 *        驱动 DRV8833 的第二个输入脚（方向脚保持低电平 = 前进方向）。
 *
 *        用途只有一个：判定"那根线到底通不通"，把故障域切成两半。
 *          - 轮子转   -> 线是通的，问题在"定时器 -> 引脚"这一段（AF 复用/时钟）
 *          - 轮子不转 -> 线没通，必须查线
 *
 *        之所以要绕开 TIM3：正常路径下"没输出"既可能是线断，也可能是
 *        引脚没配成复用推挽，两者现象完全一样，只有换一条完全独立的
 *        输出路径才能区分。
 * @note  阻塞约 4 秒（50% 软件方波）。跑完把四路拉低、方向脚拉低 = 滑行。
 *        之后不恢复 TIM3，仅供一次性上机判定，不可用于正式行驶。
 */
void Chassis_PinProbe(void);

/**
 * @brief 速度差自检：按"前进 / 后退 / 原地左转 / 原地右转 /（左·右横移）"
 *        依次跑一遍，每项 1.5 秒，人眼对照车体动作判定轮系装法。
 *
 *        本车的 60mm 麦轮是**固定卡扣**安装：轮子只绕固定轴转，
 *        **没有任何转向机构**，车头朝向完全靠左右轮**速度差**改变。
 *        因此这个例程重点看两件事：
 *          1) 原地转时车是否**绕自身中心**旋转（车心不平移）
 *             —— 若是，说明四轮方向都对；
 *          2) 横移时车是否**真正横着走**
 *             —— 若斜走/原地打转，说明左右卡扣装成同一朝向，
 *                把 CHASSIS_STRAFE_ENABLE 置 0 退回"前后 + 差速转向"。
 * @note  阻塞约 10 秒（关横移约 7 秒），只在台架上用。
 */
void Chassis_SpeedDiffTest(void);

#endif /* CHASSIS_H */
