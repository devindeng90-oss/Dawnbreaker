/**
 ******************************************************************************
 * @file    vehicle_arm.c
 * @brief   整车固件：把机械臂挂到同一个 20 ms 节拍上，指令取自手柄帧的扩展位
 *
 *  ── 指令从哪来 ────────────────────────────────────────────────
 *  帧的 status 字节本来只用 bit0（在线标志），剩下 7 位一直空着。
 *  机械臂的"上 / 下 / 摆动开关"正好是三个开关量，就放在 bit1~bit3
 *  （解出来是 Pad_State_t.aux 的 bit0~bit2，见 chassis_input.h 的 AUX_*）。
 *  好处：帧长不变、校验不动（第 [6] 字节本来就异或了整个 status）。
 *
 *  ── 为什么不调 Arm_EnableSerial() ────────────────────────────
 *  那个函数会打开 arm.c 里的 poll_serial()，它用 HAL_UART_Receive(...,0)
 *  主动去抢字节，而底盘的 chassis_link.c 正用中断逐字节收帧。
 *  两边抢同一个串口的结果是帧被撕碎、底盘永久判掉线。
 *  所以整车固件里串口只有一个使用者：底盘。
 *
 *  ── 停住 ≠ 松力 ──────────────────────────────────────────────
 *  急停（R2）与掉线时，机械臂都只是 Arm_Jog(STOP)：角度不再变化，
 *  但 TIM4 的 50 Hz 脉宽照旧输出，舵机保持当前姿态。
 *  一旦停掉 PWM，舵机立刻松力，抬在半空的臂会直接掉下来。
 *
 *  ── 为什么掉线时机械臂不跟着"刹车"回到初始位 ────────────────
 *  臂不是轮子。轮子停下来只需不动，臂一旦自己往回走，正好是机构
 *  最危险的时刻（连杆可能撞到车体、可能夹到手）。所以掉线只做一件事：
 *  原地保持，等人来处理。
 ******************************************************************************
 */

#include "main.h"
#include "vehicle_arm.h"

#include "chassis.h"
#include "chassis_input.h"
#include "arm.h"
#include "arm_config.h"

extern UART_HandleTypeDef huart1;

/* 调试开关：1 = 每 1 s 打一行机械臂状态（与底盘的状态行交替出现）
 * 装车核对 aux 通道时打开；正式跑/拍摄时保持 0，串口画面只留底盘。 */
#ifndef VEHICLE_ARM_PRINT
#define VEHICLE_ARM_PRINT 0
#endif

static uint32_t s_last_tick = 0;
static uint8_t  s_sw_prev   = 0;      /* 上一拍的摆动键状态（用来抓按下沿） */

#if VEHICLE_ARM_PRINT
static uint32_t s_last_print = 0;

static uint16_t str_len(const char *s)
{
    uint16_t n = 0;
    while (s[n] != '\0') { n++; }
    return n;
}

static void say(const char *s)
{
    HAL_UART_Transmit(&huart1, (uint8_t *)s, str_len(s), 100);
}

static void say_u32(uint32_t v)
{
    char b[11];
    uint8_t i = 0;

    if (v == 0U) { say("0"); return; }
    while (v > 0U && i < 10U) {
        b[i++] = (char)('0' + (v % 10U));
        v /= 10U;
    }
    while (i > 0U) {
        HAL_UART_Transmit(&huart1, (uint8_t *)&b[--i], 1, 100);
    }
}

static void arm_report(void)
{
    static const char *const DIR_NAME[3] = { "STOP", "UP", "DOWN" };
    uint8_t i;
    uint8_t d = (uint8_t)Arm_GetDir();

    say("arm d=");
    say(DIR_NAME[(d < 3U) ? d : 0U]);
    for (i = 0U; i < ARM_JOINT_COUNT; i++) {
        say(" ");
        say_u32((uint32_t)(i + 1U));
        say("=");
        say_u32((uint32_t)Arm_GetJoint(i));
    }
    say(Arm_DemoSweeping() ? " sw=on" : " sw=off");
    say(Arm_AtLimit() ? " LIMIT\r\n" : " OK\r\n");
}
#endif /* VEHICLE_ARM_PRINT */

void VehicleArm_Init(void)
{
    /* 起 TIM4 三路 50 Hz，并把三只舵机锁到初始位（arm.c 内部会先调
     * ServoCheck_Init()，TIM4 的时钟由此打开，不依赖 CubeMX 生成 TIM4）。 */
    Arm_Init();

    s_sw_prev   = 0;
    s_last_tick = HAL_GetTick();
#if VEHICLE_ARM_PRINT
    s_last_print = s_last_tick;
#endif

    /* 打一行身份标识：烧完能一眼分清"整车固件"和"纯底盘固件" */
    {
        static const char msg[] =
            "vehicle ready: 4 motor + 3 servo (PB6/PB7 lift, PB8 demo)\r\n"
            "arm cmd via status bit1=UP bit2=DOWN bit3=DEMO (hold to move)\r\n";
        HAL_UART_Transmit(&huart1, (uint8_t *)msg, (uint16_t)(sizeof(msg) - 1U), 200);
    }
}

void VehicleArm_Loop(void)
{
    uint32_t now = HAL_GetTick();
    Pad_State_t pad;
    uint8_t link_ok;
    uint8_t up, dn, sw, hold;

    if ((uint32_t)(now - s_last_tick) < ARM_TICK_MS) {
        return;                          /* 还没到 20 ms */
    }
    s_last_tick = now;

    /* 只读快照：绝不消费 fresh，否则底盘会永久判掉线（见 chassis.c 里的注释） */
    link_ok = Chassis_GetPad(&pad);

    sw   = (uint8_t)((pad.aux & AUX_ARM_DEMO) != 0U);
    /* 急停与掉线一个待遇：只停，不松力，也不自己往回走 */
    hold = (uint8_t)((link_ok == 0U) || ((pad.btn & PAD_R2) != 0U));

    if (hold != 0U) {
        Arm_Jog(ARM_DIR_STOP);
    } else {
        up = (uint8_t)((pad.aux & AUX_ARM_UP)   != 0U);
        dn = (uint8_t)((pad.aux & AUX_ARM_DOWN) != 0U);

        /* 上、下同时按下 → 视为无效，停住（比"谁先谁赢"更安全） */
        if (up != 0U && dn == 0U) {
            Arm_Jog(ARM_DIR_UP);
        } else if (dn != 0U && up == 0U) {
            Arm_Jog(ARM_DIR_DOWN);
        } else {
            Arm_Jog(ARM_DIR_STOP);
        }

        /* 摆动键走按下沿翻转，按住不会来回狂切 */
        if (sw != 0U && s_sw_prev == 0U) {
            Arm_DemoSweep((uint8_t)(Arm_DemoSweeping() ? 0U : 1U));
        }
    }
    /* 无论走哪个分支都要更新，否则急停期间按住摆动键、松手后会补抖一下 */
    s_sw_prev = sw;

    Arm_Tick20ms();                      /* 裸一拍：推进角度，并持续输出脉宽 */

#if VEHICLE_ARM_PRINT
    /* 250 ms 一行：点动 2°/拍 × 50 拍/秒 = 100°/秒，1 s 才打一行的话
     * 读到的永远是"1 秒前"的角度，验证时会把正常动作误判成"松手还在走"。
     * 这一行本身约 35 字节 ≈ 9 ms @38400，占空比可忽略。 */
    if ((uint32_t)(now - s_last_print) >= 250U) {
        s_last_print = now;
        arm_report();
    }
#endif
}
