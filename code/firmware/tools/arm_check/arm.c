/**
 ******************************************************************************
 * @file    arm.c
 * @brief   机械臂控制实现：升降组点动（上/下/停）+ 展示舵机独立摆动
 *
 *  信号流：
 *      Arm_Jog(UP/DOWN/STOP)  ← 按键扫描只做一件事：把方向写进来
 *                    │
 *                    ▼   Arm_Loop() 每 20 ms 推进一拍
 *                    │   ① 方向不是 STOP：升降组每拍走 ARM_JOG_DEG_PER_TICK°
 *                    │   ② 方向是 STOP ：停住不动，靠 TIM4 持续输出的固定脉宽保持姿态
 *                    │   ③ 任何一步都先过 [MIN, MAX]
 *                    │   ④ 展示舵机单独走自己的分支，从不参与①
 *                    ▼
 *              ServoCheck_SetPulseUs()  →  servo_check.c  →  TIM4 CCR  →  舵机
 *
 *  ── 两路为什么必须分开 ──────────────────────────────────────
 *  大臂 + 小臂串在同一副连杆上，一起抬放才是"升降"；展示舵机带的是另一个
 *  小摇臂，若也被卷进升降组，它会在抬臂时一起甩，画面里像机构失控。
 *  所以 Arm_Jog() 只驱动 ARM_LIFT_MASK 里的关节，展示舵机走 Arm_Demo* 那套。
 *
 *  ── 为什么点动模型比"位姿插值"更适合这台机构 ────────────────
 *  升降组只有一自由度，没有底座回转、没有肘关节折弯、没有夹爪。
 *  用"预设姿态 + 总拍数插值"得先替每个位置预设一个姿态，而点动只要一个方向：
 *  走多高由操作的人看着停，停在哪就保持在哪。少了一层状态，也少了一类 bug。
 *
 *  ── 为什么"停住"就是保持，不是松力 ──────────────────────────
 *  舵机的保持力来自持续的 PWM。**一旦停掉 PWM，舵机立刻松力回落**，
 *  停在半空的手臂会直接掉下来。所以本文件从头到尾不停 PWM：
 *  停住 = 每拍不改变角度，输出层照旧在发 50 Hz。
 *
 *  ── 为什么两个升降关节要用各自的升降符号 ────────────────────
 *  大臂与小臂装在同一副连杆上，舵机可能一个正装一个反装。若都用"角度增大"
 *  当向上，两条杆会一上一下地对着拧，画面里像机构要散架。
 *  所以每路一个 ARM_*_UP_SIGN，见 arm_config.h。
 *
 *  ── 不做的事 ──────────────────────────────────────────────
 *  不动定时器、不加阻塞延时、不关 PWM。
 ******************************************************************************
 */

#include "main.h"
#include "arm.h"
#include "arm_config.h"
#include "servo_check.h"
#include "servo_config.h"

/* CubeMX 生成的 UART 句柄：舵机/机械臂固件里均由 servo_check_board.c 提供 */
extern UART_HandleTypeDef huart1;

/* ===========================================================================
 * 编译期自检（跨文件的那几项放这里 —— 这里同时看得到两份配置）
 * =========================================================================== */
_Static_assert(SERVO_COUNT >= ARM_JOINT_COUNT,
               "TIM4 起用的通道数不够：arm_config.h 要 ARM_JOINT_COUNT 个关节，"
               "SERVO_COUNT 至少也要有这么多");

/* 每个关节的脉宽窗口必须落在底层驱动的钳位区间内，
 * 否则会被 ServoCheck_SetPulseUs() 悄悄夹住，角度对不上还很难查。 */
_Static_assert(ARM_SHOULDER_PULSE_MIN >= SERVO_PULSE_MIN_US && ARM_SHOULDER_PULSE_MAX <= SERVO_PULSE_MAX_US,
               "大臂脉宽窗口超出 servo_config.h 的 SERVO_PULSE_MIN/MAX_US");
_Static_assert(ARM_ELBOW_PULSE_MIN    >= SERVO_PULSE_MIN_US && ARM_ELBOW_PULSE_MAX    <= SERVO_PULSE_MAX_US,
               "小臂脉宽窗口超出 servo_config.h 的 SERVO_PULSE_MIN/MAX_US");
_Static_assert(ARM_DEMO_PULSE_MIN     >= SERVO_PULSE_MIN_US && ARM_DEMO_PULSE_MAX     <= SERVO_PULSE_MAX_US,
               "展示舵机脉宽窗口超出 servo_config.h 的 SERVO_PULSE_MIN/MAX_US");

/* ===========================================================================
 * 参数表（长度固定 ARM_JOINT_MAX，只有前 ARM_JOINT_COUNT 项参与控制）
 * 这样调整关节数只需要改 ARM_JOINT_COUNT，表不用动。
 * =========================================================================== */
static const uint8_t ARM_MIN[ARM_JOINT_MAX] = {
    ARM_SHOULDER_MIN, ARM_ELBOW_MIN, ARM_DEMO_MIN
};
static const uint8_t ARM_MAX[ARM_JOINT_MAX] = {
    ARM_SHOULDER_MAX, ARM_ELBOW_MAX, ARM_DEMO_MAX
};
static const uint8_t ARM_HOME[ARM_JOINT_MAX] = {
    ARM_HOME_SHOULDER, ARM_HOME_ELBOW, ARM_HOME_DEMO
};
static const uint16_t ARM_PMIN[ARM_JOINT_MAX] = {
    ARM_SHOULDER_PULSE_MIN, ARM_ELBOW_PULSE_MIN, ARM_DEMO_PULSE_MIN
};
static const uint16_t ARM_PMAX[ARM_JOINT_MAX] = {
    ARM_SHOULDER_PULSE_MAX, ARM_ELBOW_PULSE_MAX, ARM_DEMO_PULSE_MAX
};
static const int8_t ARM_UP_SIGN[ARM_JOINT_MAX] = {
    ARM_SHOULDER_UP_SIGN, ARM_ELBOW_UP_SIGN, ARM_DEMO_UP_SIGN
};

/* ===========================================================================
 * 运行状态
 * =========================================================================== */
static uint8_t  s_cur[ARM_JOINT_MAX];     /* 当前角（正在输出的角） */
static uint8_t  s_tgt[ARM_JOINT_MAX];     /* 目标角（绝对目标模式用） */
static uint8_t  s_dir       = (uint8_t)ARM_DIR_STOP;
static uint8_t  s_mask      = ARM_LIFT_MASK;   /* 哪几路跟着上/下动（默认只有升降组） */
static uint8_t  s_at_target = 1U;
static uint8_t  s_at_limit  = 0U;
static uint8_t  s_sel       = 0U;         /* 串口选中的关节 */
static uint8_t  s_serial    = 0U;

/* 展示舵机的独立状态 */
static uint8_t  s_demo_on   = 0U;         /* 1 = 正在来回摆 */
static int8_t   s_demo_dir  = 1;          /* 摆动方向 */
static uint16_t s_demo_wait = 0U;         /* 端点停留剩余拍数 */

static uint32_t s_last_tick  = 0U;
static uint32_t s_last_print = 0U;
static uint32_t s_alive      = 0U;

/* ===========================================================================
 * 内部：限幅 / 角度→脉宽 / 单步
 * =========================================================================== */
static uint8_t clamp_joint(uint8_t idx, int v)
{
    if (v < (int)ARM_MIN[idx]) { return ARM_MIN[idx]; }
    if (v > (int)ARM_MAX[idx]) { return ARM_MAX[idx]; }
    return (uint8_t)v;
}

/* 该关节的 角度 → 脉宽（用自己的窗口，便于单路微调出厂偏差）
 * 用 uint32 中继：180 × 2000 = 360000，超过 uint16 范围，不能就地相乘。 */
static uint16_t joint_pulse_us(uint8_t idx, uint8_t deg)
{
    uint32_t span = (uint32_t)ARM_PMAX[idx] - (uint32_t)ARM_PMIN[idx];

    if (deg > 180U) { deg = 180U; }
    return (uint16_t)((uint32_t)ARM_PMIN[idx]
                      + ((uint32_t)deg * span) / 180U);
}

/* 写一个关节的当前角（唯一的输出口 —— 全场只有这一处碰 PWM） */
static void joint_output(uint8_t idx, uint8_t deg)
{
    s_cur[idx] = deg;
    ServoCheck_SetPulseUs(idx, joint_pulse_us(idx, deg));
}

/* 朝目标走一步，绝不越过目标（止步于目标，所以不可能过冲） */
static void step_toward(uint8_t idx, uint8_t step)
{
    if (s_cur[idx] < s_tgt[idx]) {
        int v = (int)s_cur[idx] + (int)step;
        if (v > (int)s_tgt[idx]) { v = (int)s_tgt[idx]; }
        joint_output(idx, (uint8_t)v);
    } else if (s_cur[idx] > s_tgt[idx]) {
        int v = (int)s_cur[idx] - (int)step;
        if (v < (int)s_tgt[idx]) { v = (int)s_tgt[idx]; }
        joint_output(idx, (uint8_t)v);
    }
}

/* ===========================================================================
 * 内部：展示舵机的一拍
 * ---------------------------------------------------------------------------
 * 三种情形：
 *   ① 展示路被临时并入"上/下"组（逐关节点名核对）→ 这里什么都不做，
 *      交给点动分支，否则两处会抢同一个比较寄存器；
 *   ② 正在摆动 → 在 [A, B] 之间走一步，到端点就停 HOLD_TICKS 拍再折返；
 *   ③ 不在摆动 → 按绝对目标走（Home 回中位、DemoGo 摆到指定位）。
 * =========================================================================== */
static void demo_tick(void)
{
    int v;

    if (!ARM_HAS_DEMO) {
        return;                                    /* 关节数不足 3，没有这一路 */
    }
    if ((s_mask & (uint8_t)(1U << ARM_JOINT_DEMO)) != 0U) {
        return;                                    /* 情形① */
    }

    if (s_demo_on) {                               /* 情形② */
        if (s_demo_wait > 0U) {
            s_demo_wait--;
            return;
        }
        v = (int)s_cur[ARM_JOINT_DEMO] + (int)s_demo_dir * (int)ARM_DEMO_SWEEP_STEP;
        if (v >= (int)ARM_DEMO_SWEEP_B) {
            v = (int)ARM_DEMO_SWEEP_B;
            s_demo_dir  = -1;
            s_demo_wait = ARM_DEMO_SWEEP_HOLD_TICKS;
        } else if (v <= (int)ARM_DEMO_SWEEP_A) {
            v = (int)ARM_DEMO_SWEEP_A;
            s_demo_dir  = 1;
            s_demo_wait = ARM_DEMO_SWEEP_HOLD_TICKS;
        }
        s_tgt[ARM_JOINT_DEMO] = (uint8_t)v;
        joint_output(ARM_JOINT_DEMO, (uint8_t)v);
        return;
    }

    step_toward(ARM_JOINT_DEMO, ARM_JOG_DEG_PER_TICK);   /* 情形③ */
}

/* ===========================================================================
 * 串口
 * =========================================================================== */
static void print_u32(uint32_t v) { ServoCheck_PrintU32(v); }

void Arm_PrintStatus(void)
{
    uint8_t i;
    static const char *const DIR_NAME[3] = { "STOP", "UP", "DOWN" };

    if (!s_serial) { return; }
    s_alive++;
    ServoCheck_Print("arm #");
    print_u32(s_alive);
    ServoCheck_Print(" d=");
    ServoCheck_Print(DIR_NAME[(s_dir < 3U) ? s_dir : 0U]);
    for (i = 0U; i < ARM_JOINT_COUNT; i++) {
        ServoCheck_Print(" ");
        print_u32((uint32_t)(i + 1U));
        ServoCheck_Print("=");
        print_u32((uint32_t)s_cur[i]);
    }
    if (!ARM_HAS_DEMO) {
        ServoCheck_Print(" sw=na");
    } else {
        ServoCheck_Print(s_demo_on ? " sw=on" : " sw=off");
    }
    ServoCheck_Print(s_at_limit ? " LIMIT" : (s_at_target ? " OK" : " .."));
    ServoCheck_Print("\r\n");
}

static void print_help(void)
{
    ServoCheck_Print("arm ready. joints=");
    print_u32((uint32_t)ARM_JOINT_COUNT);
    ServoCheck_Print("  PB6=big PB7=small PB8=demo (TIM4)\r\n");
    ServoCheck_Print("keys: u = hold UP | d = hold DOWN | k = STOP(hold here)\r\n");
    ServoCheck_Print("      m = demo sweep on/off | n = demo center\r\n");
    ServoCheck_Print("      h HOME | 1-3 pick joint | q/e -/+5 deg | ?\r\n");
    if (ARM_JOINT_COUNT < 3U) {
        ServoCheck_Print("NOTE: joints<3 -> item #5 (multi-servo) needs >=3 servos\r\n");
    }
}

/* 单键命令。 ⚠ 与 servo_check.c 的键位（h/p/1~4）有重叠 —— 本固件里
 *    **绝不调用 ServoCheck_PollSerial()**，只用这一套，避免两处抢比较寄存器。 */
static void handle_char(char c)
{
    uint8_t idx;

    if (c >= '1' && c <= '9') {
        idx = (uint8_t)(c - '1');
        if (idx < ARM_JOINT_COUNT) {
            s_sel = idx;
            ServoCheck_Print("-> joint ");
            print_u32((uint32_t)(idx + 1U));
            ServoCheck_Print(" selected\r\n");
        }
        return;
    }

    switch (c) {
        case 'u': case 'U':                 /* 按住向上 */
            Arm_Jog(ARM_DIR_UP);
            ServoCheck_Print("-> UP (send k to stop)\r\n");
            return;

        case 'd': case 'D':                 /* 按住向下 */
            Arm_Jog(ARM_DIR_DOWN);
            ServoCheck_Print("-> DOWN (send k to stop)\r\n");
            return;

        case 'k': case 'K':                 /* 松手停住 */
        case ' ':                           /* 空格也当停止 */
            Arm_Jog(ARM_DIR_STOP);
            ServoCheck_Print("-> STOP (hold here)\r\n");
            return;

        case 'm': case 'M':                 /* 展示舵机开始 / 停止摆动 */
            Arm_DemoSweep(s_demo_on ? 0U : 1U);
            ServoCheck_Print(s_demo_on ? "-> demo sweep ON\r\n" : "-> demo stopped\r\n");
            return;

        case 'n': case 'N':                 /* 展示舵机回中位 */
            Arm_DemoGo(ARM_HOME_DEMO);
            ServoCheck_Print("-> demo center\r\n");
            return;

        case 'q': case 'Q':                 /* 选中关节 -5°（精细标定用） */
            Arm_SetJointTarget(s_sel, clamp_joint(s_sel, (int)s_cur[s_sel] - (int)ARM_KEY_STEP_DEG));
            return;

        case 'e': case 'E':                 /* 选中关节 +5° */
            Arm_SetJointTarget(s_sel, clamp_joint(s_sel, (int)s_cur[s_sel] + (int)ARM_KEY_STEP_DEG));
            return;

        case 'h': case 'H':
            Arm_Home();
            ServoCheck_Print("-> HOME\r\n");
            return;

        case '?':
            print_help();
            Arm_PrintStatus();
            return;

        default:
            return;                     /* 其它字符（含底盘的 w/s/a/b）忽略 */
    }
}

static void poll_serial(void)
{
    uint8_t c;

    if (!s_serial) { return; }
    while (HAL_UART_Receive(&huart1, &c, 1U, 0U) == HAL_OK) {
        handle_char((char)c);
    }
}

/* ===========================================================================
 * 对外接口
 * =========================================================================== */
void Arm_Init(void)
{
    uint8_t i;

    /* 先把底层舵机驱动拉起来：TIM4 三路 50 Hz，启动后永不停止 */
    ServoCheck_Init();

    for (i = 0U; i < ARM_JOINT_MAX; i++) {
        uint8_t home = clamp_joint(i, (int)ARM_HOME[i]);
        s_tgt[i] = home;
        joint_output(i, home);            /* 上电即锁在初始位 */
    }

    s_dir       = (uint8_t)ARM_DIR_STOP;
    /* 默认只让升降组跟上/下 —— 展示舵机不在这个掩码里，这是两路互不牵连的关键 */
    s_mask      = (uint8_t)(ARM_LIFT_MASK & (uint8_t)((1U << ARM_JOINT_COUNT) - 1U));
    s_at_target = 1U;
    s_at_limit  = 0U;
    s_sel       = 0U;
    s_alive     = 0U;

    s_demo_on   = 0U;
    s_demo_dir  = 1;
    s_demo_wait = 0U;

    s_last_tick  = HAL_GetTick();
    s_last_print = s_last_tick;
}

void Arm_EnableSerial(void)
{
    ServoCheck_EnableSerial();            /* 让底层的打印函数生效 */
    s_serial     = 1U;
    s_last_print = HAL_GetTick();
}

void Arm_Jog(Arm_Dir dir)
{
    if ((uint8_t)dir > (uint8_t)ARM_DIR_DOWN) { return; }
    s_dir = (uint8_t)dir;
}

Arm_Dir Arm_GetDir(void)
{
    return (Arm_Dir)s_dir;
}

uint8_t Arm_AtLimit(void)
{
    return s_at_limit;
}

void Arm_SetJogMask(uint8_t mask)
{
    /* 允许把展示舵机临时并进来（逐关节点名核对要单独动它），
     * 但默认值是 ARM_LIFT_MASK，日常升降不会带上它。 */
    s_mask = (uint8_t)(mask & ((1U << ARM_JOINT_COUNT) - 1U));
}

void Arm_DemoSweep(uint8_t on)
{
    if (!ARM_HAS_DEMO) { return; }

    s_demo_on = on ? 1U : 0U;
    if (s_demo_on) {
        s_demo_wait = 0U;
        /* 从当前位置接着摆，避免一开就猛跳到端点 */
        s_demo_dir = (s_cur[ARM_JOINT_DEMO] >= ARM_DEMO_SWEEP_B) ? (int8_t)-1 : (int8_t)1;
        s_tgt[ARM_JOINT_DEMO] = s_cur[ARM_JOINT_DEMO];
    }
}

uint8_t Arm_DemoSweeping(void)
{
    return s_demo_on;
}

void Arm_DemoGo(uint8_t deg)
{
    if (!ARM_HAS_DEMO) { return; }

    s_demo_on = 0U;                                  /* 定位优先于摆动 */
    s_tgt[ARM_JOINT_DEMO] = clamp_joint(ARM_JOINT_DEMO, (int)deg);
}

void Arm_SetJointTarget(uint8_t idx, uint8_t deg)
{
    if (idx >= ARM_JOINT_COUNT) { return; }
    if (ARM_HAS_DEMO && (idx == ARM_JOINT_DEMO)) {
        s_demo_on = 0U;                              /* 单关节定位会打断摆动 */
    } else {
        s_dir = (uint8_t)ARM_DIR_STOP;               /* 绝对目标优先于点动 */
    }
    s_at_limit = 0U;
    s_tgt[idx] = clamp_joint(idx, (int)deg);
}

void Arm_Home(void)
{
    uint8_t i;

    s_dir      = (uint8_t)ARM_DIR_STOP;
    s_at_limit = 0U;
    s_demo_on  = 0U;                                 /* 回初始位时展示舵机也回中位 */
    for (i = 0U; i < ARM_JOINT_COUNT; i++) {
        s_tgt[i] = clamp_joint(i, (int)ARM_HOME[i]);
    }
}

uint8_t Arm_GetJoint(uint8_t idx)
{
    return (idx < ARM_JOINT_MAX) ? s_cur[idx] : 0U;
}

uint8_t Arm_GetTarget(uint8_t idx)
{
    return (idx < ARM_JOINT_MAX) ? s_tgt[idx] : 0U;
}

uint8_t Arm_AtTarget(void)
{
    return s_at_target;
}

uint8_t Arm_AtHome(void)
{
    uint8_t i;

    for (i = 0U; i < ARM_JOINT_COUNT; i++) {
        if (s_cur[i] != clamp_joint(i, (int)ARM_HOME[i])) { return 0U; }
    }
    return 1U;
}

void Arm_Tick20ms(void)
{
    uint8_t i;
    uint8_t moving = 0U;

    /* ---- 情况一：升降组正在点动（等效"按住"） ---- */
    if (s_dir != (uint8_t)ARM_DIR_STOP) {
        int8_t  sgn = (s_dir == (uint8_t)ARM_DIR_UP) ? (int8_t)1 : (int8_t)-1;

        for (i = 0U; i < ARM_JOINT_COUNT; i++) {
            int v;

            if ((s_mask & (uint8_t)(1U << i)) == 0U) {
                continue;                       /* 这一路不参与本次点动 */
            }
            v = (int)s_cur[i]
              + (int)sgn * (int)ARM_UP_SIGN[i] * (int)ARM_JOG_DEG_PER_TICK;
            v = clamp_joint(i, v);
            if (v != (int)s_cur[i]) { moving = 1U; }
            joint_output(i, (uint8_t)v);
            s_tgt[i] = s_cur[i];                /* 点动中没有"待到位目标" */
        }

        s_at_target = 1U;
        s_at_limit  = (moving == 0U) ? 1U : 0U; /* 一步都走不动 = 顶到限位 */
        demo_tick();                            /* 展示舵机照旧走自己的分支 */
        return;
    }

    /* ---- 情况二：停住（等效"松手"）----
     * 先看还有没有未完成的绝对目标（回初始位、单关节标定），有就按同样速度走完；
     * 没有就什么都不做 —— 但 PWM 仍在硬件里跑，舵机保持当前姿态。 */
    for (i = 0U; i < ARM_JOINT_COUNT; i++) {
        if ((s_cur[i] != s_tgt[i]) && (s_mask & (uint8_t)(1U << i)) != 0U) {
            moving = 1U;
        }
    }
    for (i = 0U; i < ARM_JOINT_COUNT; i++) {
        if ((s_mask & (uint8_t)(1U << i)) == 0U) {
            continue;                           /* 展示舵机由 demo_tick 推进 */
        }
        step_toward(i, ARM_JOG_DEG_PER_TICK);
    }

    /* 展示舵机的绝对目标也要算进"是否到位"：否则它在回中位的路上，
     * 升降组已经到齐，wait_arrive() 会提前返回，后面的动作就抢拍了。 */
    if (ARM_HAS_DEMO && !s_demo_on
        && (s_mask & (uint8_t)(1U << ARM_JOINT_DEMO)) == 0U
        && (s_cur[ARM_JOINT_DEMO] != s_tgt[ARM_JOINT_DEMO])) {
        moving = 1U;
    }

    s_at_target = (moving == 0U) ? 1U : 0U;
    s_at_limit  = 0U;

    demo_tick();
}

/* 自管 20 ms 节拍 + 串口轮询。放进 while(1) 里即可。
 * ⚠ 点动与摆动都靠"每 20 ms 走一小步"累积出来，所以这个周期不能随意改；
 *   要改速度请改 ARM_JOG_DEG_PER_TICK，不要改这里。 */
void Arm_Loop(void)
{
    uint32_t now = HAL_GetTick();

    poll_serial();                       /* 串口随时可收，不必等节拍 */

    if ((uint32_t)(now - s_last_tick) < ARM_TICK_MS) {
        return;                          /* 还没到 20 ms，直接回去 */
    }
    s_last_tick = now;

    Arm_Tick20ms();

    if (s_serial && (uint32_t)(now - s_last_print) >= ARM_PRINT_MS) {
        s_last_print = now;
        Arm_PrintStatus();
    }
}
