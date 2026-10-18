/**
 ******************************************************************************
 * @file    main_arm_check.c
 * @brief   机械臂自检专用 main —— 只在 ARM_CHECK_BUILD 构建里参与编译
 *
 *  编译方式（与底盘固件、点灯自检、舵机自检四者互不干扰）：
 *      cmake -S . -B build-arm -G Ninja ^
 *            -DCMAKE_TOOLCHAIN_FILE=cmake/gcc-arm-none-eabi.cmake ^
 *            -DARM_CHECK_BUILD=ON -DARM_TEST_MODE=3 -DCMAKE_BUILD_TYPE=Debug
 *      cmake --build build-arm
 *  产物：build-arm/ROBOT-COMPETITION.elf
 *
 *  ── 机构与分工 ─────────────────────────────────────────────────
 *      #0 大臂（PB6，SG90）┐
 *      #1 小臂（PB7，SG90）┴─ 升降组：一起抬、一起放，Arm_Jog(UP/DOWN/STOP)
 *      #2 展示（PB8，SG90）  ── 独立摆动，Arm_DemoSweep / Arm_DemoGo
 *
 *  升降只有三种动作：向上、向下、停止。代码里对应 Arm_Jog(UP/DOWN/STOP)，
 *  语义就是"按住走、松手停、停在哪儿就保持哪儿"。
 *  展示舵机不参与升降，它只做自己的摆动，是独立的第二套控制。
 *
 *  ⚠ 三只都是 SG90，堵转扭矩只有约 1.8 kg·cm（4.8 V）。
 *    臂的自重若超过这个力矩，表现为"按上了但抬不起来"或"抬起来了慢慢往下掉"，
 *    这两种现象都不是代码问题 —— 先按 arm_config.h 顶部那三条去减载
 *    （缩短/减重/加弹簧助力）。
 *
 *  下面每个模式下看到的升降动作，都是靠"延时长按 + 松手"拼出来的。
 *
 *  ── 测试模式表 ─────────────────────────────────────────────────
 *   模式  做什么                                  看到什么                   对应
 *   ───────────────────────────────────────────────────────────────────────────
 *    1    只让大臂上/下往复                        只有 1 个舵机在动           ④
 *    2    三路都到非初始位后**停住保持**（录像用）  三个都在非初始位并静止       ⑤ ★
 *    3    自动循环：④→⑤→展示摆动→升降往复，带串口  完整一轮                    ④⑤ ★默认
 *    4    逐个点名 1→2→3 各自上/下扫一段          一次只有一个关节动          接线核对
 *    5    升降往复 + 展示舵机同时摆动              臂在升降、摇臂在摆          演示镜头
 *   ─────────────────────────────────────────────────────────────
 *  改模式：改下面 ARM_TEST_MODE 再编一次（或加 -DARM_TEST_MODE=x）。
 *
 *  串口键（除模式 4 外都可用，38400 8N1）：
 *      u = 按住向上     d = 按住向下     k = 松手停住（保持当前姿态）
 *      m = 展示摆动开关  n = 展示回中位
 *      h = 回初始位     1/2/3 = 选关节   q/e = 选中关节 ∓5°     ? = 帮助
 *
 *  ── 判读表 ─────────────────────────────────────────────────────
 *   现象                          结论 / 下一步
 *   ──────────────────────────────────────────────────────────────
 *   一个关节都不动                 舵机电源没接 / 没共地 / 独立 5V 被拉垮
 *   只有部分关节动                 信号线没插到 PB6~PB7 → 用模式 4 逐个定位
 *   按"上"时一条杆上去一条下来      某一路舵机装反了 → 改 arm_config.h 的
 *                                 ARM_*_UP_SIGN（不是改限位）
 *   升降时展示舵机也跟着动          掩码没生效 → 检查 s_mask 是否被 Arm_SetJogMask 改回 MASK_ALL
 *   展示舵机不摆                   m 键没开 / 关节数 < 3
 *   某个关节"转不满"或吱吱顶死      该型号脉宽窗口不对 → 调 ARM_*_PULSE_MIN/MAX
 *   动作发抖、一截一截抽           供电电流不足（独立 5V 需 ≥3 A + 470~1000 µF）
 *   松手后回落                     PWM 被停了。本代码不停 PWM → 查是否烧错固件
 *   串口一个字没有                 共地 / TX-RX 接反 / 波特率不是 38400
 *
 *  ⚠ 上电前务必记住：程序一启动就会把所有关节驱动到 arm_config.h 里的 HOME 角度。
 *    装摇臂之前先把机构摆在能安全走到 HOME 的位置（否则一通电就甩）。
 ******************************************************************************
 */

#ifdef ARM_CHECK_BUILD

#include "main.h"
#include "arm.h"
#include "arm_config.h"
#include "servo_check.h"    /* 只用它的 Print / PrintU32 做串口输出 */

#ifndef ARM_TEST_MODE
#define ARM_TEST_MODE   3U      /* 默认跑模式 3 */
#endif

/* ---- 由 servo_check_board.c 提供 ---- */
void SystemClock_Config(void);
void MX_USART1_UART_Init(void);

/* 全部关节（含展示舵机）—— 只用于"逐关节点名"，正常升降一律用 MASK_LIFT */
#define MASK_ALL    ((uint8_t)((1U << ARM_JOINT_COUNT) - 1U))
/* 升降组：大臂 + 小臂。展示舵机不在这个掩码里，所以不会被带着升降。 */
#define MASK_LIFT   ((uint8_t)(ARM_LIFT_MASK & MASK_ALL))
#define MASK_ONE(i) ((uint8_t)(1U << (i)))

/* ===========================================================================
 * 演示用的小工具
 * =========================================================================== */

/* 下面几个小工具是跨模式共用的，但不同模式下用到的组合不一样
 * （比如模式 1 用不到 wait_arrive、模式 4 用不到 print_banner）。
 * 写成 static inline 是为了让"本模式没用到的那个"不产生 -Wunused-function 告警，
 * 而不是每个模式各自复制一份。 */

/* 等 ms 毫秒，期间照常推进控制（不占用 HAL_Delay 的硬阻塞） */
static inline void wait_ms(uint32_t ms)
{
    uint32_t t0 = HAL_GetTick();

    while ((HAL_GetTick() - t0) < ms) {
        Arm_Loop();
    }
}

/* 模拟"按住"：按 dir 走 ms 毫秒，然后松手停住。 */
static inline void jog_ms(Arm_Dir dir, uint32_t ms)
{
    Arm_Jog(dir);
    wait_ms(ms);
    Arm_Jog(ARM_DIR_STOP);
}

/* 等一段绝对目标（回初始位、展示舵机定位、单关节标定）走完 + 机构稳定。
 * ⚠ 开头必须先跨过一个 20 ms 节拍：Arm_Loop() 是门控的，
 *   不等够一拍就读 Arm_AtTarget()，会读到**上一次**的残留值（可能是 1），
 *   于是"以为已经到位"，指令根本没执行 —— 这是本文件最容易踩的坑。 */
static inline void wait_arrive(void)
{
    uint32_t t0 = HAL_GetTick();

    wait_ms((uint32_t)ARM_TICK_MS + 2U);
    while (!Arm_AtTarget() && (HAL_GetTick() - t0) < ARM_MOVE_TIMEOUT_MS) {
        Arm_Loop();
    }
    wait_ms(ARM_SETTLE_MS);
}

/* 把展示舵机摆到指定角并停住（⑤ 录像靠它把第 3 路钉在非初始位） */
static inline void demo_hold(uint8_t deg)
{
    if (!ARM_HAS_DEMO) {
        return;
    }
    Arm_DemoGo(deg);
    wait_arrive();      /* Arm_AtTarget() 已经把展示舵机的绝对目标算进去了 */
}

static inline void print_banner(const char *tag)
{
    ServoCheck_Print("\r\n=== ");
    ServoCheck_Print(tag);
    ServoCheck_Print(" | joints=");
    ServoCheck_PrintU32((uint32_t)ARM_JOINT_COUNT);
    ServoCheck_Print(" jog=");
    ServoCheck_PrintU32((uint32_t)ARM_JOG_DEG_PER_TICK);
    ServoCheck_Print("deg/20ms ===\r\n");
}

/* ===========================================================================
 * 三路同时停在非初始位 —— ⑤ 的那一段
 * ---------------------------------------------------------------------------
 * 升降组抬到明显偏离初始位的高度（松手停住），展示舵机摆到 ARM_DEMO_HOLD_DEG
 * （也远离中位 90），然后**不再发任何指令**。
 * 这期间 TIM4 的 PWM 由硬件持续输出，三个舵机都锁在各自姿态 ——
 * 画面里三个都在非初始位、都不动，就是手册要求的"多舵机非初始位保持"。
 * =========================================================================== */
static inline void hold_all_off_home(void)
{
    demo_hold(ARM_DEMO_HOLD_DEG);                 /* 第 3 路先摆到位 */
    Arm_SetJogMask(MASK_LIFT);
    jog_ms(ARM_DIR_UP, ARM_DEMO_HOLD_UP_MS);      /* 升降组抬起来，松手停住 */
    wait_ms(ARM_SETTLE_MS);
}

int main(void)
{
    HAL_Init();
    SystemClock_Config();

#if ARM_TEST_MODE == 1
    /* =======================================================================
     * 模式 1：④ 单舵机转动
     * 只让大臂"按住上 → 松手 → 按住下 → 松手"，其余两路全程不动。
     * 画面里"只有一个舵机在动"就是 ④ 要的。
     * ======================================================================= */
    Arm_Init();
    Arm_SetJogMask(MASK_ONE(ARM_JOINT_SHOULDER));
    wait_ms(ARM_SETTLE_MS);

    while (1) {
        jog_ms(ARM_DIR_UP,   ARM_DEMO_HOLD_UP_MS);   /* 按住向上 */
        wait_ms(ARM_PAUSE_MS);                       /* 松手停住 */
        jog_ms(ARM_DIR_DOWN, ARM_DEMO_HOLD_UP_MS);   /* 按住向下 */
        wait_ms(ARM_PAUSE_MS);
    }

#elif ARM_TEST_MODE == 2
    /* =======================================================================
     * 模式 2：⑤ 非初始位持续保持（纯录像模式）
     * 三路都走到非初始位（升降组抬起 + 展示舵机摆到 40°），然后一直停住。
     *
     * ⚠ 录这一段时**不要加速**，否则评委看不出是真的没回落。
     * ⚠ 关节数 < 3 时手册的"舵机多项"不成立（要求 ≥3 个舵机），
     *   串口会明确打出来，别把它当成已完成项去交。
     * ======================================================================= */
    Arm_Init();
    MX_USART1_UART_Init();
    Arm_EnableSerial();             /* ⚠ 必须在 UART 初始化之后 */
    print_banner("arm check mode 2: 3 joints hold off-home");
    if (ARM_JOINT_COUNT < 3U) {
        ServoCheck_Print("WARN: joints<3 -> item #5 needs >=3 servos\r\n");
    }
    hold_all_off_home();
    ServoCheck_Print("3 joints at non-home, holding (DO NOT speed up the video)\r\n");

    while (1) {
        Arm_Loop();     /* PWM 在硬件里跑，这里只是为了保持串口状态输出 */
    }

#elif ARM_TEST_MODE == 4
    /* =======================================================================
     * 模式 4：逐个点名（接线与方向核对用）
     * 1→2→3 依次把当前关节"按住上、按住下"，其余关节保持不动。
     * 哪个关节没动 / 方向反了，一眼定位到具体是哪一路。
     * ⚠ 第 3 路是展示舵机，它带的是小摇臂，单路核对时动作幅度同样受限位保护。
     * ⚠ 单关节大幅动作可能与相邻杆件干涉，请在无遮挡（或拆下负载）时用。
     * ======================================================================= */
    Arm_Init();          /* 本模式不接串口：Arm_EnableSerial() 不能在没初始化 USART1 时调用 */
    wait_ms(ARM_SETTLE_MS);

    while (1) {
        uint8_t i;

        for (i = 0U; i < ARM_JOINT_COUNT; i++) {
            Arm_SetJogMask(MASK_ONE(i));
            jog_ms(ARM_DIR_UP,   ARM_DEMO_HOLD_UP_MS);
            wait_ms(ARM_PAUSE_MS);
            jog_ms(ARM_DIR_DOWN, ARM_DEMO_HOLD_UP_MS);
            wait_ms(ARM_PAUSE_MS);
            Arm_Home();
            wait_arrive();
        }
        Arm_SetJogMask(MASK_LIFT);
    }

#elif ARM_TEST_MODE == 5
    /* =======================================================================
     * 模式 5：升降往复 + 展示舵机同时摆动（演示镜头）
     * 升降组按住上 → 松手 → 按住下 → 松手，同时展示舵机一直来回摆。
     * 两套控制并行跑，画面里"臂在升降、小摇臂在摆"，最能说明这是两路独立控制。
     * ======================================================================= */
    Arm_Init();
    MX_USART1_UART_Init();
    Arm_EnableSerial();             /* ⚠ 必须在 UART 初始化之后 */
    print_banner("arm check mode 5: lift + demo sweep");
    Arm_SetJogMask(MASK_LIFT);
    Arm_DemoSweep(1);               /* 展示舵机开始摆，与升降互不牵连 */
    wait_ms(ARM_SETTLE_MS);

    while (1) {
        jog_ms(ARM_DIR_UP,   ARM_DEMO_HOLD_UP_MS);   /* 按住抬起来 */
        wait_ms(ARM_PAUSE_MS);                       /* 停住 */
        jog_ms(ARM_DIR_DOWN, ARM_DEMO_HOLD_UP_MS);   /* 按住放下去 */
        wait_ms(ARM_PAUSE_MS);
    }

#else
    /* =======================================================================
     * 模式 3（默认）：完整演示循环 + 串口
     * 回位 → ④单舵机上/下 → ⑤三路保持 → 展示摆动 → 升降往复两轮 → 回位。
     * ======================================================================= */
    {
        uint8_t k;

        Arm_Init();
        MX_USART1_UART_Init();
        Arm_EnableSerial();                 /* 必须在 UART 初始化之后 */

        print_banner("arm check ready");
        ServoCheck_Print("keys: u/d = hold UP/DOWN | k = STOP | m = demo sweep\r\n");
        ServoCheck_Print("      n = demo center | h = HOME | ? = help\r\n");
        if (ARM_JOINT_COUNT < 3U) {
            ServoCheck_Print("WARN: joints<3 -> item #5 needs >=3 servos\r\n");
        }

        Arm_Home();
        wait_arrive();

        while (1) {
            /* ---- ④ 单舵机转动（只动大臂） ---- */
            ServoCheck_Print("[#4] single joint (big arm) up / down\r\n");
            Arm_SetJogMask(MASK_ONE(ARM_JOINT_SHOULDER));
            jog_ms(ARM_DIR_UP,   ARM_DEMO_HOLD_UP_MS);
            wait_ms(ARM_PAUSE_MS);
            jog_ms(ARM_DIR_DOWN, ARM_DEMO_HOLD_UP_MS);
            wait_ms(ARM_PAUSE_MS);

            /* ---- ⑤ 三路都到非初始位并保持 ----
             * 松手后不再发任何指令，靠 TIM4 持续输出的固定脉宽锁住姿态。 */
            ServoCheck_Print("[#5] 3 joints -> non-home, then hold still\r\n");
            hold_all_off_home();
            wait_ms(ARM_HOLD_MS);

            /* ---- 展示舵机单独摆动（说明第 3 路是独立的一路控制） ---- */
            ServoCheck_Print("[demo] demo servo sweeping\r\n");
            Arm_Home();
            wait_arrive();
            Arm_DemoSweep(1);
            wait_ms(ARM_PAUSE_MS);
            Arm_DemoSweep(0);
            wait_ms(ARM_SETTLE_MS);

            /* ---- 升降往复两轮 ---- */
            ServoCheck_Print("[demo] lift up / down\r\n");
            Arm_SetJogMask(MASK_LIFT);
            for (k = 0U; k < 2U; k++) {
                jog_ms(ARM_DIR_UP,   ARM_DEMO_HOLD_UP_MS);
                wait_ms(ARM_PAUSE_MS);
                jog_ms(ARM_DIR_DOWN, ARM_DEMO_HOLD_UP_MS);
                wait_ms(ARM_PAUSE_MS);
            }

            Arm_Home();
            wait_arrive();
        }
    }
#endif
}

#endif /* ARM_CHECK_BUILD */
