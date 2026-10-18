/**
 ******************************************************************************
 * @file    servo_config.h
 * @brief   舵机自检 —— 全部可调项集中在这一个文件
 *
 *  用途：基础功能 ④（单舵机转动）/ ⑤（≥3 舵机转到非初始位并保持静止）。
 *        独立成一个最小固件，只做舵机，不带底盘逻辑。
 *
 *  ── 为什么另起一个定时器，不挂到 TIM3 ──────────────────────────
 *  STM32 上「一个定时器 = 一个计数器 + 多个比较通道」，所有通道**共用 ARR**，
 *  也就是说 **PWM 频率是定时器级属性，不是通道级属性**。
 *  电机要 10 kHz（TIM3，ARR=7199），舵机要 50 Hz（20 ms）。
 *  塞进同一个定时器只能二选一：要么电机抖、要么舵机根本不动。
 *  所以舵机单独占一个定时器（本文件用 TIM4）。
 *
 *  ── 为什么选 TIM4 / PB6~PB9 ────────────────────────────────────
 *  TIM4 的 CH1~CH4 默认就映射在 PB6 / PB7 / PB8 / PB9，**不需要任何重映射**，
 *  而且要绕开底盘已占用的脚：
 *    电机 PWM  PA6 PA7 PB0 PB1   （TIM3）
 *    电机 DIR  PA0 PA2 PA4 PB12
 *    nSLEEP    PB5
 *    串口      PA9 PA10       SWD  PA13 PA14      HSE  PD0 PD1
 *  PB6~PB9 一个都不碰，互不干扰。
 *
 *  ⚠ 备选方案（当前未启用）：TIM2 全重映射到 PA15/PB3/PB10/PB11。
 *    注意 HAL 的 __HAL_AFIO_REMAP_TIM2_ENABLE() 写的是 **partial remap 1**，
 *    落到 CH3=PA2 / CH4=PA3 —— 那正是电机方向脚，照样冲突；
 *    真要全重映射必须直接写 AFIO->MAPR，代价大于收益，故不用。
 ******************************************************************************
 */
#ifndef SERVO_CONFIG_H
#define SERVO_CONFIG_H

/* ============================================================
 *  一、舵机数量
 * ============================================================ */
/* ⑤ 要求「同一台机器人至少 3 个舵机」；TIM4 一共 4 路，所以 3~4 都支持。
 * 想在 3 个与 4 个之间切换：编译时加 -DSERVO_COUNT=4 即可（见 README）。 */
#ifndef SERVO_COUNT
#define SERVO_COUNT  3
#endif

/* TIM4 固定 4 个通道（CH1~CH4 = PB6~PB9），与 SERVO_COUNT 无关 */
#define SERVO_CH_COUNT  4

/* ============================================================
 *  二、引脚（TIM4 默认映射，无需重映射）
 * ============================================================ */
/*   CH1 = PB6   CH2 = PB7   CH3 = PB8   CH4 = PB9
 *  信号线只有一根（橙色/黄色那根），另一端接舵机：
 *    舵机棕线(Brown) → GND （必须与主控共地！）
 *    舵机红线/中线(Red) → **独立 5V 降压模块输出**，绝不能接板上 5V/3.3V
 *    舵机橙线(Orange) → 本表引脚
 */
#define SERVO_GPIO_PORT   GPIOB
#define SERVO_PIN_CH1     GPIO_PIN_6
#define SERVO_PIN_CH2     GPIO_PIN_7
#define SERVO_PIN_CH3     GPIO_PIN_8
#define SERVO_PIN_CH4     GPIO_PIN_9

/* ============================================================
 *  三、PWM 时序：50 Hz / 1 µs 分辨率
 * ============================================================ */
/*  TIM4 挂在 APB1 上，APB1 分频为 2，所以 **定时器计数时钟 = 2 × 36 = 72 MHz**。
 *      PSC = 71        → 72 MHz / 72 = 1 MHz → 计数一次 = 1 µs
 *      ARR = 19999     → 20000 次 = 20 000 µs = 20 ms → 50 Hz
 *  于是 CCR 的数值**直接就是脉宽微秒数**，不用再换算，改角度时也不会算错。 */
#define SERVO_TIMER_CLK_HZ   72000000U
#define SERVO_PWM_HZ         50U
#define SERVO_PWM_PSC        71U
#define SERVO_PWM_ARR        19999U

/* ============================================================
 *  四、角度 ↔ 脉宽
 * ============================================================ */
/*  MG995 / SG90 常用范围：0.5 ms ~ 2.5 ms 对应 0° ~ 180°。
 *  不同舵机略有差异（有的只有 1~2 ms / 0~180°，或 0.5~2.4 ms），
 *  若发现某个舵机在两端"顶死"或转不满，把 MIN/MAX 收窄即可。 */
#define SERVO_PULSE_MIN_US   500U    /* 对应   0° */
#define SERVO_PULSE_MAX_US   2500U   /* 对应 180° */
#define SERVO_MIN_DEG        0U
#define SERVO_MAX_DEG        180U
#define SERVO_HOME_DEG       90U     /* 初始位：中位 */

/* ============================================================
 *  五、演示角度（④ 与 ⑤ 用）
 * ============================================================ */
/* ⚠ ⑤ 的硬条件是「非初始状态保持相对静止」——
 *    所以每个演示角都**必须 ≠ 90°**，否则等于没动，评委看不出。
 *    这里四个角互不相同，多舵机同时动作时画面上一眼能看出各自到位。 */
#define SERVO_DEMO_DEG_1     30U
#define SERVO_DEMO_DEG_2     150U
#define SERVO_DEMO_DEG_3     60U
#define SERVO_DEMO_DEG_4     120U

/* ============================================================
 *  六、节拍
 * ============================================================ */
#define SERVO_SETTLE_MS      800U    /* 复位到中位后等待到位 */
#define SERVO_MOVE_MS        1200U   /* 单次动作后等待到位（别调太小） */
#define SERVO_HOLD_MS        5000U   /* ⑤ 保持静止时长 —— 录视频这段不要加速 */
#define SERVO_PRINT_MS       1000U   /* 串口状态打印周期 */

/* ============================================================
 *  七、串口（与底盘工程同参数，串口助手不用改）
 * ============================================================ */
#define SERVO_UART_BAUD      38400U

/* ============================================================
 *  八、测试模式（见 main_servo_check.c 开头那张表）
 * ============================================================ */
#define SERVO_MODE_DEFAULT   3U      /* 默认跑模式 3 */

/* ============================================================
 *  九、编译期自检 —— 把"改错参数"挡在烧录之前
 * ============================================================ */
_Static_assert(SERVO_COUNT >= 3U && SERVO_COUNT <= SERVO_CH_COUNT,
               "SERVO_COUNT 必须为 3~4：⑤ 要求至少 3 个，TIM4 最多 4 路");

_Static_assert(SERVO_PULSE_MIN_US < SERVO_PULSE_MAX_US,
               "SERVO_PULSE_MIN_US 必须小于 SERVO_PULSE_MAX_US");

_Static_assert(SERVO_HOME_DEG >= SERVO_MIN_DEG && SERVO_HOME_DEG <= SERVO_MAX_DEG,
               "SERVO_HOME_DEG 必须落在 [SERVO_MIN_DEG, SERVO_MAX_DEG] 内");

/* ⑤ 的演示角必须是非初始位 */
_Static_assert(SERVO_DEMO_DEG_1 != SERVO_HOME_DEG, "演示角不能等于初始位（那样等于没动）");
_Static_assert(SERVO_DEMO_DEG_2 != SERVO_HOME_DEG, "演示角不能等于初始位（那样等于没动）");
_Static_assert(SERVO_DEMO_DEG_3 != SERVO_HOME_DEG, "演示角不能等于初始位（那样等于没动）");
_Static_assert(SERVO_DEMO_DEG_4 != SERVO_HOME_DEG, "演示角不能等于初始位（那样等于没动）");

/* 分频/重装值必须真的凑出 50 Hz —— 否则舵机会抖或不动，而且很难查 */
_Static_assert((SERVO_PWM_PSC + 1U) * (SERVO_PWM_ARR + 1U) * SERVO_PWM_HZ
                   == SERVO_TIMER_CLK_HZ,
               "PSC/ARR 与 50 Hz 不自洽：检查 SERVO_TIMER_CLK_HZ / PSC / ARR");

#endif /* SERVO_CONFIG_H */
