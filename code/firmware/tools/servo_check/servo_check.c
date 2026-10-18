/**
 ******************************************************************************
 * @file    servo_check.c
 * @brief   舵机自检实现 —— TIM4 四路 50 Hz PWM + 角度映射 + ④/⑤ 演示序列
 *
 *  只依赖 HAL 与 servo_config.h，不依赖底盘任何代码。
 *
 *  ── 两个必须记住的点 ────────────────────────────────────────────
 *  1) **一旦启动 PWM 就不能停**。舵机靠"持续收到脉冲"维持角度，
 *     停掉定时器（或 detach）它就松掉回落 —— ⑤ 的"保持相对静止"立刻失败。
 *     所以本文件全程只用 __HAL_TIM_SET_COMPARE 改脉宽，从不 Stop。
 *  2) **舵机电源不能取自主控板**。MG995 堵转可到 2 A 以上，直接吃板上 5 V
 *     会把稳压拉垮、主控复位。必须独立 5 V 降压（≥3 A）+ 与主控共地 +
 *     电源端并 470~1000 µF 电解。
 ******************************************************************************
 */

#include "main.h"
#include "servo_check.h"
#include "servo_config.h"
#include <string.h>

/* CubeMX 生成的 UART 句柄：点灯/舵机固件里定义在各自的 *_board.c */
extern UART_HandleTypeDef huart1;

/* ---------------------------------------------------------------------------
 * 通道 → 引脚（TIM4 默认映射，无需重映射）
 * ------------------------------------------------------------------------- */
static GPIO_TypeDef *const s_port[SERVO_CH_COUNT] = { GPIOB, GPIOB, GPIOB, GPIOB };
static const uint16_t      s_pin[SERVO_CH_COUNT]  = { SERVO_PIN_CH1, SERVO_PIN_CH2,
                                                      SERVO_PIN_CH3, SERVO_PIN_CH4 };
static const uint32_t      s_ch[SERVO_CH_COUNT]   = { TIM_CHANNEL_1, TIM_CHANNEL_2,
                                                      TIM_CHANNEL_3, TIM_CHANNEL_4 };

/* 演示角（与 servo_config.h 里的宏一一对应） */
static const uint8_t s_demo_deg[SERVO_CH_COUNT] = {
    SERVO_DEMO_DEG_1, SERVO_DEMO_DEG_2, SERVO_DEMO_DEG_3, SERVO_DEMO_DEG_4
};

static TIM_HandleTypeDef s_htim;                       /* TIM4 句柄（本文件私有） */
static uint16_t          s_pulse_us[SERVO_CH_COUNT];   /* 各通道当前脉宽 µs */
static uint8_t           s_serial_ready = 0;           /* UART 是否可用 */
static uint32_t          s_last_print   = 0;
static uint32_t          s_alive        = 0;

/* ---------------------------------------------------------------------------
 * 角度 → 脉宽
 * ------------------------------------------------------------------------- */
static uint16_t angle_to_pulse(uint8_t deg)
{
    if (deg > SERVO_MAX_DEG) {
        deg = (uint8_t)SERVO_MAX_DEG;
    }
    return (uint16_t)(SERVO_PULSE_MIN_US
                      + ((uint32_t)deg * (SERVO_PULSE_MAX_US - SERVO_PULSE_MIN_US))
                            / SERVO_MAX_DEG);
}

/* ---------------------------------------------------------------------------
 * 初始化
 * ------------------------------------------------------------------------- */
void ServoCheck_Init(void)
{
    GPIO_InitTypeDef        gpio   = {0};
    TIM_MasterConfigTypeDef master = {0};
    TIM_OC_InitTypeDef      oc     = {0};
    uint8_t                 i;

    /* ---- 1. GPIO：PB6~PB9 配成复用推挽 ----
     * 底盘固件的 MX_GPIO_Init() 已被排除出本构建，GPIOB 时钟没人开，
     * 所以这里必须自己开。 */
    __HAL_RCC_GPIOB_CLK_ENABLE();

    gpio.Mode  = GPIO_MODE_AF_PP;
    gpio.Pull  = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;   /* 50 Hz 用 LOW 也够；HIGH 让边沿更干净 */
    for (i = 0; i < SERVO_CH_COUNT; i++) {
        gpio.Pin = s_pin[i];
        HAL_GPIO_Init(s_port[i], &gpio);
    }

    /* ---- 2. TIM4 时钟 ----
     * ⚠ 关键：HAL_TIM_PWM_Init() 内部会回调 HAL_TIM_PWM_MspInit()，
     *   而 CubeMX 生成的 stm32f1xx_hal_msp.c 里那份只处理 TIM3
     *   （`if (htim_pwm->Instance == TIM3)`）。TIM4 不会被它使能，
     *   所以这里必须自己开时钟 —— 否则下面每一步都"成功"，
     *   但引脚上**一个脉冲都不会有**，是最难查的一类问题。 */
    __HAL_RCC_TIM4_CLK_ENABLE();

    s_htim.Instance               = TIM4;
    s_htim.Init.Prescaler         = SERVO_PWM_PSC;    /* 71  → 1 MHz（1 µs/count） */
    s_htim.Init.CounterMode       = TIM_COUNTERMODE_UP;
    s_htim.Init.Period            = SERVO_PWM_ARR;    /* 19999 → 20 ms → 50 Hz */
    s_htim.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    s_htim.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    if (HAL_TIM_PWM_Init(&s_htim) != HAL_OK) {
        Error_Handler();
    }

    master.MasterOutputTrigger = TIM_TRGO_RESET;
    master.MasterSlaveMode     = TIM_MASTERSLAVEMODE_DISABLE;
    if (HAL_TIMEx_MasterConfigSynchronization(&s_htim, &master) != HAL_OK) {
        Error_Handler();
    }

    /* ---- 3. 四路通道：先写中位脉宽，再启动 ----
     * 顺序很重要：如果先启动（CCR=0）再改，舵机会先收到一段 0 µs 的无效信号
     * 而"软"一下，随后才被拉到中位 —— 装好摇臂的机构会被拽动。 */
    oc.OCMode     = TIM_OCMODE_PWM1;
    oc.OCPolarity = TIM_OCPOLARITY_HIGH;
    oc.OCFastMode = TIM_OCFAST_DISABLE;
    oc.Pulse      = angle_to_pulse((uint8_t)SERVO_HOME_DEG);

    for (i = 0; i < SERVO_CH_COUNT; i++) {
        if (HAL_TIM_PWM_ConfigChannel(&s_htim, &oc, s_ch[i]) != HAL_OK) {
            Error_Handler();
        }
        s_pulse_us[i] = (uint16_t)oc.Pulse;
        __HAL_TIM_SET_COMPARE(&s_htim, s_ch[i], oc.Pulse);
    }

    /* ---- 4. 启动 PWM。此后**永不停止**（见文件头说明） ---- */
    for (i = 0; i < SERVO_CH_COUNT; i++) {
        if (HAL_TIM_PWM_Start(&s_htim, s_ch[i]) != HAL_OK) {
            Error_Handler();
        }
    }

    s_last_print = HAL_GetTick();
}

/* ---------------------------------------------------------------------------
 * 控制
 * ------------------------------------------------------------------------- */
void ServoCheck_SetPulseUs(uint8_t idx, uint16_t us)
{
    if (idx >= SERVO_COUNT) {
        return;                       /* 只驱动前 SERVO_COUNT 路 */
    }
    if (us < SERVO_PULSE_MIN_US) {
        us = (uint16_t)SERVO_PULSE_MIN_US;
    }
    if (us > SERVO_PULSE_MAX_US) {
        us = (uint16_t)SERVO_PULSE_MAX_US;
    }
    s_pulse_us[idx] = us;
    __HAL_TIM_SET_COMPARE(&s_htim, s_ch[idx], us);
}

void ServoCheck_SetAngle(uint8_t idx, uint8_t deg)
{
    if (idx >= SERVO_COUNT) {
        return;
    }
    ServoCheck_SetPulseUs(idx, angle_to_pulse(deg));
}

void ServoCheck_AllHome(void)
{
    uint8_t i;
    for (i = 0; i < SERVO_COUNT; i++) {
        ServoCheck_SetAngle(i, (uint8_t)SERVO_HOME_DEG);
    }
}

void ServoCheck_AllDemo(void)
{
    uint8_t i;
    for (i = 0; i < SERVO_COUNT; i++) {
        ServoCheck_SetAngle(i, s_demo_deg[i]);
    }
}

void ServoCheck_SetDemo(uint8_t idx)
{
    if (idx >= SERVO_COUNT) {
        return;
    }
    ServoCheck_SetAngle(idx, s_demo_deg[idx]);
}

uint16_t ServoCheck_GetPulseUs(uint8_t idx)
{
    return (idx < SERVO_COUNT) ? s_pulse_us[idx] : 0U;
}

uint8_t ServoCheck_GetAngle(uint8_t idx)
{
    uint32_t p;

    if (idx >= SERVO_COUNT) {
        return 0U;
    }
    p = s_pulse_us[idx];
    if (p <= SERVO_PULSE_MIN_US) {
        return (uint8_t)SERVO_MIN_DEG;
    }
    return (uint8_t)(((p - SERVO_PULSE_MIN_US) * SERVO_MAX_DEG)
                     / (SERVO_PULSE_MAX_US - SERVO_PULSE_MIN_US));
}

/* ---------------------------------------------------------------------------
 * 串口
 * ------------------------------------------------------------------------- */
void ServoCheck_EnableSerial(void)
{
    s_serial_ready = 1;
    s_last_print   = HAL_GetTick();
}

void ServoCheck_Print(const char *s)
{
    if (!s_serial_ready || !s) {
        return;
    }
    HAL_UART_Transmit(&huart1, (uint8_t *)s, (uint16_t)strlen(s), 100);
}

void ServoCheck_PrintU32(uint32_t v)
{
    char    buf[11];      /* 2^32 最多 10 位 + 结尾 */
    uint8_t n = 0;

    if (v == 0U) {
        ServoCheck_Print("0");
        return;
    }
    while (v > 0U && n < (uint8_t)(sizeof(buf) - 1U)) {
        buf[n++] = (char)('0' + (char)(v % 10U));
        v /= 10U;
    }
    while (n > 0U) {                 /* 上面是从低位往高位扒的，逆序发出 */
        char c[2];
        c[0] = buf[--n];
        c[1] = '\0';
        ServoCheck_Print(c);
    }
}

/* 打印一行当前状态：序号 + 角度 + 脉宽，用于核对"指令下发是否真的到位" */
static void print_state(void)
{
    uint8_t i;

    s_alive++;
    ServoCheck_Print("svc #");
    ServoCheck_PrintU32(s_alive);
    for (i = 0; i < SERVO_COUNT; i++) {
        ServoCheck_Print("  ");
        ServoCheck_PrintU32((uint32_t)(i + 1U));
        ServoCheck_Print("=");
        ServoCheck_PrintU32((uint32_t)ServoCheck_GetAngle(i));
        ServoCheck_Print("deg/");
        ServoCheck_PrintU32((uint32_t)ServoCheck_GetPulseUs(i));
        ServoCheck_Print("us");
    }
    ServoCheck_Print("\r\n");
}

void ServoCheck_PollSerial(void)
{
    uint8_t c;

    if (!s_serial_ready) {
        return;
    }
    /* 非阻塞：超时 0，收到就返回 HAL_OK，没收到立刻 HAL_TIMEOUT */
    while (HAL_UART_Receive(&huart1, &c, 1U, 0U) == HAL_OK) {
        if (c == 'h' || c == 'H') {
            ServoCheck_AllHome();
            ServoCheck_Print("-> HOME (all ");
            ServoCheck_PrintU32((uint32_t)SERVO_HOME_DEG);
            ServoCheck_Print(")\r\n");
        } else if (c == 'p' || c == 'P') {
            ServoCheck_AllDemo();
            ServoCheck_Print("-> DEMO pose, holding\r\n");
        } else if (c >= '1' && c <= '4') {
            uint8_t idx = (uint8_t)(c - '1');
            if (idx < SERVO_COUNT) {
                ServoCheck_SetDemo(idx);
                ServoCheck_Print("-> servo ");
                ServoCheck_PrintU32((uint32_t)(idx + 1U));
                ServoCheck_Print(" = ");
                ServoCheck_PrintU32((uint32_t)s_demo_deg[idx]);
                ServoCheck_Print(" deg\r\n");
            }
        }
        /* 其余字符（\r \n 等）忽略 */
    }
}

void ServoCheck_WaitMs(uint32_t ms)
{
    uint32_t t0 = HAL_GetTick();

    if (!ms) {
        return;
    }
    while ((HAL_GetTick() - t0) < ms) {
        ServoCheck_PollSerial();     /* 等待期间照常响应命令 */

        if (s_serial_ready) {
            uint32_t now = HAL_GetTick();
            if ((now - s_last_print) >= SERVO_PRINT_MS) {
                s_last_print = now;
                print_state();
            }
        }
    }
}

/* ---------------------------------------------------------------------------
 * 演示序列：一轮 ④ + ⑤
 * ------------------------------------------------------------------------- */
void ServoCheck_DemoOnce(void)
{
    /* ---- 复位到初始位 ---- */
    ServoCheck_Print("=== reset to HOME ===\r\n");
    ServoCheck_AllHome();
    ServoCheck_WaitMs(SERVO_SETTLE_MS);

    /* ---- ④ 单个舵机转动 ----
     * 只动 1 号，其余保持中位不动 → 画面里能看出"只有一个在动"。 */
    ServoCheck_Print("[#4] single servo (ch1)\r\n");
    ServoCheck_SetDemo(0);
    ServoCheck_WaitMs(SERVO_MOVE_MS);
    ServoCheck_SetAngle(0, (uint8_t)SERVO_HOME_DEG);
    ServoCheck_WaitMs(SERVO_MOVE_MS);

    /* ---- ⑤ 多个舵机同时转到非初始位 ---- */
    ServoCheck_Print("[#5] all servos -> non-home pose\r\n");
    ServoCheck_AllDemo();
    ServoCheck_WaitMs(SERVO_MOVE_MS);

    /* ---- ⑤ 保持非初始姿态 ----
     * 这 SERVO_HOLD_MS 毫秒内**不发任何新指令**，只靠 TIM4 持续输出的
     * 固定脉宽把舵机（及其连杆）锁在当前角度 —— 这就是 ⑤ 要的
     * "非初始状态保持相对静止"。
     * ⚠ 录视频时这一段**不要加速**，否则评委看不出是真的没回落。 */
    ServoCheck_Print("[#5] hold (DO NOT speed up the video)\r\n");
    ServoCheck_WaitMs(SERVO_HOLD_MS);

    /* ---- 回中位，准备下一轮 ---- */
    ServoCheck_Print("=== back to HOME ===\r\n");
    ServoCheck_AllHome();
    ServoCheck_WaitMs(SERVO_SETTLE_MS);
}
