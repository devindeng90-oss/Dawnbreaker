/**
 ******************************************************************************
 * @file    chassis_ps2.c
 * @brief   输入层 —— 策略 A：STM32 板载 PS2 手柄（bit-bang 驱动）
 *
 *  引脚（见 chassis_config.h，默认 PB10/PB11/PB13/PB14）：
 *      CLK = PB10  CMD = PB11  ATT = PB13  DAT = PB14
 *
 *  为什么不是 PB6~PB9：那四根脚原本是留给策略 A 的，但装上 TIM4 的三只
 *  舵机（PB6/PB7/PB8）之后就撞了。PS2 是软件模拟时序，引脚可以随便挪，
 *  所以挪到同样属于 GPIOB 的空闲脚上，不用加任何外部桥接板。
 *
 *  协议要点：
 *    - 每次通讯：ATT 拉低 → 依次收发 9 个字节 → ATT 拉高
 *    - 时钟由主机（STM32）产生，手柄跟随，所以主机侧有点抖动也能跑
 *    - 上电须先发"配置序列"把柄设成模拟模式，否则 Analog() 只有 0/255
 *
 *  ⚠️ 读不到数据（ID 字节不是 0x41/0x73/0x79）时按顺序调：
 *       1) PS2_DELAY_US 4 → 6 → 8 → 2
 *       2) PS2_CMD_INVERT 1 → 0
 *       3) 确认 DAT 线上有 10k 上拉（可用内部上拉，但外部更稳）
 *       4) 确认手柄供电 3.3V、共地
 *
 *  只在 CHASSIS_INPUT_MODE == CHASSIS_INPUT_PS2 时参与编译。
 ******************************************************************************
 */

#include "chassis_input.h"

#if CHASSIS_INPUT_MODE == CHASSIS_INPUT_PS2

#include <stdio.h>   /* snprintf（仅调试打印用） */

/* ------------------------------------------------------------------ */
/* DWT 微秒延时（STM32F103 的 SysTick 精度不够，DWT 内核周期计数更准） */
/* ------------------------------------------------------------------ */
static uint32_t s_cyc_per_us = 72;

static void dwt_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    s_cyc_per_us = SystemCoreClock / 1000000u;
    if (s_cyc_per_us == 0) s_cyc_per_us = 72;
}

static inline void delay_us(uint32_t us)
{
    uint32_t start = DWT->CYCCNT;
    uint32_t ticks = us * s_cyc_per_us;
    while ((DWT->CYCCNT - start) < ticks) { /* busy wait */ }
}

/* ------------------------------------------------------------------ */
/* 引脚操作                                                            */
/* ------------------------------------------------------------------ */
static inline void clk_w(uint8_t v) { HAL_GPIO_WritePin(PS2_CLK_PORT, PS2_CLK_PIN, v ? GPIO_PIN_SET : GPIO_PIN_RESET); }
static inline void cmd_w(uint8_t v) { HAL_GPIO_WritePin(PS2_CMD_PORT, PS2_CMD_PIN, v ? GPIO_PIN_SET : GPIO_PIN_RESET); }
static inline void att_w(uint8_t v) { HAL_GPIO_WritePin(PS2_ATT_PORT, PS2_ATT_PIN, v ? GPIO_PIN_SET : GPIO_PIN_RESET); }
static inline uint8_t dat_r(void)   { return (HAL_GPIO_ReadPin(PS2_DAT_PORT, PS2_DAT_PIN) == GPIO_PIN_SET) ? 1u : 0u; }

/* 运行时可改的两个参数：平时就取编译期宏，PS2_AUTOSCAN 自检时会临时改写。
 * 用变量而不是宏，是为了让自检能一次遍历四组组合，不必反复编译烧录。 */
static uint32_t s_delay_us   = PS2_DELAY_US;
static uint8_t  s_use_invert = PS2_CMD_INVERT;

/* ------------------------------------------------------------------ */
/* 诊断面板（仅 PS2_AUTOSCAN=1 时存在）                                 */
/* ------------------------------------------------------------------ */
/* 为什么要把这些量放进 RAM 而不是只打串口：
 * 现场经常没有 CH340，只有 ST-Link。串口打印是"程序愿意告诉你的"，
 * RAM 里的原始字节是"通信真实发生的"，后者更能定案。
 * 用 volatile，避免被优化掉，也保证是真实写入的值。            */
#if PS2_AUTOSCAN
volatile uint8_t  ps2_dbg_scan_id[4];    /* 自检四组的回读 ID */
volatile uint8_t  ps2_dbg_scan_ack[4];   /* 自检四组的回读 ACK */
volatile uint8_t  ps2_dbg_scan_hit;      /* 命中第几组(1~4)，0 = 四组全失败 */
volatile uint8_t  ps2_dbg_dat_idle;      /* 不拉 CS 时 DAT 的空闲电平，0xFF 正常 */
volatile uint8_t  ps2_dbg_init_rx[9];    /* 初始化配置序列最后一次原始回读 */
volatile uint8_t  ps2_dbg_rx[9];         /* 运行期最近一次原始回读 */
volatile uint32_t ps2_dbg_frames;        /* 运行期交换次数 */
volatile uint32_t ps2_dbg_valid;         /* 其中判定为有效帧的次数 */
#endif

/* ------------------------------------------------------------------ */
/* 底层：一个字节的收发（与 PS2X_lib 的 _gamepad_shiftinout 同构）      */
/* ------------------------------------------------------------------ */
static uint8_t shift_byte(uint8_t tx)
{
    uint8_t rx = 0;
    uint8_t i;

    for (i = 0; i < 8; i++) {
        uint8_t bit = (uint8_t)((tx >> i) & 0x01u);
        if (s_use_invert) {
            cmd_w((uint8_t)(!bit));  /* 与 PS2X_lib 一致：bit=1 时拉低 */
        } else {
            cmd_w(bit);
        }
        clk_w(0);
        delay_us(s_delay_us);
        clk_w(1);
        if (dat_r()) rx |= (uint8_t)(1u << i);   /* 上升沿采样 */
        delay_us(s_delay_us);
    }

    /* 字节之间的保持位 */
    delay_us(s_delay_us * 2U);
    return rx;
}

static void transact(const uint8_t *tx, uint8_t *rx, uint8_t len)
{
    uint8_t i;
    att_w(0);
    delay_us(s_delay_us);
    for (i = 0; i < len; i++) {
        rx[i] = shift_byte(tx[i]);
        delay_us(s_delay_us);
    }
    att_w(1);
    delay_us(s_delay_us * 8U);     /* 帧间间隔 */
}

static void ps2_gpio_init(void)
{
    GPIO_InitTypeDef g = {0};

    __HAL_RCC_GPIOB_CLK_ENABLE();

    /* CLK / CMD / ATT：推挽输出，空闲高。
     * 速度必须用 LOW（2 MHz）：PS2 的时钟只有 125 kHz，LOW 完全够用；
     * 用 HIGH（50 MHz）时边沿太陡，在 20 cm 的杜邦线上会振铃并串到
     * 相邻的 DAT 线上，接收器采样可能错 —— 现象就是读回一片 0xFF。 */
    g.Mode  = GPIO_MODE_OUTPUT_PP;
    g.Pull  = GPIO_PULLUP;
    g.Speed = GPIO_SPEED_FREQ_LOW;

    g.Pin = PS2_CLK_PIN; HAL_GPIO_Init(PS2_CLK_PORT, &g);
    g.Pin = PS2_CMD_PIN; HAL_GPIO_Init(PS2_CMD_PORT, &g);
    g.Pin = PS2_ATT_PIN; HAL_GPIO_Init(PS2_ATT_PORT, &g);

    /* DAT：输入 + 上拉（手柄是开漏输出，必须有上拉） */
    g.Mode = GPIO_MODE_INPUT;
    g.Pull = GPIO_PULLUP;
    g.Pin  = PS2_DAT_PIN;
    HAL_GPIO_Init(PS2_DAT_PORT, &g);

    att_w(1); clk_w(1); cmd_w(1);
}

#if PS2_AUTOSCAN
/* ------------------------------------------------------------------ */
/* 板载 LED（PC13，低电平点亮）当作"脱机指示器"                          */
/* ------------------------------------------------------------------ */
/* 现场常常既没有串口也没有调试器，改完线只能干等下一次读数。           */
/* 用板子上本来就有的这颗灯报状态，就能把"必须连电脑"这个依赖去掉：     */
/*   自检没通过 → 1 Hz 慢闪，一眼看出四根线没通                        */
/*   自检通过   → 常亮                                                */
static void led_init(void)
{
    GPIO_InitTypeDef g = {0};
    __HAL_RCC_GPIOC_CLK_ENABLE();
    g.Pin   = GPIO_PIN_13;
    g.Mode  = GPIO_MODE_OUTPUT_PP;
    g.Pull  = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;   /* PC13 驱动能力弱，别用高速档 */
    HAL_GPIO_Init(GPIOC, &g);
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);   /* 先熄灭 */
}

static void led_set(uint8_t on)
{
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, on ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

static uint16_t s_led_cnt = 0;
#endif

/* ------------------------------------------------------------------ */
/* 开机自检（PS2_AUTOSCAN=1 时才有）：遍历 极性 × 时序 四组参数        */
/* ------------------------------------------------------------------ */
#if PS2_AUTOSCAN
static void ps2_dbg(const char *s, int n)
{
    extern UART_HandleTypeDef huart1;
    if (n > 0) HAL_UART_Transmit(&huart1, (uint8_t *)s, (uint16_t)n, 200);
}

static void ps2_autoscan(void)
{
    static const uint32_t delays[2] = { 4u, 8u };
    uint8_t tx[9] = { 0x01, 0x42, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };
    uint8_t rx[9];
    char line[96];
    uint8_t inv, di, ok = 0, k, idle = 0;
    uint8_t  hit_inv   = PS2_CMD_INVERT;
    uint32_t hit_delay = PS2_DELAY_US;
    int n;

    n = snprintf(line, sizeof(line), "--- PS2 autoscan ---\r\n");
    ps2_dbg(line, n);

    /* 先量 DAT 的空闲电平：不拉 CS 时这根线应被上拉拉成高，全 1 才正常。
     * 全 0 说明 DAT 被拉死在低（短路到地、接错脚、或接到 GND）。
     * 这一步能把"线物理不通"和"参数不对"当场分开。 */
    att_w(1); clk_w(1); cmd_w(1);
    for (k = 0; k < 8u; k++) {
        idle = (uint8_t)((idle << 1) | dat_r());
        delay_us(20);
    }
    n = snprintf(line, sizeof(line), "DAT idle=0x%02X  %s\r\n", (unsigned)idle,
                 (idle == 0xFFu) ? "OK 线上有上拉" : "异常 00=DAT被拉死 其它=有干扰");
    ps2_dbg(line, n);
    ps2_dbg_dat_idle = idle;

    for (inv = 0; inv <= 1u; inv++) {
        for (di = 0; di < 2u; di++) {
            uint8_t slot = (uint8_t)(inv * 2u + di);
            s_use_invert = inv;
            s_delay_us   = delays[di];
            rx[1] = 0; rx[2] = 0;
            transact(tx, rx, 9);
            ps2_dbg_scan_id[slot]  = rx[1];
            ps2_dbg_scan_ack[slot] = rx[2];
            n = snprintf(line, sizeof(line), "inv=%u d=%lu id=0x%02X ack=0x%02X %s\r\n",
                         (unsigned)inv, (unsigned long)delays[di],
                         (unsigned)rx[1], (unsigned)rx[2],
                         ((rx[1] == 0x41u) || (rx[1] == 0x73u) || (rx[1] == 0x79u)) ? "OK" : "");
            ps2_dbg(line, n);
            if (!ok && ((rx[1] == 0x41u) || (rx[1] == 0x73u) || (rx[1] == 0x79u))) {
                ok = 1;
                ps2_dbg_scan_hit = (uint8_t)(slot + 1u);
                /* 只记到临时变量里，不要直接写 s_use_invert/s_delay_us。
                 * 因为循环还要继续测后面几组，每次迭代开头都会重设这两个量，
                 * 直接写会被下一轮覆盖 —— 那正是"命中了却用错参数"的原因。 */
                hit_inv   = inv;
                hit_delay = delays[di];
            }
        }
    }

    if (ok) {
        /* 循环结束后再恢复命中的那组：每次迭代开头都会重设这两个量，
         * 直接写在命中分支里会被下一轮覆盖 —— 那正是"命中了却用错参数"的原因。 */
        s_use_invert = hit_inv;
        s_delay_us   = hit_delay;
        n = snprintf(line, sizeof(line), "=> 采用 inv=%u d=%lu\r\n",
                     (unsigned)hit_inv, (unsigned long)hit_delay);
    } else {
        n = snprintf(line, sizeof(line),
                     "=> 四组全失败：查 DAT/CMD 是否反、CS/CLK、共地、VDD 3.3V\r\n");
        s_use_invert = PS2_CMD_INVERT;
        s_delay_us   = PS2_DELAY_US;
    }
    ps2_dbg(line, n);
}
#endif /* PS2_AUTOSCAN */

/* ------------------------------------------------------------------ */
/* 对外接口                                                            */
/* ------------------------------------------------------------------ */
void ChassisInput_Init(void)
{
    uint8_t tx[9], rx[9];
    uint8_t i;

    ps2_gpio_init();
#if PS2_AUTOSCAN
    led_init();
#endif
    dwt_init();
    delay_us(200);

#if PS2_AUTOSCAN
    /* 先扫出可用的极性与时序，后面三步配置序列就用这组参数 */
    ps2_autoscan();
    delay_us(1000);
#endif

    /* 1) 进入配置模式 */
    tx[0] = 0x01; tx[1] = 0x43; tx[2] = 0x00; tx[3] = 0x01; tx[4] = 0x00;
    for (i = 5; i < 9; i++) tx[i] = 0x00;
    transact(tx, rx, 9);
    delay_us(500);

    /* 2) 设为模拟模式 */
    tx[0] = 0x01; tx[1] = 0x44; tx[2] = 0x00; tx[3] = 0x01; tx[4] = 0x03;
    tx[5] = 0x00; tx[6] = 0x00; tx[7] = 0x00; tx[8] = 0x00;
    transact(tx, rx, 9);
    delay_us(500);

    /* 3) 退出配置（同时启用模拟） */
    tx[0] = 0x01; tx[1] = 0x43; tx[2] = 0x00; tx[3] = 0x00;
    tx[4] = 0x5A; tx[5] = 0x5A; tx[6] = 0x5A; tx[7] = 0x5A; tx[8] = 0x5A;
    transact(tx, rx, 9);
    delay_us(500);

#if CHASSIS_SERIAL_PRINT
    /* 探针：把读回来的 ID 打出来。正常应是 0x41 / 0x73 / 0x79 */
    {
        extern UART_HandleTypeDef huart1;
        char msg[48];
        int n = snprintf(msg, sizeof(msg), "PS2 id=0x%02X mode=0x%02X\r\n",
                         (unsigned)rx[1], (unsigned)rx[2]);
        if (n > 0) HAL_UART_Transmit(&huart1, (uint8_t *)msg, (uint16_t)n, 100);
    }
#endif

#if PS2_AUTOSCAN
    /* 留下配置序列最后一次的原始回读，供无串口时用 ST-Link 读 */
    {
        uint8_t k;
        for (k = 0; k < 9u; k++) ps2_dbg_init_rx[k] = rx[k];
    }
#endif
}

uint8_t ChassisInput_Read(Pad_State_t *out)
{
    uint8_t tx[9] = { 0x01, 0x42, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };
    uint8_t rx[9];

    if (!out) return 0;

    transact(tx, rx, 9);

#if PS2_AUTOSCAN
    /* 原始字节原样留档：这是判断"线通不通"最硬的证据 */
    {
        uint8_t k;
        for (k = 0; k < 9u; k++) ps2_dbg_rx[k] = rx[k];
        ps2_dbg_frames++;
    }
#endif

    /* 有效判定：ID 不是 0xFF 且第 3 字节是 0x5A */
    if (rx[1] != 0xFF && rx[2] == 0x5A) {
        uint8_t b1 = rx[3];      /* 按钮低字节 */
        uint8_t b2 = rx[4];      /* 按钮高字节 */
        uint8_t btn = 0;
        uint8_t aux = 0;

        /* ⚠ PS2 的按键字节是**低电平有效**：某一位为 0 表示该键被按下，
         * 全部松开时整个字节是 0xFF（b1 与 b2 都是）。
         * 所以这里必须取反再判断。写成 `if (b1 & 0x10)` 就反了 —— 空闲时
         * 七个键会被同时判成"按下"，底盘每周期都收到一个互相矛盾的方向组合，
         * 表现是四轮输出恒定且毫无规律，而机械臂则一直以为 △ 按着。
         * 2026-10-17 实测 s_pad.btn=0x7F（全键按下）、aux=0x01 就是这么来的。 */
        if (!(b1 & 0x10u)) btn |= PAD_UP;      /* UP    */
        if (!(b1 & 0x40u)) btn |= PAD_DOWN;    /* DOWN  */
        if (!(b1 & 0x80u)) btn |= PAD_LEFT;    /* LEFT  */
        if (!(b1 & 0x20u)) btn |= PAD_RIGHT;   /* RIGHT */
        if (!(b2 & 0x04u)) btn |= PAD_L1;
        if (!(b2 & 0x08u)) btn |= PAD_R1;
        if (!(b2 & 0x02u)) btn |= PAD_R2;      /* 急停 */

        /* 机械臂：△ 上 / × 下 / □ 摆动开关。同样低电平有效。
         * 用与串口帧完全相同的 AUX_* 位，上层（vehicle_arm.c）不需要知道
         * 手柄是接在这块板子上、还是接在桥接板上。 */
        if (!(b2 & 0x10u)) aux |= AUX_ARM_UP;     /* TRIANGLE */
        if (!(b2 & 0x40u)) aux |= AUX_ARM_DOWN;   /* CROSS    */
        if (!(b2 & 0x80u)) aux |= AUX_ARM_DEMO;   /* SQUARE   */

        out->btn    = btn;
        out->lx     = rx[7];    /* PSS_LX */
        out->ly     = rx[8];    /* PSS_LY */
        out->rx     = rx[5];    /* PSS_RX */
        out->online = 1;
        out->aux    = aux;

#if PS2_AUTOSCAN
        ps2_dbg_valid++;
#endif
    } else {
        out->online = 0;
        out->aux    = 0;
    }

#if PS2_AUTOSCAN
    /* 板载灯报状态：慢闪 = 自检四组全失败（线没通）；常亮 = 自检命中 */
    s_led_cnt++;
    if (ps2_dbg_scan_hit == 0u) {
        led_set((uint8_t)((s_led_cnt % 50u) < 25u));   /* 每 1 s 亮灭一轮 */
    } else {
        led_set(1);
    }
#endif

    return 1;   /* 状态已更新（表示"本周期已尝试读取"） */
}

#else
/* 本文件在其它输入模式下为空，加一个 typedef 避免空编译单元 */
typedef int chassis_ps2_unused_t;
#endif /* CHASSIS_INPUT_MODE == CHASSIS_INPUT_PS2 */
