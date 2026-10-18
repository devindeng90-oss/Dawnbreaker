/**
 ******************************************************************************
 * @file    led_check.c
 * @brief   点灯自检实现 —— 只依赖 HAL，不依赖底盘任何代码
 *
 *  这段代码本身出了问题，最坏结果也只是"灯不亮 / 串口没字"，不会伤硬件：
 *  只操作 PC13（板载 LED）与 USART1（PA9/PA10），
 *  不碰 TIM3、不碰方向脚、不碰 PB5(nSLEEP)、不碰任何动力相关的东西。
 ******************************************************************************
 */

#include "main.h"
#include "led_check.h"
#include "led_config.h"
#include <string.h>

/* 定义在 led_check_board.c（点灯固件）或 Core/Src/main.c（底盘固件） */
void MX_USART1_UART_Init(void);

/* CubeMX 生成的 UART 句柄。点灯固件里它定义在 led_check_board.c
 * （底盘固件里则定义在 Core/Src/main.c）。 */
extern UART_HandleTypeDef huart1;

/* LED 的软件状态：1 = 亮。低电平点亮时，写引脚要取反。 */
static uint8_t s_led_on = 0;
static uint32_t s_last_blink = 0;

/* 把"逻辑亮/灭"翻译成实际引脚电平 */
static void led_write_pin(uint8_t on)
{
#if LED_ACTIVE_LOW
    HAL_GPIO_WritePin(LED_GPIO_PORT, LED_GPIO_PIN,
                      on ? GPIO_PIN_RESET : GPIO_PIN_SET);
#else
    HAL_GPIO_WritePin(LED_GPIO_PORT, LED_GPIO_PIN,
                      on ? GPIO_PIN_SET : GPIO_PIN_RESET);
#endif
}

void LedCheck_On(void)
{
    s_led_on = 1;
    led_write_pin(1);
}

void LedCheck_Off(void)
{
    s_led_on = 0;
    led_write_pin(0);
}

void LedCheck_Toggle(void)
{
    if (s_led_on) LedCheck_Off();
    else          LedCheck_On();
}

uint8_t LedCheck_IsOn(void)
{
    return s_led_on;
}

void LedCheck_Print(const char *s)
{
    if (!s) return;
    HAL_UART_Transmit(&huart1, (uint8_t *)s, (uint16_t)strlen(s), 100);
}

void LedCheck_PrintU32(uint32_t v)
{
    char    buf[11];      /* 2^32 = 4294967296，最多 10 位 + 结尾 */
    uint8_t n = 0;

    if (v == 0U) {
        LedCheck_Print("0");
        return;
    }
    while (v > 0U && n < (uint8_t)(sizeof(buf) - 1U)) {
        buf[n++] = (char)('0' + (char)(v % 10U));
        v /= 10U;
    }
    while (n > 0U) {      /* 逆序发出（上面是从低位往高位扒的） */
        char c[2];
        c[0] = buf[--n];
        c[1] = '\0';
        LedCheck_Print(c);
    }
}

void LedCheck_Init(void)
{
    GPIO_InitTypeDef gpio = {0};

    /* ---- 1. LED 引脚 ---- */
    LED_CLK_ENABLE();
    gpio.Pin   = LED_GPIO_PIN;
    gpio.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio.Pull  = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(LED_GPIO_PORT, &gpio);

    /* 先熄灭，避免上电瞬间闪一下后面分不清 */
    LedCheck_Off();

    /* ---- 2. 串口 ----
     * 直接调 MX_USART1_UART_Init()（定义在 led_check_board.c）；
     * 它内部的 HAL_UART_Init() 会自动回调 CubeMX 生成的 HAL_UART_MspInit()，
     * 把 PA9/PA10 配成复用推挽。
     * 点灯固件**不调用** main.c 里的 MX_GPIO_Init()，所以不存在
     * "GPIO 把串口脚误配成输出"的顺序问题 —— 那组方向脚这里根本不动。 */
    MX_USART1_UART_Init();

    s_last_blink = HAL_GetTick();
}

void LedCheck_Loop(void)
{
    uint32_t now = HAL_GetTick();

    /* 心跳灯：每 LED_BLINK_MS 翻转一次。
     * 用的是 HAL_GetTick() 而非 HAL_Delay()，不阻塞主循环 —— 
     * 这样后面想在这个循环里加别的东西（读串口、看引脚）都不用改结构。 */
    if ((now - s_last_blink) >= LED_BLINK_MS) {
        s_last_blink = now;
        LedCheck_Toggle();
    }
}
