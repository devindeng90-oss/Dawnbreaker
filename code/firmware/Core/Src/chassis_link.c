/**
 ******************************************************************************
 * @file    chassis_link.c
 * @brief   输入层 —— 策略 B：Nano（跑 PS2）通过 UART 发帧，STM32 收帧解析
 *
 *  帧格式（8 字节）：
 *      [0] 0xA5  帧头
 *      [1] btn   按键位图（PAD_*）
 *      [2] LX    左摇杆 X 原始值
 *      [3] LY    左摇杆 Y 原始值
 *      [4] RX    右摇杆 X 原始值
 *      [5] status bit0: 1=手柄在线，bit1~7 是给上层留的扩展位（见 AUX_*）
 *      [6] chk   = btn ^ LX ^ LY ^ RX ^ status
 *      [7] 0x5A  帧尾
 *
 *  只在 CHASSIS_INPUT_MODE == CHASSIS_INPUT_UART 时参与编译。
 *  波特率由 CubeMX 里 USART1 决定，必须与 Nano 侧 LINK_BAUD 一致（默认 38400）。
 ******************************************************************************
 */

#include "chassis_input.h"

#if CHASSIS_INPUT_MODE == CHASSIS_INPUT_UART

#include <string.h>

extern UART_HandleTypeDef huart1;
#define LINK_HDR   0xA5u
#define LINK_TAIL  0x5Au
#define LINK_LEN   8u

static uint8_t rx_byte;                 /* HAL 接收中断的落脚点 */
/* latest 由中断（HAL_UART_RxCpltCallback）写、主循环读，跨上下文共享，
 * 必须加 volatile：否则 -O2/-O3 下编译器可能把它提到循环外缓存，
 * 主循环永远读不到新帧 → 车被判掉线。 */
static volatile Pad_State_t latest;
static volatile uint8_t fresh = 0;

/* 帧解析状态 */
static uint8_t buf[LINK_LEN];
static uint8_t idx = 0;
static uint8_t collecting = 0;

/* 复位帧解析状态（重新找帧头） */
static void link_reset(void)
{
    idx = 0;
    collecting = 0;
}

static void link_push(uint8_t b)
{
    if (!collecting) {
        if (b == LINK_HDR) {
            idx = 0;
            buf[idx++] = b;
            collecting = 1;
        }
        return;
    }

    if (idx < LINK_LEN) buf[idx++] = b;

    if (idx >= LINK_LEN) {
        uint8_t chk = (uint8_t)(buf[1] ^ buf[2] ^ buf[3] ^ buf[4] ^ buf[5]);
        if (buf[LINK_LEN - 1] == LINK_TAIL && buf[6] == chk) {
            latest.btn    = buf[1];
            latest.lx     = buf[2];
            latest.ly     = buf[3];
            latest.rx     = buf[4];
            latest.online = (uint8_t)((buf[5] & 0x01u) ? 1u : 0u);
            /* status 的 bit1~7 原样搬给上层（机械臂的升降/摆动就走这里）。
             * 右移 1 位让 aux 的 bit0 对上 AUX_ARM_UP，读起来不用记偏移。 */
            latest.aux    = (uint8_t)(buf[5] >> 1);
            fresh = 1;
        }
        /* 无论校验是否通过都复位，重新找帧头 */
        link_reset();
    }
}

/* ---------------------------------------------------------------------------
 * 收字节入口
 * ---------------------------------------------------------------------------
 * HAL_UART_RxCpltCallback 是全局唯一的弱符号，一个工程只能有一份实现。
 * 如果你的工程里已经定义过它（蓝牙、调试口、上位机），就不要用下面自带的那份，
 * 把 CHASSIS_LINK_OWN_RX_CALLBACK 置 0，改在你自己的回调里调 ChassisLink_OnByte()。
 * ------------------------------------------------------------------------- */
#ifndef CHASSIS_LINK_OWN_RX_CALLBACK
#define CHASSIS_LINK_OWN_RX_CALLBACK 1
#endif

void ChassisLink_OnByte(void)
{
    link_push(rx_byte);
    HAL_UART_Receive_IT(&huart1, &rx_byte, 1);   /* 重新武装下一字节 */
}

#if CHASSIS_LINK_OWN_RX_CALLBACK
/* CubeMX 生成的 USART1_IRQHandler 会调 HAL_UART_IRQHandler，
 * 由它回调到这里。 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1) {
        ChassisLink_OnByte();
    }
}
#endif

/* ---------------------------------------------------------------------------
 * 错误恢复 —— 不写这段的话，一次线上毛刺就永久收不到手柄数据
 * ---------------------------------------------------------------------------
 * 出现溢出（ORE）/帧错（FE）/噪声（NE）时，HAL 会把状态置错并**停止**接收，
 * 之后 HAL_UART_Receive_IT 一律返回 HAL_BUSY，接收再也不重启。
 * 后果：手柄链路永久断流 → 底盘按"掉线"处理，车再也不动，只有复位才恢复。
 * 这里清掉错误标志后重新武装接收。
 * ------------------------------------------------------------------------- */
#ifndef CHASSIS_LINK_OWN_ERROR_CALLBACK
#define CHASSIS_LINK_OWN_ERROR_CALLBACK 1
#endif

/* 与 ChassisLink_OnByte() 同理：HAL_UART_ErrorCallback 也是全局唯一弱符号。
 * 你的工程里若已有一份（蓝牙/上位机调试口），把 CHASSIS_LINK_OWN_ERROR_CALLBACK
 * 置 0，改成在你自己的回调里调本函数即可。 */
void ChassisLink_OnError(void)
{
    __HAL_UART_CLEAR_PEFLAG(&huart1);   /* 清 PE/FE/NE/ORE */
    huart1.ErrorCode = HAL_UART_ERROR_NONE;
    link_reset();
    HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
}

#if CHASSIS_LINK_OWN_ERROR_CALLBACK
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1) {
        ChassisLink_OnError();
    }
}
#endif

void ChassisInput_Init(void)
{
    /* 逐个赋值而不是 memset：memset 的形参是 void*，会丢掉 volatile 限定
     * （编译告警 -Wdiscarded-qualifiers），而 latest 需要保持 volatile。 */
    latest.btn    = 0;
    latest.lx     = CHASSIS_STICK_CENTER;
    latest.ly     = CHASSIS_STICK_CENTER;
    latest.rx     = CHASSIS_STICK_CENTER;
    latest.online = 0;
    latest.aux    = 0;
    link_reset();
    fresh = 0;

    HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
}

uint8_t ChassisInput_Read(Pad_State_t *out)
{
    if (!out) return 0;
    *out = latest;
    if (fresh) {
        fresh = 0;
        return 1;
    }
    return 0;
}

#else
/* 本文件在其它输入模式下为空，加一个 typedef 避免空编译单元 */
typedef int chassis_link_unused_t;
#endif /* CHASSIS_INPUT_MODE == CHASSIS_INPUT_UART */
