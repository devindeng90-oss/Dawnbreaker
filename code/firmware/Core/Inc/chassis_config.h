/**
 ******************************************************************************
 * @file    chassis_config.h
 * @brief   底盘配置总表 —— 迁移后**只改这一个文件**基本就能跑
 *          数值口径来自 Arduino v6（0~255）换算到 STM32（0~1000）
 ******************************************************************************
 */
#ifndef CHASSIS_CONFIG_H
#define CHASSIS_CONFIG_H

/* ============================================================
 *  一、输入方式（二选一）
 * ============================================================ */
#define CHASSIS_INPUT_UART  1   /* 策略 B：Nano 做 PS2→UART 桥，STM32 收帧（默认，风险最低） */
#define CHASSIS_INPUT_PS2   2   /* 策略 A：STM32 板载 PS2（bit-bang 驱动） */
#ifndef CHASSIS_INPUT_MODE
#define CHASSIS_INPUT_MODE  CHASSIS_INPUT_UART
#endif

/* ============================================================
 *  二、控制方式（按键 / 摇杆）—— 与 Arduino v6 的 INPUT_MODE 对应
 * ============================================================ */
#define CHASSIS_CTRL_KEY    1
#define CHASSIS_CTRL_STICK  2
#ifndef CHASSIS_CTRL_MODE
#define CHASSIS_CTRL_MODE  CHASSIS_CTRL_KEY   /* 录视频用按键，展示全向用摇杆 */
#endif

/* ============================================================
 *  三、驱动芯片
 * ============================================================ */
#define CHASSIS_DRV_L298N   1   /* 每路 = 1 PWM + 2 DIR */
#define CHASSIS_DRV_DRV8833 2   /* 每路 = 1 PWM + 1 DIR，反向取互补占空比 */
#ifndef CHASSIS_DRIVER
#define CHASSIS_DRIVER  CHASSIS_DRV_DRV8833   /* 比赛硬件：DRV8833 */
#endif

/* ============================================================
 *  四、速度标度
 * ============================================================ */
/* 与早期 4 轮麦克纳姆工程的 MECANUM_SPEED_MAX 保持一致 */
#define CHASSIS_SPEED_MAX   1000

/* TIM3 的 ARR，必须与 CubeMX 里 Counter Period 完全一致。
 * 7199 → PWM 10kHz（与早期 4 轮工程同频）。
 * 若想提到 20kHz（DRV8833 是 MOS，高频更顺）：ARR 改成 3599，这里同步改。 */
#define CHASSIS_PWM_ARR     7199U

/* ============================================================
 *  五、速度参数（0 ~ CHASSIS_SPEED_MAX）
 *     换算自 Arduino v6：round(v6值 / 255 * 1000)
 * ============================================================ */
#define CHASSIS_MAX_SPEED     784   /* v6 MAX_PWM       = 200（≈78% 占空比，给 2S 超压的 TT 留余量） */
#define CHASSIS_CRUISE_SPEED  706   /* v6 CRUISE_SPEED  = 180 */
#define CHASSIS_CURVE_SPEED   471   /* v6 CURVE_SPEED   = 120 */
#define CHASSIS_CURVE_W       235   /* v6 CURVE_W       =  60 */
#define CHASSIS_TURN_SPEED    588   /* v6 TURN_SPEED    = 150 */
#define CHASSIS_STRAFE_SPEED  549   /* v6 STRAFE_SPEED  = 140 */

/* ============================================================
 *  六、斜坡步长（每 20ms 控制周期允许变化多少）
 * ============================================================ */
#define CHASSIS_ACCEL_STEP        8   /* v6 ACCEL_STEP       =  2 */
#define CHASSIS_BRAKE_STEP       12   /* v6 BRAKE_STEP       =  3 */
#define CHASSIS_ACCEL_STEP_STICK 27   /* v6 ACCEL_STEP_STICK =  7 */
#define CHASSIS_BRAKE_STEP_STICK 47   /* v6 BRAKE_STEP_STICK = 12 */

/* ============================================================
 *  七、电机校正（千分比，±），TT 马达个体差异导致跑偏时微调
 * ============================================================ */
#define CHASSIS_TRIM_LEFT_PM   0
#define CHASSIS_TRIM_RIGHT_PM  0

/* ============================================================
 *  八、节拍与超时
 * ============================================================ */
#define CHASSIS_CONTROL_MS        20    /* 控制周期 */
#define CHASSIS_PRINT_MS         500    /* 状态打印周期（正式跑可置 SERIAL_PRINT 0 关掉） */
#define CHASSIS_LINK_TIMEOUT_MS  200    /* 多久收不到有效手柄数据就判掉线 → 刹车 */

/* ============================================================
 *  九、摇杆参数（PS2 原始值 0~255，与 v6 完全一致）
 * ============================================================ */
#define CHASSIS_STICK_CENTER  128
#define CHASSIS_STICK_DEAD     20
#define CHASSIS_STICK_INV_VX    1   /* PSS_LY 上推时值变小 → 取反 */
#define CHASSIS_STICK_INV_VY    0
#define CHASSIS_STICK_INV_W     1   /* 右推 = 右转 = w<0 → 取反 */

/* ============================================================
 *  十、开关
 * ============================================================ */
/* 这两个也留出覆盖口：正式跑想关打印/关自校准，不必改本文件，
 * 在构建系统里定义即可（其余开关同样是这个规矩）。 */
#ifndef CHASSIS_SERIAL_PRINT
#define CHASSIS_SERIAL_PRINT   1    /* 1=周期打印状态（需要 USART1）；0=关 */
#endif
#ifndef CHASSIS_STICK_AUTOCAL
#define CHASSIS_STICK_AUTOCAL  1    /* 1=摇杆中点开机自校准（仅摇杆模式） */
#endif

/* ============================================================
 *  十一、轮数
 * ============================================================ */
#define CHASSIS_WHEELS_4  4
#define CHASSIS_WHEELS_2  2
#ifndef CHASSIS_WHEEL_COUNT
#define CHASSIS_WHEEL_COUNT CHASSIS_WHEELS_4
#endif

/* ============================================================
 *  十二、策略 A 的 PS2 引脚
 * ------------------------------------------------------------
 *  ⚠️ 2026-10-17 改脚：原来写的是 PB6~PB9，注释还说"与其它外设无冲突"，
 *     那句话只在**纯底盘、没装机械臂**时成立。装上 TIM4 的三只舵机之后，
 *     PB6/PB7/PB8 全被舵机占了，PS2 再占就必然打起来（同一脚不能既是
 *     PWM 输出又是时钟输出）。PB9 是 TIM4_CH4 的备用位，一并避开。
 *
 *  现用 PB10 / PB11 / PB13 / PB14：
 *     - 四个都空闲（PB10/PB11 原 I2C2、PB13/PB14 原 SPI2_SCK/MISO，
 *       本工程都没用这两个外设，当普通 GPIO 完全没问题）
 *     - 四个都在 GPIOB，ps2_gpio_init() 里的 GPIOB 时钟使能不用改
 *     - PB3/PB4/PA15 是 JTAG 脚，别选
 * ============================================================ */
#define PS2_CLK_PORT  GPIOB
#define PS2_CLK_PIN   GPIO_PIN_10
#define PS2_CMD_PORT  GPIOB
#define PS2_CMD_PIN   GPIO_PIN_11
#define PS2_ATT_PORT  GPIOB
#define PS2_ATT_PIN   GPIO_PIN_13
#define PS2_DAT_PORT  GPIOB
#define PS2_DAT_PIN   GPIO_PIN_14

/* 位时序（µs）。10-17 实测：这台接收器在 8 µs 下才回 0x41/0x5A，
 * 4 µs 读回全 0xFF。所以默认取 8；自检若命中别的值会临时覆盖。 */
#define PS2_DELAY_US     8
/* CMD 电平约定：1 = 与 PS2X_lib 相同（bit=1 时拉低）；0 = 直接输出。
 * 10-17 实测：这台接收器要 0 才对（1 时四组全 0xFF）。 */
#define PS2_CMD_INVERT   0
/* 开机自检：1 = 上电时自动遍历 CMD 极性 × 位时序四组参数，把每组的回读 ID 打出来。
 * 首次接线时打开它，一次烧录就能看清哪组参数能用；定位完改回 0。 */
#ifndef PS2_AUTOSCAN
#define PS2_AUTOSCAN     0
#endif

/* ============================================================
 *  十二·五、DRV8833 的 nSLEEP（SLP）引脚
 * ------------------------------------------------------------
 *  DRV8833 必须 nSLEEP 为高才允许输出，拉低时两个 H 桥全关 → 电机一点都不动。
 *    - 模块板上已把 SLP 上拉到 VCC（很多红色小板如此）→ 改成 0，不占引脚
 *    - 板上 SLP 是独立排针（Arduino 版是靠 D9 拉高的那种）→ 保持 1，
 *      由 PB5 上电拉高（MX_GPIO_Init 已把 PB5 配成输出）
 *  注意：保持 1 时这一根脚就归底盘占用了，别和别的外设撞。
 * ============================================================ */
#ifndef CHASSIS_NSLEEP_ENABLE
#define CHASSIS_NSLEEP_ENABLE  1   /* 1 = 由 PB5 拉高 SLP（板上未自带上拉时用这个） */
#endif
#define CHASSIS_NSLEEP_PORT    GPIOB
#define CHASSIS_NSLEEP_PIN     GPIO_PIN_5

/* ============================================================
 *  十二·六、轮系与运动方式（**固定卡扣安装的麦轮**）
 * ------------------------------------------------------------
 *  机械组已确认：四个 60mm 麦轮用**固定卡扣**装在底盘上，轮子只绕自己
 *  那根固定轴转，**没有任何转向机构**（没有转向节、没有转向舵机、
 *  也没有万向轮）。这不是缺陷，恰恰是麦轮本来的用法。由此推出两条
 *  硬结论，代码必须与它们一致：
 *
 *   1) 改变车头朝向 = **纯速度差**，不是靠"把轮子转过去"。
 *      左转时左侧慢、右侧快；原地转则左右**等值反向**。
 *      这正是 ik_vector() 里的 w 分量：w>0 → 左侧 −w、右侧 +w，
 *      两侧大小相等、符号相反，四轮代数和为 0
 *      → **不产生任何净平移**，车绕自身中心旋转。
 *      所以"轮子不能转向"对转向功能**没有任何影响**。
 *
 *   2) 横向平移（麦轮独有）靠的是**辊子 45° 与速度差的配合**，
 *      同样与轮子能不能转无关。
 *      ⚠ 唯一风险点：卡扣固定，活口只有"装哪一面"。若左右两侧被装成
 *      **同一个朝向**，X 型（左前/右后一组、右前/左后一组）就破了，
 *      横移会退化为"斜走 / 原地打转"。上机后先用台架例程
 *      Chassis_SpeedDiffTest() 逐个方向看一遍再判。
 *
 *  CHASSIS_STRAFE_ENABLE：
 *    1（默认）= 保留麦轮全向能力（前/后/左/右 + 斜行 + 原地转）
 *    0         = **放弃横移**，退化为"前后 + 速度差转向"（履带式）。
 *                若上机发现卡扣装法做不出 X 型，改这一个数即可退回，
 *                不必动运动学也不必动状态机：四轮仍然独立驱动、
 *                仍然靠速度差转向，只是 vy 分量不再进逆解。
 * ============================================================ */
#ifndef CHASSIS_STRAFE_ENABLE
#define CHASSIS_STRAFE_ENABLE  1
#endif

/* ============================================================
 *  十三、编译期断言（参数写错在编译阶段就报错，而不是上机才发现）
 * ============================================================ */
#if (CHASSIS_INPUT_MODE != CHASSIS_INPUT_UART) && (CHASSIS_INPUT_MODE != CHASSIS_INPUT_PS2)
#error "CHASSIS_INPUT_MODE 只能是 CHASSIS_INPUT_UART 或 CHASSIS_INPUT_PS2"
#endif
#if (CHASSIS_CTRL_MODE != CHASSIS_CTRL_KEY) && (CHASSIS_CTRL_MODE != CHASSIS_CTRL_STICK)
#error "CHASSIS_CTRL_MODE 只能是 CHASSIS_CTRL_KEY 或 CHASSIS_CTRL_STICK"
#endif
#if (CHASSIS_DRIVER != CHASSIS_DRV_L298N) && (CHASSIS_DRIVER != CHASSIS_DRV_DRV8833)
#error "CHASSIS_DRIVER 只能是 CHASSIS_DRV_L298N 或 CHASSIS_DRV_DRV8833"
#endif
#if (CHASSIS_WHEEL_COUNT != CHASSIS_WHEELS_2) && (CHASSIS_WHEEL_COUNT != CHASSIS_WHEELS_4)
#error "CHASSIS_WHEEL_COUNT 只能是 2 或 4"
#endif
#if (CHASSIS_STRAFE_ENABLE != 0) && (CHASSIS_STRAFE_ENABLE != 1)
#error "CHASSIS_STRAFE_ENABLE 只能是 0（关横移，退化为差速）或 1（开横移）"
#endif

#if CHASSIS_SERIAL_PRINT && (CHASSIS_INPUT_MODE == CHASSIS_INPUT_PS2)
/* 策略 A 若没有配 USART1，请把 CHASSIS_SERIAL_PRINT 改成 0，否则编译会找不到 huart1 */
#endif

#endif /* CHASSIS_CONFIG_H */
