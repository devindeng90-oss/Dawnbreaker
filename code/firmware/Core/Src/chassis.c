/**
 ******************************************************************************
 * @file    chassis.c
 * @brief   STM32F103 四轮麦轮底盘控制 —— Arduino v6 的迁移版实现
 *
 *  与 v6 的对应关系（每一层都能对上）：
 *    v6 readInputs()   →  read_inputs()      （由 chassis_link.c / chassis_ps2.c 供数据）
 *    v6 decideState()  →  decide_state()
 *    v6 ikVector()     →  ik_vector()
 *    v6 rampToward()   →  ramp_toward()
 *    v6 outputAll()    →  output_all()
 *    v6 writeMotor()   →  motor_set()
 *    v6 brakeAll()     →  Chassis_BrakeAll()
 *    v6 controlTick()  →  control_tick()
 *    v6 loop()         →  Chassis_Loop()
 *
 *  ⚠ 轮系前提（机械组确认）：60mm 麦轮为**固定卡扣**安装，轮子只绕
 *    固定轴转、**没有任何转向机构** → 车头朝向只会由 w 造成的左右
 *    速度差改变。代码里不存在"转向轮"这一概念，也不需要它。
 ******************************************************************************
 */

#include "chassis.h"
#include "chassis_input.h"

#include <string.h>
#include <stdio.h>

/* ---------------------------------------------------------------------------
 * CubeMX 生成的句柄。两种生成方式都能链上：
 *   1) 勾了 per-peripheral .c/.h → htim3 在 tim.c，extern 声明在 tim.h
 *   2) 没勾                        → htim3 在 main.c
 * 这里再 extern 一次不冲突（与早期 4 轮麦克纳姆工程的做法一致）。
 * ------------------------------------------------------------------------- */
extern TIM_HandleTypeDef htim3;
#if CHASSIS_SERIAL_PRINT
extern UART_HandleTypeDef huart1;
#endif

/* ============================================================================
 *  一、引脚映射表
 * ----------------------------------------------------------------------------
 *  与早期 4 轮麦克纳姆工程的 motor_map[] 一致；某轮实际转向反了，把 invert 改 1。
 *    DRV8833（比赛硬件）：d1 = nDIR 方向脚，d2 = **不接的那根脚**
 *                         （L298N 时代的第二个 IN 脚，留着只为归档，实际悬空）
 *    L298N              ：d1 = IN1，d2 = IN2
 *  物理接线只用到 d1：FL=PA0 / FR=PA2 / RL=PA4 / RR=PB12
 * ========================================================================== */
typedef struct {
    GPIO_TypeDef *d1_port;
    uint16_t      d1_pin;
    GPIO_TypeDef *d2_port;
    uint16_t      d2_pin;
    uint32_t      ch;        /* TIM3 通道 */
    uint8_t       invert;    /* 0=正常 1=反向 */
} Motor_Map_t;

static Motor_Map_t motor_map[4] = {
    /* FL 左前 */ { GPIOA, GPIO_PIN_0,  GPIOA, GPIO_PIN_1,  TIM_CHANNEL_1, 0 },
    /* FR 右前 */ { GPIOA, GPIO_PIN_2,  GPIOA, GPIO_PIN_3,  TIM_CHANNEL_2, 0 },
    /* RL 左后 */ { GPIOA, GPIO_PIN_4,  GPIOA, GPIO_PIN_5,  TIM_CHANNEL_3, 0 },
    /* RR 右后 */ { GPIOB, GPIO_PIN_12, GPIOB, GPIO_PIN_13, TIM_CHANNEL_4, 0 },
};

#if CHASSIS_WHEEL_COUNT == CHASSIS_WHEELS_4
  #define MOTOR_N 4
#else
  #define MOTOR_N 2
#endif

/* 摇杆三轴下标（共用一个中点表） */
#define AXIS_LX 0
#define AXIS_LY 1
#define AXIS_RX 2

/* 按键模式斜坡步长 / 摇杆模式斜坡步长（编译期选定） */
#if CHASSIS_CTRL_MODE == CHASSIS_CTRL_STICK
  #define RAMP_ACCEL CHASSIS_ACCEL_STEP_STICK
  #define RAMP_BRAKE CHASSIS_BRAKE_STEP_STICK
#else
  #define RAMP_ACCEL CHASSIS_ACCEL_STEP
  #define RAMP_BRAKE CHASSIS_BRAKE_STEP
#endif

/* ============================================================================
 *  二、运行期状态
 * ========================================================================== */
static Chassis_State s_state = CH_IDLE;
static int16_t s_current[MOTOR_N];
static int16_t s_target [MOTOR_N];

/* 跑偏补偿（千分比）左右分开存成运行期变量，供 Chassis_SetTrim() 现场调整。
 * 不把 CHASSIS_TRIM_*_PM 直接写进三元表达式：两个宏同为 0 时，
 * "? 0 : 0" 会被静态分析判成恒等表达式（Clang-Tidy 报 identical true and
 * false expressions）；而且宏是编译期常量，改一次要重编一次。存成变量后
 * 两个问题一起解决，且默认值与原来完全一致。 */
static int16_t s_trim_pm[2] = { CHASSIS_TRIM_LEFT_PM, CHASSIS_TRIM_RIGHT_PM };

static uint32_t s_last_control = 0;
static uint32_t s_last_print   = 0;
static uint32_t s_last_frame   = 0;

/* 输入缓存 */
static Pad_State_t s_pad;
static uint8_t s_have_pad = 0;      /* 是否曾取到过一帧 */

static uint8_t in_up, in_down, in_left, in_right, in_stop, in_sl, in_sr;
static uint8_t last_stop_key = 0;
static uint8_t estop_armed   = 0;   /* 急停两步解锁：先松手，再操作 */
static uint32_t s_boot_ms    = 0;   /* 上电时刻，用于屏蔽初始化瞬间的乱码按键 */

#if CHASSIS_CTRL_MODE == CHASSIS_CTRL_STICK
static int16_t stick_vx = 0, stick_vy = 0, stick_w = 0;
static uint8_t s_center[3] = {
    CHASSIS_STICK_CENTER, CHASSIS_STICK_CENTER, CHASSIS_STICK_CENTER
};
#endif

/* ============================================================================
 *  三、工具函数（对应 v6 的 clampPwm / trimScale / rampToward / isLeftSide）
 * ========================================================================== */
static int16_t clamp_speed(int32_t v)
{
    if (v >  CHASSIS_SPEED_MAX) return  CHASSIS_SPEED_MAX;
    if (v < -CHASSIS_SPEED_MAX) return -CHASSIS_SPEED_MAX;
    return (int16_t)v;
}

/* 按千分比缩放（电机校正） */
static int16_t trim_scale(int16_t v, int16_t pm)
{
    if (pm == 0) return v;
    return (int16_t)((int32_t)v * (1000 + pm) / 1000);
}

/* 离开 0 用加速步长，靠近 0 用减速步长 → 正反转必然经过 0，天然软换向 */
static int16_t ramp_toward(int16_t cur, int16_t tgt, int16_t acc, int16_t brk)
{
    if (cur < tgt) {
        cur = (int16_t)(cur + ((cur < 0) ? brk : acc));
        if (cur > tgt) cur = tgt;
    } else if (cur > tgt) {
        cur = (int16_t)(cur - ((cur > 0) ? brk : acc));
        if (cur < tgt) cur = tgt;
    }
    return cur;
}

static uint8_t is_left(uint8_t i)
{
#if CHASSIS_WHEEL_COUNT == CHASSIS_WHEELS_4
    return (uint8_t)((i == 0) || (i == 2));   /* FL, RL */
#else
    return (uint8_t)(i == 0);
#endif
}

#if CHASSIS_CTRL_MODE == CHASSIS_CTRL_STICK
/* 摇杆原始值(0~255) → 带符号速度：
 * 去中点 → 去死区 → 按该方向实际可用半程线性映射到 ±limit（与 v6 完全一致） */
static int16_t stick_axis(uint8_t raw, int16_t limit, uint8_t invert, uint8_t idx)
{
    int16_t c    = (int16_t)s_center[idx];
    int16_t disp = (int16_t)raw - c;
    int16_t d    = invert ? (int16_t)(-disp) : disp;
    int16_t ad   = (d < 0) ? (int16_t)(-d) : d;

    if (ad <= CHASSIS_STICK_DEAD) return 0;

    int16_t span = (disp > 0) ? (int16_t)(255 - c) : c;
    if (span <= CHASSIS_STICK_DEAD + 1) span = 127;   /* 兜底，防除零 */

    int32_t out = (int32_t)(ad - CHASSIS_STICK_DEAD) * limit
                / (int32_t)(span - CHASSIS_STICK_DEAD);
    if (out > limit) out = limit;

    return (int16_t)((d < 0) ? -out : out);
}
#endif

/* ============================================================================
 *  四、输出层（唯一写入口）—— 对应 v6 的 writeMotor()
 * ========================================================================== */
static void motor_set(uint8_t i, int16_t speed)
{
    Motor_Map_t *m = &motor_map[i];
    int16_t s = m->invert ? (int16_t)(-speed) : speed;

    s = clamp_speed(s);

    uint16_t mag  = (uint16_t)((s >= 0) ? s : -s);
    uint16_t duty = (uint16_t)((uint32_t)mag * (CHASSIS_PWM_ARR + 1U) / CHASSIS_SPEED_MAX);

#if CHASSIS_DRIVER == CHASSIS_DRV_L298N
    /* ---- L298N：方向脚 + EN(PWM) ---- */
    HAL_GPIO_WritePin(m->d1_port, m->d1_pin, (s >= 0) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(m->d2_port, m->d2_pin, (s >= 0) ? GPIO_PIN_RESET : GPIO_PIN_SET);
    __HAL_TIM_SET_COMPARE(&htim3, m->ch, duty);
#else
    /* ---- DRV8833：1 PWM + 1 DIR，反向取互补占空比 ----
     *   前进：DIR=0, PWM=D        → 平均电压 +D
     *   后退：DIR=1, PWM=ARR+1-|v| → 平均电压 -|v|
     *   停止：DIR=0, PWM=0        → 双低，滑行 */
    if (s > 0) {
        HAL_GPIO_WritePin(m->d1_port, m->d1_pin, GPIO_PIN_RESET);
        __HAL_TIM_SET_COMPARE(&htim3, m->ch, duty);
    } else if (s < 0) {
        HAL_GPIO_WritePin(m->d1_port, m->d1_pin, GPIO_PIN_SET);
        __HAL_TIM_SET_COMPARE(&htim3, m->ch, (CHASSIS_PWM_ARR + 1U) - duty);
    } else {
        HAL_GPIO_WritePin(m->d1_port, m->d1_pin, GPIO_PIN_RESET);
        __HAL_TIM_SET_COMPARE(&htim3, m->ch, 0);
    }
#endif
}

/* 主动刹车：急停与上电默认用 —— 对应 v6 的 brakeAll() */
void Chassis_BrakeAll(void)
{
    uint8_t i;
    for (i = 0; i < MOTOR_N; i++) {
        Motor_Map_t *m = &motor_map[i];
#if CHASSIS_DRIVER == CHASSIS_DRV_L298N
        HAL_GPIO_WritePin(m->d1_port, m->d1_pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(m->d2_port, m->d2_pin, GPIO_PIN_SET);
        __HAL_TIM_SET_COMPARE(&htim3, m->ch, CHASSIS_PWM_ARR + 1U);   /* EN 全开 */
#else
        /* DIR=1 + PWM=100% → 两个输入同高 = 动态刹车 */
        HAL_GPIO_WritePin(m->d1_port, m->d1_pin, GPIO_PIN_SET);
        __HAL_TIM_SET_COMPARE(&htim3, m->ch, CHASSIS_PWM_ARR + 1U);
#endif
    }
}

/* 等比归一化：任一路超限就**整体**等比缩小，保持合成方向不变。
 * （若改成"只把超限那一路截断"，会把转弯掰直、把斜行扭歪 —— 所以必须整体缩。） */
static void normalize_equal(int16_t m[MOTOR_N])
{
    int16_t peak = 0;
    uint8_t i;

    for (i = 0; i < MOTOR_N; i++) {
        int16_t a = (m[i] < 0) ? (int16_t)(-m[i]) : m[i];
        if (a > peak) peak = a;
    }

    if (peak > CHASSIS_MAX_SPEED) {
        for (i = 0; i < MOTOR_N; i++) {
            m[i] = (int16_t)((int32_t)m[i] * CHASSIS_MAX_SPEED / peak);
        }
    }
}

/* 归一化 → 校正 → 输出（对应 v6 的 outputAll） */
static void output_all(const int16_t val[MOTOR_N])
{
    int16_t m[MOTOR_N];
    uint8_t i;

    for (i = 0; i < MOTOR_N; i++) m[i] = val[i];

    /* 兜底：主控制路径已在斜坡【之前】归一化过，这里再算一次是防御性写法；
     * 峰值本就 ≤ 上限时不做任何缩放，零额外开销。 */
    normalize_equal(m);

    for (i = 0; i < MOTOR_N; i++) {
        /* s_trim_pm[0] = 左侧，[1] = 右侧；is_left() 只返回 0/1，
         * 这里显式写成 "? 0 : 1" 是为了让下标含义一眼可见。 */
        int16_t pm = is_left(i) ? s_trim_pm[0] : s_trim_pm[1];
        motor_set(i, trim_scale(m[i], pm));
    }
}

/* ============================================================================
 *  五、运动学：意图 (vx, vy, w) → 各轮目标
 * ----------------------------------------------------------------------------
 *  口径与 Arduino v6 统一（重要！）：
 *    vx : 前进为正
 *    vy : **向右**为正      ← 注意 STM32 旧代码是用"向左为正"，二者相反
 *    w  : 逆时针（左转）为正
 *
 *  ⚠ 轮系前提（机械组已确认）：60mm 麦轮是**固定卡扣**安装，
 *    轮子只绕固定轴转，**没有任何转向机构**。所以：
 *      · 车头朝向的改变 100% 来自 w 造成的**左右速度差**，不存在
 *        "把轮子转过去"这一步 —— 这就是"轮子不能转向"却不影响转向
 *        功能的原因；
 *      · 横向平移靠辊子 45° + 速度差，同样与转向无关。
 *    下面四个式子里，w 的地位和 vx / vy 完全并列，本质就是"左右轮
 *    叠加一个大小相等、方向相反的速度"。
 * ========================================================================== */
static void ik_vector(int16_t vx, int16_t vy, int16_t w, int16_t out[MOTOR_N])
{
#if CHASSIS_WHEEL_COUNT == CHASSIS_WHEELS_4
 #if CHASSIS_STRAFE_ENABLE
    /* 麦轮全向：vy 参与逆解（左前/右后同号、右前/左后同号 = X 型辊子） */
    out[0] = (int16_t)(vx - vy - w);   /* FL */
    out[1] = (int16_t)(vx + vy + w);   /* FR */
    out[2] = (int16_t)(vx + vy - w);   /* RL */
    out[3] = (int16_t)(vx - vy + w);   /* RR */
 #else
    /* 关横移（卡扣装法做不出 X 型时的退路）：左右两侧各自同速，
     * 左 = vx − w、右 = vx + w。
     * 注意 w 依旧是"左右速度差" → **转向能力一字未减**，
     * 少掉的只有 vy 的平移自由度（履带式）。 */
    (void)vy;
    out[0] = (int16_t)(vx - w);        /* FL 左 */
    out[1] = (int16_t)(vx + w);        /* FR 右 */
    out[2] = (int16_t)(vx - w);        /* RL 左 */
    out[3] = (int16_t)(vx + w);        /* RR 右 */
 #endif
#else
    (void)vy;                          /* 2 轮差速没有平移自由度 */
    out[0] = (int16_t)(vx - w);        /* 左（差速） */
    out[1] = (int16_t)(vx + w);        /* 右 */
#endif
}

/* ============================================================================
 *  六、输入采集 —— 对应 v6 的 readInputs()
 * ========================================================================== */
static void read_inputs(void)
{
    Pad_State_t fresh;
    uint32_t now = HAL_GetTick();

    in_up = in_down = in_left = in_right = 0;
    in_stop = in_sl = in_sr = 0;
#if CHASSIS_CTRL_MODE == CHASSIS_CTRL_STICK
    stick_vx = stick_vy = stick_w = 0;
#endif

    if (ChassisInput_Read(&fresh)) {
        s_pad = fresh;
        s_have_pad = 1;
        if (fresh.online) s_last_frame = now;
    }

    /* ---- 失效保护：超时收不到有效数据 → 刹车 + 清锁存 ----
     * 必须做：否则车会保持最后指令一直跑下去（v2 的老毛病）。 */
    if (!s_have_pad || (now - s_last_frame) > CHASSIS_LINK_TIMEOUT_MS) {
        if (s_state != CH_ESTOP) s_state = CH_BRAKING;
#if CHASSIS_CTRL_MODE == CHASSIS_CTRL_STICK
        stick_vx = stick_vy = stick_w = 0;
#endif
        return;
    }

    uint8_t b = s_pad.btn;
    in_stop = (uint8_t)((b & PAD_R2) != 0);      /* 急停：两种模式共用 */

#if CHASSIS_CTRL_MODE == CHASSIS_CTRL_STICK
    stick_vx = stick_axis(s_pad.ly, CHASSIS_MAX_SPEED,  CHASSIS_STICK_INV_VX, AXIS_LY);
    stick_vy = stick_axis(s_pad.lx, CHASSIS_MAX_SPEED,  CHASSIS_STICK_INV_VY, AXIS_LX);
    stick_w  = stick_axis(s_pad.rx, CHASSIS_TURN_SPEED, CHASSIS_STICK_INV_W,  AXIS_RX);
 #if CHASSIS_WHEEL_COUNT != CHASSIS_WHEELS_4
    stick_vy = 0;                                /* 2 轮差速没有平移自由度 */
 #endif
#else
    in_up    = (uint8_t)((b & PAD_UP)    != 0);
    in_down  = (uint8_t)((b & PAD_DOWN)  != 0);
    in_left  = (uint8_t)((b & PAD_LEFT)  != 0);
    in_right = (uint8_t)((b & PAD_RIGHT) != 0);
 #if CHASSIS_WHEEL_COUNT == CHASSIS_WHEELS_4
    in_sl = (uint8_t)((b & PAD_L1) != 0);
    in_sr = (uint8_t)((b & PAD_R1) != 0);
 #endif
#endif
}

#if CHASSIS_CTRL_MODE == CHASSIS_CTRL_STICK && CHASSIS_STICK_AUTOCAL
/* 开机自校准摇杆中点（对应 v6 stickCalibrate）：
 * 手柄静置采样取平均；采样期间跳动过大或被碰、中点明显越界 → 整组作废退回 128。 */
static void stick_calibrate(void)
{
    const uint8_t N = 24;
    uint32_t sx = 0, sy = 0, sr = 0;
    uint8_t got = 0;
    uint8_t lxmin = 255, lxmax = 0, lymin = 255, lymax = 0, rxmin = 255, rxmax = 0;
    Pad_State_t p;
    uint32_t t0 = HAL_GetTick();

    while (got < N && (HAL_GetTick() - t0) < 800U) {
        if (ChassisInput_Read(&p) && p.online) {
            sx += p.lx; sy += p.ly; sr += p.rx;
            if (p.lx < lxmin) lxmin = p.lx;
            if (p.lx > lxmax) lxmax = p.lx;
            if (p.ly < lymin) lymin = p.ly;
            if (p.ly > lymax) lymax = p.ly;
            if (p.rx < rxmin) rxmin = p.rx;
            if (p.rx > rxmax) rxmax = p.rx;
            got++;
        }
        HAL_Delay(5);
    }

    if (got == 0) return;                        /* 没数据，保持默认中点 */

    int16_t cx = (int16_t)(sx / got);
    int16_t cy = (int16_t)(sy / got);
    int16_t cr = (int16_t)(sr / got);

    uint8_t ok = 1;
    if (cx < 100 || cx > 156) ok = 0;            /* 还没进模拟模式（读数是 0/255） */
    if (cy < 100 || cy > 156) ok = 0;
    if (cr < 100 || cr > 156) ok = 0;
    if ((lxmax - lxmin) > 24) ok = 0;            /* 校准期间被碰 → 作废 */
    if ((lymax - lymin) > 24) ok = 0;
    if ((rxmax - rxmin) > 24) ok = 0;

    if (ok) {
        s_center[AXIS_LX] = (uint8_t)cx;
        s_center[AXIS_LY] = (uint8_t)cy;
        s_center[AXIS_RX] = (uint8_t)cr;
    }
    /* ok==0 时保持默认 128 */
    s_last_frame = HAL_GetTick();
}
#endif

/* ============================================================================
 *  七、意图决策 —— 对应 v6 的 decideState()
 * ========================================================================== */

/* 上电屏蔽窗：这段时间内不响应急停键。
 * 为什么需要：输入层刚配置完的那几帧可能读回全 1（所有按键都"按下"），
 * 那是总线还没稳定的样子，不是有人在按急停。误判的代价很大：急停一旦上锁，
 * 解除条件是"先全部松手"，而 R2 被一直当成按着时这个条件永远不成立，
 * 车就永久停在 ESTOP 里，看起来和"固件坏了"一模一样。 */
#ifndef CHASSIS_ESTOP_BLANK_MS
#define CHASSIS_ESTOP_BLANK_MS  500u
#endif

static uint8_t estop_blank(void)
{
    return (uint8_t)((HAL_GetTick() - s_boot_ms) < CHASSIS_ESTOP_BLANK_MS);
}

static void decide_state(void)
{
#if CHASSIS_CTRL_MODE == CHASSIS_CTRL_STICK
    uint8_t any_in = (uint8_t)((stick_vx != 0) || (stick_vy != 0) || (stick_w != 0));
#else
    uint8_t any_in = (uint8_t)(in_up || in_down || in_left || in_right || in_sl || in_sr);
#endif

    uint8_t stop_edge = (uint8_t)(in_stop && !last_stop_key && !estop_blank());   /* 只认按下沿，且避开上电乱码 */
    last_stop_key = in_stop;

    /* ---- 急停锁：两步解锁（先松手，再操作）----
     * 若只判"有没有输入"，操作员按急停时手上正按着方向键，
     * 下一周期就会被顶开，急停等于只生效 20ms。 */
    if (s_state == CH_ESTOP) {
        if (!any_in && !in_stop) {
            estop_armed = 1;                     /* 输入全都松开了 → 允许解除 */
        } else if (estop_armed && any_in && !in_stop) {
            s_state = CH_IDLE;                   /* 武装之后就绪：动一下即恢复 */
        }
        return;
    }
    if (stop_edge) {
        s_state = CH_ESTOP;
        estop_armed = 0;                         /* 上锁，等待"先松手" */
        return;
    }

#if CHASSIS_CTRL_MODE == CHASSIS_CTRL_STICK
    /* ---- 摇杆模式：意图直接来自摇杆，这里只管显示状态与收尾 ----
     * 注意是 `== RUNNING` 而不是 `!= BRAKING`：否则停稳后每个周期
     * 都被重新置成 BRAKING，controlTick 判定到位又回 IDLE 并打印一次。 */
    if (any_in) s_state = CH_RUNNING;
    else if (s_state == CH_RUNNING) s_state = CH_BRAKING;
#else
    /* ---- 按键模式：完整离散状态机（同 v6）---- */
    if (in_up) {
        if (s_state != CH_STARTING && s_state != CH_RUNNING) s_state = CH_STARTING;
        return;
    }
    if (in_down) {
        if (s_state != CH_REV_STARTING && s_state != CH_REV_RUNNING) s_state = CH_REV_STARTING;
        return;
    }
    if (in_left)  { s_state = CH_TURN_LEFT;  return; }
    if (in_right) { s_state = CH_TURN_RIGHT; return; }

 #if CHASSIS_WHEEL_COUNT == CHASSIS_WHEELS_4 && CHASSIS_STRAFE_ENABLE
    if (in_sl || in_sr) { s_state = CH_STRAFE; return; }
 #endif

    if (s_state == CH_STARTING || s_state == CH_RUNNING ||
        s_state == CH_REV_STARTING || s_state == CH_REV_RUNNING ||
        s_state == CH_TURN_LEFT || s_state == CH_TURN_RIGHT || s_state == CH_STRAFE) {
        s_state = CH_BRAKING;
    }
#endif
}

/* ============================================================================
 *  八、控制节拍 —— 对应 v6 的 controlTick()
 * ========================================================================== */
static void control_tick(void)
{
    uint8_t i;

    /* 急停：主动刹车并锁死，不走斜坡 */
    if (s_state == CH_ESTOP) {
        for (i = 0; i < MOTOR_N; i++) s_current[i] = 0;
        Chassis_BrakeAll();
        return;
    }

    /* 1. 取运动意图 (vx, vy, w) */
    int16_t vx = 0, vy = 0, w = 0;

#if CHASSIS_CTRL_MODE == CHASSIS_CTRL_STICK
    vx = stick_vx;
    vy = stick_vy;
    w  = stick_w;
#else
    switch (s_state) {
        case CH_STARTING:
        case CH_RUNNING:
            if (in_left || in_right) {           /* 行进中按左右 = 弧线 */
                vx = CHASSIS_CURVE_SPEED;
                w  = (int16_t)(in_left ? CHASSIS_CURVE_W : -CHASSIS_CURVE_W);
            } else {
                vx = CHASSIS_CRUISE_SPEED;
            }
            break;

        case CH_REV_STARTING:
        case CH_REV_RUNNING:
            if (in_left || in_right) {
                vx = (int16_t)(-CHASSIS_CURVE_SPEED);
                w  = (int16_t)(in_left ? CHASSIS_CURVE_W : -CHASSIS_CURVE_W);
            } else {
                vx = (int16_t)(-CHASSIS_CRUISE_SPEED);
            }
            break;

        case CH_TURN_LEFT:  w =  CHASSIS_TURN_SPEED; break;
        case CH_TURN_RIGHT: w = -CHASSIS_TURN_SPEED; break;

        /* 以下四个状态都不主动产生运动意图（vx = vy = w = 0）：
         *   CH_STRAFE  —— 平移量由下面几行单独叠加
         *   CH_BRAKING —— 斜坡层把四轮收敛到 0
         *   CH_IDLE / 其它 —— 本来就停在 0
         * 合并成一个分支，既消掉"相邻分支体相同"的静态告警，
         * 也让"这些状态输出全 0"这件事一眼可见。 */
        case CH_STRAFE:
        case CH_BRAKING:
        case CH_IDLE:
        default: break;
    }

 #if CHASSIS_WHEEL_COUNT == CHASSIS_WHEELS_4 && CHASSIS_STRAFE_ENABLE
    /* 4 轮 + 横移可用：L1/R1 平移可与前后叠加（按住 UP + L1 = 斜向行进）。
     * 关掉横移后这一段整个消失，按下 L1/R1 不会产生任何轮速差
     * —— 与 2 轮模式的行为一致。 */
    if (in_sl) vy = (int16_t)(-CHASSIS_STRAFE_SPEED);
    if (in_sr) vy =  CHASSIS_STRAFE_SPEED;
 #endif
#endif

    /* 2. 逆解 → 等比归一化 → 目标 → 斜坡
     *
     * ⚠ 归一化必须夹在"逆解"和"斜坡"【之间】，顺序不能挪到斜坡之后。
     *   若先让斜坡去爬未限幅的目标值、再到输出端才压缩，会连出三个问题：
     *     ① 压缩系数随爬升实时变化 → 本来没超限的那几路会"先冲高、再被压回"，
     *        轮速上升曲线非单调，起步手感发飘；
     *     ② 斜坡要爬的是被放大的目标（如 1255 而不是 784），到位时间变长，
     *        状态机迟迟进不了 RUNNING；
     *     ③ print_status() 打印的 s_current 与实际送到电机的值不一致，
     *        串口会看到 1136 这种"超过限幅值"的数字，把排查方向带偏。
     *   提前归一化后 s_target 峰值恒 ≤ CHASSIS_MAX_SPEED，
     *   斜坡爬的就是安全值，于是"打印值 == 输出值"。 */
    int16_t tgt[MOTOR_N];
    ik_vector(vx, vy, w, tgt);
    normalize_equal(tgt);

    uint8_t at_target = 1;
    for (i = 0; i < MOTOR_N; i++) {
        s_target[i]  = tgt[i];
        s_current[i] = ramp_toward(s_current[i], s_target[i], RAMP_ACCEL, RAMP_BRAKE);
        if (s_current[i] != s_target[i]) at_target = 0;
    }

    /* 3. 校正 + 输出（output_all 内仍保留一次归一化作为兜底） */
    output_all(s_current);

    /* 4. 状态迁移 */
#if CHASSIS_CTRL_MODE == CHASSIS_CTRL_STICK
    if (s_state == CH_BRAKING && at_target) s_state = CH_IDLE;
#else
    if (s_state == CH_STARTING && at_target)          s_state = CH_RUNNING;
    else if (s_state == CH_REV_STARTING && at_target) s_state = CH_REV_RUNNING;
    else if (s_state == CH_BRAKING && at_target)      s_state = CH_IDLE;
#endif
}

/* ============================================================================
 *  九、状态打印
 * ========================================================================== */
#if CHASSIS_SERIAL_PRINT
static const char *state_name(Chassis_State s)
{
    switch (s) {
        case CH_IDLE:         return "IDLE";
        case CH_STARTING:     return "STARTING";
        case CH_RUNNING:      return "RUNNING";
        case CH_REV_STARTING: return "REV_START";
        case CH_REV_RUNNING:  return "REV_RUN";
        case CH_TURN_LEFT:    return "TURN_L";
        case CH_TURN_RIGHT:   return "TURN_R";
        case CH_STRAFE:       return "STRAFE";
        case CH_BRAKING:      return "BRAKING";
        case CH_ESTOP:        return "ESTOP";
        default:              return "?";
    }
}

static void uart_puts(const char *s)
{
    if (!s) return;
    HAL_UART_Transmit(&huart1, (uint8_t *)s, (uint16_t)strlen(s), 100);
}

static void uart_int(int32_t v)
{
    char buf[16];
    int n = snprintf(buf, sizeof(buf), "%ld", (long)v);
    if (n > 0) HAL_UART_Transmit(&huart1, (uint8_t *)buf, (uint16_t)n, 100);
}

static void print_status(void)
{
    uart_puts("State: ");
    uart_puts(state_name(s_state));

#if CHASSIS_CTRL_MODE == CHASSIS_CTRL_STICK
    uart_puts("  vx:"); uart_int(stick_vx);
    uart_puts(" vy:");  uart_int(stick_vy);
    uart_puts(" w:");   uart_int(stick_w);
#endif

#if CHASSIS_WHEEL_COUNT == CHASSIS_WHEELS_4
    uart_puts("  FL:"); uart_int(s_current[0]);
    uart_puts(" FR:");  uart_int(s_current[1]);
    uart_puts(" RL:");  uart_int(s_current[2]);
    uart_puts(" RR:");  uart_int(s_current[3]);
#else
    uart_puts("  L:");  uart_int(s_current[0]);
    uart_puts(" R:");   uart_int(s_current[1]);
#endif
    uart_puts("\r\n");
}
#endif /* CHASSIS_SERIAL_PRINT */

/* ============================================================================
 *  十、对外接口
 * ========================================================================== */
void Chassis_Init(void)
{
    s_boot_ms = HAL_GetTick();      /* 急停屏蔽窗从这里起算 */
    memset(s_current, 0, sizeof(s_current));
    memset(s_target,  0, sizeof(s_target));

    /* 启动 4 路 PWM */
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4);

#if (CHASSIS_DRIVER == CHASSIS_DRV_DRV8833) && CHASSIS_NSLEEP_ENABLE
    /* DRV8833 的 nSLEEP 必须先拉高，否则 H 桥关闭，四个轮子一动不动 */
    HAL_GPIO_WritePin(CHASSIS_NSLEEP_PORT, CHASSIS_NSLEEP_PIN, GPIO_PIN_SET);
#endif

    /* 上电先刹车，防止引脚悬空导致电机抖动 */
    Chassis_BrakeAll();

    /* 输入层：启动 UART 接收中断 / 配好 PS2 引脚 */
    ChassisInput_Init();

    s_last_frame = HAL_GetTick();

#if CHASSIS_SERIAL_PRINT
    uart_puts("chassis ready\r\n");
#endif

#if CHASSIS_CTRL_MODE == CHASSIS_CTRL_STICK && CHASSIS_STICK_AUTOCAL
    stick_calibrate();                 /* 期间不要碰摇杆 */
#endif

    s_state = CH_IDLE;
}

void Chassis_Loop(void)
{
    uint32_t now = HAL_GetTick();

    /* 1. 固定 20ms 节拍：读输入 → 定意图 → 更新输出 */
    if ((now - s_last_control) >= CHASSIS_CONTROL_MS) {
        s_last_control = now;
        read_inputs();
        decide_state();
        control_tick();
    }

#if CHASSIS_SERIAL_PRINT
    if ((now - s_last_print) >= CHASSIS_PRINT_MS) {
        s_last_print = now;
        print_status();
    }
#endif
}

Chassis_State Chassis_GetState(void)         { return s_state; }
const int16_t *Chassis_GetOutput(void)       { return s_current; }

/* 只读快照，绝不消费 fresh
 * ---------------------------------------------------------------------------
 * ⚠ 上层若改调 ChassisInput_Read() 来"顺便看一眼手柄"，会把 fresh 抢走：
 *   read_inputs() 收不到 fresh → s_pad 不更新 → s_last_frame 不刷新
 *   → 底盘每个周期都判掉线、一直刹车，而且**不报任何错**。
 *   所以对外只开这个只读口，fresh 永远只由底盘自己消费。
 *
 * 返回值是"此刻链路是否有效"（而不是"曾经有没有收到过"），
 * 上层靠它决定掉线后要不要动作 —— 掉线时机械臂应当原地保持，不是松力。
 */
uint8_t Chassis_GetPad(Pad_State_t *out)
{
    if (out) { *out = s_pad; }
    if (!s_have_pad) { return 0; }
    return (uint8_t)((HAL_GetTick() - s_last_frame) <= CHASSIS_LINK_TIMEOUT_MS);
}

void Chassis_SetMotorInvert(Chassis_Motor id, uint8_t invert)
{
    if ((uint8_t)id < 4U) motor_map[(uint8_t)id].invert = invert ? 1U : 0U;
}

void Chassis_SetTrim(int16_t left_pm, int16_t right_pm)
{
    s_trim_pm[0] = left_pm;
    s_trim_pm[1] = right_pm;
}

/* ---------------- 台架调试 ---------------- */

void Chassis_MoveOpen(int16_t vx, int16_t vy, int16_t w)
{
    int16_t tgt[MOTOR_N];
    ik_vector(vx, vy, w, tgt);
    output_all(tgt);
}

/* 逐轮自检的可调参数。默认四只轮子各 2 s；
 * 排查单只轮子时用
 *   -DCHASSIS_WHEELTEST_MOTORS=1 -DCHASSIS_WHEELTEST_PHASE_MS=5000
 * 重编 —— 段长拉到 5 s，人眼能稳稳看清方向。 */
#ifndef CHASSIS_WHEELTEST_MOTORS
#define CHASSIS_WHEELTEST_MOTORS 4
#endif
#ifndef CHASSIS_WHEELTEST_PHASE_MS
#define CHASSIS_WHEELTEST_PHASE_MS 2000u
#endif

void Chassis_WheelTest(void)
{
    /* 名字表只为了串口标记：这样日志里能对着"第几只"和"哪只轮子"，
     * 不用靠数秒数推断。顺序与 motor_map[] 一致：FL / FR / RL / RR。 */
    uint8_t i;
#if CHASSIS_SERIAL_PRINT
    static const char *const k_name[4] = { "FL", "FR", "RL", "RR" };
#endif

    for (i = 0; i < CHASSIS_WHEELTEST_MOTORS; i++) {
        int16_t tgt[MOTOR_N] = {0};

        /* 先正转再反转：DRV8833 的前进与后退走的是两个不同的输入脚，
         * 只测一个方向会漏掉"前进死、后退活"这类接错。 */
        tgt[i] = 400;                 /* 约 40% 速度，正转 */
        output_all(tgt);
#if CHASSIS_SERIAL_PRINT
        uart_puts("wheel ");
        uart_puts(k_name[i]);
        uart_puts(" forward\r\n");
#endif
        HAL_Delay(CHASSIS_WHEELTEST_PHASE_MS);

#ifdef CHASSIS_WHEELTEST_HOLD
        /* 诊断用：正转段结束后**永久保持反转态**，不再往下走。
         * 这样可以用万用表从容地量两个点：
         *   STM32 的方向脚（FL=PA0）应为 3.3 V；
         *   DRV8833 第 1 片 AIN1 也应为 3.3 V。
         * 两点都高而轮子不反向 → 问题在 DRV 之后的电机侧。 */
        tgt[i] = -400;
        output_all(tgt);
#if CHASSIS_SERIAL_PRINT
        uart_puts("wheel HOLD reverse - probe now\r\n");
#endif
        for (;;) { __NOP(); }
#endif

        tgt[i] = -400;                /* 同速度反转 */
        output_all(tgt);
#if CHASSIS_SERIAL_PRINT
        uart_puts("wheel ");
        uart_puts(k_name[i]);
        uart_puts(" reverse\r\n");
#endif
        HAL_Delay(CHASSIS_WHEELTEST_PHASE_MS);

        tgt[i] = 0;
        output_all(tgt);
        HAL_Delay(300);
    }
    Chassis_BrakeAll();
#if CHASSIS_SERIAL_PRINT
    uart_puts("wheel test done\r\n");
#endif
}

/* 引脚直驱探针：绕开定时器，用普通 GPIO + 软件方波去点 DRV8833 的
 * 第二个输入脚。目的不是开车，是把"线不通"和"引脚没配好"分开 ——
 * 这两者在正常路径下现象完全一样（都是电机不动），只有换一条独立的
 * 输出路径才能区分。方向脚保持低电平，所以测的就是"前进"那一路。 */
void Chassis_PinProbe(void)
{
    GPIO_InitTypeDef g = {0};
    uint32_t t0;

#if CHASSIS_SERIAL_PRINT
    uart_puts("pin probe: PWM pins -> GPIO, 50% square, 4 s\r\n");
#endif

    /* 1. 让四路 PWM 停手，再把四个引脚改成普通推挽输出 */
    HAL_TIM_PWM_Stop(&htim3, TIM_CHANNEL_1);
    HAL_TIM_PWM_Stop(&htim3, TIM_CHANNEL_2);
    HAL_TIM_PWM_Stop(&htim3, TIM_CHANNEL_3);
    HAL_TIM_PWM_Stop(&htim3, TIM_CHANNEL_4);

    g.Mode  = GPIO_MODE_OUTPUT_PP;
    g.Pull  = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;

    g.Pin = (uint16_t)(GPIO_PIN_6 | GPIO_PIN_7);
    HAL_GPIO_Init(GPIOA, &g);
    g.Pin = (uint16_t)(GPIO_PIN_0 | GPIO_PIN_1);
    HAL_GPIO_Init(GPIOB, &g);

    /* 2. 四个方向脚拉低 = 与代码里"前进"时的电平一致 */
    HAL_GPIO_WritePin(GPIOA, (uint16_t)(GPIO_PIN_0 | GPIO_PIN_2 | GPIO_PIN_4), GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_RESET);

    /* 3. 4 秒 50% 软件方波。HAL_Delay(1) 的实测周期约 2 ms，即 500 Hz，
     *    TT 减速电机在这个频率下运行很平稳。 */
    t0 = HAL_GetTick();
    while ((HAL_GetTick() - t0) < 4000U) {
        HAL_GPIO_WritePin(GPIOA, (uint16_t)(GPIO_PIN_6 | GPIO_PIN_7), GPIO_PIN_SET);
        HAL_GPIO_WritePin(GPIOB, (uint16_t)(GPIO_PIN_0 | GPIO_PIN_1), GPIO_PIN_SET);
        HAL_Delay(1);
        HAL_GPIO_WritePin(GPIOA, (uint16_t)(GPIO_PIN_6 | GPIO_PIN_7), GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOB, (uint16_t)(GPIO_PIN_0 | GPIO_PIN_1), GPIO_PIN_RESET);
        HAL_Delay(1);
    }

    /* 4. 收尾：双低滑行，电机不再通电 */
    HAL_GPIO_WritePin(GPIOA, (uint16_t)(GPIO_PIN_6 | GPIO_PIN_7), GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB, (uint16_t)(GPIO_PIN_0 | GPIO_PIN_1), GPIO_PIN_RESET);

#if CHASSIS_SERIAL_PRINT
    uart_puts("pin probe done\r\n");
#endif
}

/* 速度差自检：固定卡扣轮系**没有转向机构**，方向变化全部来自左右轮速差。
 * 把六种运动按表跑一遍，每项 1.5 s，人眼对照车体动作即可判定：
 *     前进 / 后退      → 四轮同速同向，车走直线
 *     原地左/右转      → 左右等值反向，车**绕自身中心**转、车心不移动
 *     (左/右横移)      → 只有麦轮做得出；若变成"斜走/原地打转"，
 *                        说明左右两侧卡扣装成同一朝向了
 * 判读要点：原地转时若出现明显平移 → 某个轮子方向装反，
 *          把 motor_map[] 里对应 invert 改成 1；
 *          若横移走歪 → 把 CHASSIS_STRAFE_ENABLE 置 0 退回差速模式。 */
void Chassis_SpeedDiffTest(void)
{
    /* vx / vy / w + 说明，一行一种运动；加一项就加一行 */
    static const struct { int16_t vx; int16_t vy; int16_t w; } k_step[] = {
        {  400,    0,    0 },   /* 前进：四轮同速同向（不靠任何转向机构） */
        { -400,    0,    0 },   /* 后退 */
        {    0,    0,  400 },   /* 原地左转：左 −400 / 右 +400 = 纯速度差 */
        {    0,    0, -400 },   /* 原地右转 */
#if CHASSIS_STRAFE_ENABLE
        {    0,  400,    0 },   /* 右横移：麦轮辊子 + 速度差 */
        {    0, -400,    0 },   /* 左横移 */
#endif
    };

    uint8_t i;
    for (i = 0; i < (uint8_t)(sizeof(k_step) / sizeof(k_step[0])); i++) {
        int16_t tgt[MOTOR_N];
        ik_vector(k_step[i].vx, k_step[i].vy, k_step[i].w, tgt);
        output_all(tgt);
        HAL_Delay(1500);
        Chassis_BrakeAll();
        HAL_Delay(400);                 /* 留一点时间看"停稳" */
    }
}
