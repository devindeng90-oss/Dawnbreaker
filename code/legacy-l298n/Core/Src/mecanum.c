/**
 ******************************************************************************
 * @file    mecanum.c
 * @brief   四轮麦克纳姆底盘运动控制实现
 ******************************************************************************
 */

#include "mecanum.h"

/* ----------------------------------------------------------------------------
 * TIM3 句柄的外部引用
 * 这里不 #include "tim.h"，是为了兼容两种情况：
 *   1) CubeMX 勾了 "Generate peripheral initialization as a pair of .c/.h files"
 *      -> tim.c 里定义 htim3，tim.h 里 extern 声明；此处再声明一次不冲突
 *   2) CubeMX 没勾（外设初始化都在 main.c 里）
 *      -> main.c 里直接定义 htim3，此处 extern 声明同样能链接上
 * HAL_GPIO_WritePin / TIM_CHANNEL_x / __HAL_TIM_SET_COMPARE 都由
 * main.h -> stm32f1xx_hal.h 带入，无需再包含 gpio.h。
 * -------------------------------------------------------------------------- */
extern TIM_HandleTypeDef htim3;

/* ============================================================================
 * 引脚映射表
 * ----------------------------------------------------------------------------
 * 换接线、或某个轮子实际方向相反，都只需要改这张表：
 *   - in1/in2  : 该轮对应的两个方向脚
 *   - invert   : 0 = 正常，1 = 反向（现场校准用，见实施手册第六节步骤 1）
 * ========================================================================== */
typedef struct {
    GPIO_TypeDef *in1_port;
    uint16_t      in1_pin;
    GPIO_TypeDef *in2_port;
    uint16_t      in2_pin;
    uint32_t      pwm_channel;   /* 属于 htim3 的通道 */
    uint8_t       invert;        /* 0: 正常  1: 反向 */
} Motor_Map_t;

static Motor_Map_t motor_map[4] = {
    /* FL 左前 */ { GPIOA, GPIO_PIN_0,  GPIOA, GPIO_PIN_1,  TIM_CHANNEL_1, 0 },
    /* FR 右前 */ { GPIOA, GPIO_PIN_2,  GPIOA, GPIO_PIN_3,  TIM_CHANNEL_2, 0 },
    /* RL 左后 */ { GPIOA, GPIO_PIN_4,  GPIOA, GPIO_PIN_5,  TIM_CHANNEL_3, 0 },
    /* RR 右后 */ { GPIOB, GPIO_PIN_12, GPIOB, GPIO_PIN_13, TIM_CHANNEL_4, 0 },
};

/* 不引入 math.h，避免额外依赖（部分工程未链接 libm） */
static float f_abs(float x) { return (x < 0.0f) ? -x : x; }
static float f_max(float a, float b) { return (a > b) ? a : b; }

/* ============================================================================
 * 底层
 * ========================================================================== */

void Motor_Init(void)
{
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4);
    Motor_StopAll();
}

void Motor_StopAll(void)
{
    uint8_t i;
    for (i = 0; i < 4; i++) {
        Motor_Set((Motor_ID)i, 0);
    }
}

/**
 * @brief  设置单个轮子的转速
 * @param  id    : 轮位
 * @param  speed : -1000 ~ +1000，正数为该轮"前进"方向
 */
void Motor_Set(Motor_ID id, int16_t speed)
{
    Motor_Map_t *m;
    int16_t s;
    uint16_t duty;
    uint16_t mag;

    if (id > MOTOR_RR) {
        return;
    }

    /* 1. 限幅 */
    if (speed >  MECANUM_SPEED_MAX) speed =  MECANUM_SPEED_MAX;
    if (speed < -MECANUM_SPEED_MAX) speed = -MECANUM_SPEED_MAX;

    m = &motor_map[id];
    s = m->invert ? (int16_t)(-speed) : speed;

    /* 2. 方向脚：只用 HAL_GPIO_WritePin 操作单个位，绝不整端口写 */
    if (s >= 0) {
        HAL_GPIO_WritePin(m->in1_port, m->in1_pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(m->in2_port, m->in2_pin, GPIO_PIN_RESET);
    } else {
        HAL_GPIO_WritePin(m->in1_port, m->in1_pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(m->in2_port, m->in2_pin, GPIO_PIN_SET);
    }

    /* 3. 占空比：0~1000 线性映射到 0~(ARR+1)，ARR+1 即 100% 常通 */
    mag  = (uint16_t)((s >= 0) ? s : -s);
    duty = (uint16_t)((uint32_t)mag * (MECANUM_PWM_ARR + 1U) / MECANUM_SPEED_MAX);
    __HAL_TIM_SET_COMPARE(&htim3, m->pwm_channel, duty);
}

/* ============================================================================
 * 上层：麦克纳姆逆运动学
 *   机体坐标：x 前，y 左，wz 逆时针为正
 *     FL = vx - vy - k*wz
 *     FR = vx + vy + k*wz
 *     RL = vx + vy - k*wz
 *     RR = vx - vy + k*wz
 * ========================================================================== */
void Chassis_Move(float vx, float vy, float wz)
{
    float k = MECANUM_K_ROTATE;
    float w_fl, w_fr, w_rl, w_rr, maxv, scale;

    w_fl = vx - vy - k * wz;
    w_fr = vx + vy + k * wz;
    w_rl = vx + vy - k * wz;
    w_rr = vx - vy + k * wz;

    /* 等比例缩放：保证最大轮速不超过上限，且各轮比例不失真（方向正确） */
    maxv = f_max(f_max(f_abs(w_fl), f_abs(w_fr)), f_max(f_abs(w_rl), f_abs(w_rr)));
    if (maxv > (float)MECANUM_SPEED_MAX) {
        scale = (float)MECANUM_SPEED_MAX / maxv;
        w_fl *= scale;
        w_fr *= scale;
        w_rl *= scale;
        w_rr *= scale;
    }

    Motor_Set(MOTOR_FL, (int16_t)w_fl);
    Motor_Set(MOTOR_FR, (int16_t)w_fr);
    Motor_Set(MOTOR_RL, (int16_t)w_rl);
    Motor_Set(MOTOR_RR, (int16_t)w_rr);
}

void Chassis_Forward(float v)     { Chassis_Move( v,      0.0f,  0.0f); }
void Chassis_Backward(float v)    { Chassis_Move(-v,      0.0f,  0.0f); }
void Chassis_StrafeLeft(float v)  { Chassis_Move( 0.0f,   v,     0.0f); }
void Chassis_StrafeRight(float v) { Chassis_Move( 0.0f,  -v,     0.0f); }
void Chassis_SpinLeft(float w)    { Chassis_Move( 0.0f,   0.0f,  w   ); }
void Chassis_SpinRight(float w)   { Chassis_Move( 0.0f,   0.0f, -w   ); }
