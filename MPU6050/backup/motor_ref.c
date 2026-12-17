/**
 ******************************************************************************
 * @file    motor.c
 * @brief   双电机速度环（左右轮各一个 PID）
 *
 * 硬件映射：
 *   左轮  PWM: TIM3_CH1 / PA6      方向: PC0(IN1)  PC1(IN2)   编码器: TIM4 / PD12,PD13
 *   右轮  PWM: TIM3_CH2 / PA7      方向: PC2(IN3)  PC3(IN4)   编码器: TIM8 / PC6,PC7
 *
 * 两个电机共用 TIM3，所以 PWM 频率天然一致。
 ******************************************************************************
 */
#include "motor.h"
#include "main.h"
#include "pid.h"
#include "tim.h"

#define SAMPLE_MS       10      /* 采样周期（与 TIM6 中断一致）*/
#define DELTA_LIMIT     200     /* 单周期脉冲上限，防编码器噪声 */

/* ============================================================
 *  左右电机实例
 * ============================================================ */
Motor_t g_motor_l =
{
    .pwm_tim = &htim3,
    .pwm_ch  = TIM_CHANNEL_1,
    .enc_tim = &htim4,
    .in_port = MOTOR_IN1_GPIO_Port,
    .in1_pin = MOTOR_IN1_Pin,
    .in2_pin = MOTOR_IN2_Pin,
};

Motor_t g_motor_r =
{
    .pwm_tim = &htim3,
    .pwm_ch  = TIM_CHANNEL_2,
    .enc_tim = &htim8,
    .in_port = MOTOR_IN3_GPIO_Port,
    .in1_pin = MOTOR_IN3_Pin,
    .in2_pin = MOTOR_IN4_Pin,
};

/* ============================================================
 *  单个电机的 PWM 输出（带方向）
 * ============================================================ */
static void motor_set_pwm(Motor_t *m, int16_t pwm)
{
    if (pwm >  MOTOR_PWM_MAX) pwm =  MOTOR_PWM_MAX;
    if (pwm < -MOTOR_PWM_MAX) pwm = -MOTOR_PWM_MAX;

    m->pwm_out = (int32_t)pwm;

    if (pwm >= 0)
    {
        HAL_GPIO_WritePin(m->in_port, m->in1_pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(m->in_port, m->in2_pin, GPIO_PIN_RESET);
        __HAL_TIM_SET_COMPARE(m->pwm_tim, m->pwm_ch, (uint32_t)pwm);
    }
    else
    {
        HAL_GPIO_WritePin(m->in_port, m->in1_pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(m->in_port, m->in2_pin, GPIO_PIN_SET);
        __HAL_TIM_SET_COMPARE(m->pwm_tim, m->pwm_ch, (uint32_t)(-pwm));
    }
}

/* ============================================================
 *  单个电机的一个控制周期
 * ============================================================ */
static void motor_update(Motor_t *m)
{
    int16_t enc_now = (int16_t)__HAL_TIM_GET_COUNTER(m->enc_tim);
    int16_t delta   = (int16_t)(enc_now - m->enc_last);

    /* 噪声保护：超过阈值判为干扰，丢弃本周期 */
    if (delta > DELTA_LIMIT || delta < -DELTA_LIMIT)
    {
        delta = 0;
    }
    m->enc_last = enc_now;

    /* 10ms 采样 → 脉冲/秒 */
    m->actual_pps = (int32_t)delta * (1000 / SAMPLE_MS);

    /* PID 计算 */
    m->pwm_out = (int32_t)PID_Calc(&m->pid,
                                   (float)m->target_pps,
                                   (float)m->actual_pps);

    /* 输出 */
    motor_set_pwm(m, (int16_t)m->pwm_out);
}

/* ============================================================
 *  初始化
 * ============================================================ */
void Motor_Init(void)
{
    /* PWM 启动（左右各一路，同一个 TIM3） */
    HAL_TIM_PWM_Start(g_motor_l.pwm_tim, g_motor_l.pwm_ch);
    HAL_TIM_PWM_Start(g_motor_r.pwm_tim, g_motor_r.pwm_ch);

    /* 编码器启动 */
    HAL_TIM_Encoder_Start(g_motor_l.enc_tim, TIM_CHANNEL_ALL);
    HAL_TIM_Encoder_Start(g_motor_r.enc_tim, TIM_CHANNEL_ALL);

    __HAL_TIM_SET_COUNTER(g_motor_l.enc_tim, 0);
    __HAL_TIM_SET_COUNTER(g_motor_r.enc_tim, 0);

    g_motor_l.enc_last = (int16_t)__HAL_TIM_GET_COUNTER(g_motor_l.enc_tim);
    g_motor_r.enc_last = (int16_t)__HAL_TIM_GET_COUNTER(g_motor_r.enc_tim);

    /* PID 参数（两轮相同，可单独再调）*/
    PID_Init(&g_motor_l.pid, 0.02f, 0.002f, 0.0f,  MOTOR_PWM_MAX, -MOTOR_PWM_MAX);
    PID_Init(&g_motor_r.pid, 0.02f, 0.002f, 0.0f,  MOTOR_PWM_MAX, -MOTOR_PWM_MAX);

    /* 初始目标 0 */
    g_motor_l.target_pps = 0;
    g_motor_r.target_pps = 0;

    motor_set_pwm(&g_motor_l, 0);
    motor_set_pwm(&g_motor_r, 0);
}

/* ============================================================
 *  速度环（TIM6 中断里每 10ms 调用）
 * ============================================================ */
void SpeedLoop(void)
{
    motor_update(&g_motor_l);
    motor_update(&g_motor_r);
}

/* ============================================================
 *  目标速度设置
 * ============================================================ */
void Motor_SetTarget(int32_t left_pps, int32_t right_pps)
{
    g_motor_l.target_pps = left_pps;
    g_motor_r.target_pps = right_pps;
}

/* ============================================================
 *  在线调参 / 重置 / 急停
 * ============================================================ */
void Motor_SetPID(float kp, float ki, float kd)
{
    g_motor_l.pid.kp = kp;
    g_motor_l.pid.ki = ki;
    g_motor_l.pid.kd = kd;

    g_motor_r.pid.kp = kp;
    g_motor_r.pid.ki = ki;
    g_motor_r.pid.kd = kd;
}

void Motor_ResetPID(void)
{
    PID_Reset(&g_motor_l.pid);
    PID_Reset(&g_motor_r.pid);

    g_motor_l.pwm_out = 0;
    g_motor_r.pwm_out = 0;

    motor_set_pwm(&g_motor_l, 0);
    motor_set_pwm(&g_motor_r, 0);
}

void Motor_StopAll(void)
{
    g_motor_l.target_pps = 0;
    g_motor_r.target_pps = 0;
    Motor_ResetPID();
}

/* 高阻滑行：IN1=0, IN2=0（TB6612 输出高阻）→ 轮子可自由转
   用于：待机 / 手推记录路径（编码器仍可计数） */
void Motor_CoastAll(void)
{
    HAL_GPIO_WritePin(g_motor_l.in_port, g_motor_l.in1_pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(g_motor_l.in_port, g_motor_l.in2_pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(g_motor_r.in_port, g_motor_r.in1_pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(g_motor_r.in_port, g_motor_r.in2_pin, GPIO_PIN_RESET);

    __HAL_TIM_SET_COMPARE(g_motor_l.pwm_tim, g_motor_l.pwm_ch, 0);
    __HAL_TIM_SET_COMPARE(g_motor_r.pwm_tim, g_motor_r.pwm_ch, 0);

    g_motor_l.pwm_out   = 0;
    g_motor_r.pwm_out   = 0;
    g_motor_l.target_pps = 0;
    g_motor_r.target_pps = 0;
}
