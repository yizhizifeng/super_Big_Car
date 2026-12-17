#ifndef __MOTOR_H
#define __MOTOR_H

#include <stdint.h>
#include "tim.h"
#include "pid.h"

/* PWM 上限（TIM3 ARR = 99） */
#define MOTOR_PWM_MAX   100

/**
 * @brief  单个电机的全部状态
 *
 *   左轮 g_motor_l : TIM3_CH1(PA6) + PC0/PC1 + 编码器 TIM4(PD12/PD13)
 *   右轮 g_motor_r : TIM3_CH2(PA7) + PC2/PC3 + 编码器 TIM8(PC6/PC7)
 */
typedef struct
{
    /* ---- 硬件 ---- */
    TIM_HandleTypeDef *pwm_tim;    /* PWM 定时器 */
    uint32_t           pwm_ch;     /* PWM 通道 */
    TIM_HandleTypeDef *enc_tim;    /* 编码器定时器 */
    GPIO_TypeDef      *in_port;    /* 方向引脚端口 */
    uint16_t           in1_pin;    /* 方向引脚 1 */
    uint16_t           in2_pin;    /* 方向引脚 2 */

    /* ---- 运行状态 ---- */
    int16_t  enc_last;             /* 上次编码器计数 */
    int32_t  target_pps;           /* 目标速度（脉冲/秒） */
    int32_t  actual_pps;           /* 实际速度（脉冲/秒） */
    int32_t  pwm_out;              /* 当前 PWM 输出 */

    PID_t    pid;                  /* 本轮的 PID 控制器 */
} Motor_t;

/* 左右电机实例 */
extern Motor_t g_motor_l;
extern Motor_t g_motor_r;

/* ============================================================
 *  对外接口
 * ============================================================ */

/* 初始化两个电机（PWM、编码器、PID） */
void Motor_Init(void);

/* 速度环（放在 TIM6 的 10ms 中断里调用），同时更新左右两个电机 */
void SpeedLoop(void);

/* 同时设置左右目标速度 */
void Motor_SetTarget(int32_t left_pps, int32_t right_pps);

/* 设置两个电机的 PID 参数（在线调参用） */
void Motor_SetPID(float kp, float ki, float kd);

/* 重置两个电机的 PID 状态（清误差、清输出、停转） */
void Motor_ResetPID(void);

/* 立即停转（PWM = 0） */
void Motor_StopAll(void);

/* 高阻滑行（IN1=0, IN2=0）—— 轮子可以自由转，用于"手推记录"和待机 */
void Motor_CoastAll(void);

#endif /* __MOTOR_H */
