#ifndef _MOTOR_H_
#define _MOTOR_H_

#include <stdint.h>
#include "main.h"      /* TIM_HandleTypeDef / GPIO_TypeDef */
#include "tim.h"
#include "pid.h"       /* PID_typedef */

typedef struct
{
    TIM_HandleTypeDef *pwm_tim;   /* PWM 定时器句柄 */
    uint32_t pwm_ch;              /* PWM 通道号 */
    TIM_HandleTypeDef *enc_tim;   /* 编码器定时器句柄 */
    GPIO_TypeDef *in_port;        /* IN1/IN2 GPIO 端口 */
    uint16_t in1_pin;             /* IN1 GPIO 引脚 */
    uint16_t in2_pin;             /* IN2 GPIO 引脚 */
    int32_t target_pps;           /* 目标速度（脉冲/秒） */
    int32_t actual_pps;           /* 实际速度（脉冲/秒） */
    int32_t pwm_out;              /* PWM 输出值（-100~100） */
    int16_t enc_last;
    PID_typedef pid;
}Motor_typedef;

extern Motor_typedef MOTOR_L;
extern Motor_typedef MOTOR_R;

void MOTOR_INIT(Motor_typedef *motor);
void MOTOR_SET_PWM(Motor_typedef *motor, int pwm);
void MOTOR_UPDATE(Motor_typedef *motor);
void MOTOR_SET_TARGET(Motor_typedef *motor, int32_t target_pps);
void MOTOR_SET_PID(float kp, float ki, float kd);
void MOTOR_RESET_PID(void);
void MOTOR_STOP(void);
void MOTOR_FREE(void);

#endif /* _MOTOR_H_ */