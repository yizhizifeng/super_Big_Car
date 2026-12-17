#include "motor.h"
#include "tim.h"
#include "main.h"
#include "pid.h"

#define MOTOR_PWM_MAX 100
#define MOTOR_PWM_MIN -100
#define SEMPLE_MS 10  /* 电机速度采样周期，单位 ms */

static uint8_t free=0;

Motor_typedef MOTOR_L=
{
    .pwm_tim = &htim3,
    .pwm_ch  = TIM_CHANNEL_1,
    .in_port = MOTOR_IN1_GPIO_Port,
    .in1_pin = MOTOR_IN1_Pin,
    .in2_pin = MOTOR_IN2_Pin,
    .enc_tim = &htim4
};

Motor_typedef MOTOR_R=
{
    .pwm_tim = &htim3,
    .pwm_ch  = TIM_CHANNEL_2,
    .in_port = MOTOR_IN3_GPIO_Port,
    .in1_pin = MOTOR_IN3_Pin,
    .in2_pin = MOTOR_IN4_Pin,
    .enc_tim = &htim8
};

void MOTOR_SET_PWM(Motor_typedef *motor, int pwm)
{
    if(pwm>MOTOR_PWM_MAX) pwm=MOTOR_PWM_MAX;
    if(pwm<MOTOR_PWM_MIN) pwm=MOTOR_PWM_MIN;

    if(pwm>0)
    {
        HAL_GPIO_WritePin(motor->in_port, motor->in1_pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(motor->in_port, motor->in2_pin, GPIO_PIN_RESET);
        __HAL_TIM_SET_COMPARE(motor->pwm_tim, motor->pwm_ch, pwm);
    }
    else if(pwm<0)
    {
        HAL_GPIO_WritePin(motor->in_port, motor->in1_pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(motor->in_port, motor->in2_pin, GPIO_PIN_SET);
        __HAL_TIM_SET_COMPARE(motor->pwm_tim, motor->pwm_ch, -pwm);
    }
    else
    {
        HAL_GPIO_WritePin(motor->in_port, motor->in1_pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(motor->in_port, motor->in2_pin, GPIO_PIN_RESET);
        __HAL_TIM_SET_COMPARE(motor->pwm_tim, motor->pwm_ch, 0);
    }
}


void MOTOR_INIT(Motor_typedef *motor)
{
    HAL_TIM_PWM_Start(motor->pwm_tim, motor->pwm_ch);
    HAL_TIM_Encoder_Start(motor->enc_tim, TIM_CHANNEL_ALL);
    motor->enc_last = __HAL_TIM_GET_COUNTER(motor->enc_tim);
    PID_Init(&motor->pid, 0.02f, 0.002f, 0.0f, MOTOR_PWM_MAX, MOTOR_PWM_MIN);
    motor->target_pps = 0;
    motor->actual_pps = 0;
    MOTOR_SET_PWM(motor, 0);
}


void MOTOR_UPDATE(Motor_typedef *motor)
{
    int16_t enc_now = __HAL_TIM_GET_COUNTER(motor->enc_tim);
    int16_t enc_diff = enc_now - motor->enc_last;
    if(enc_diff>200||enc_diff<-200) enc_diff=0;  //防止计数器溢出导致的异常值
    motor->enc_last = enc_now;
    motor->actual_pps = (int32_t)enc_diff * (1000/SEMPLE_MS); 
    if(free) return;  //急停后不再更新PWM输出
    motor->pwm_out = (int32_t)PID_Calc(&motor->pid, (float)motor->target_pps, (float)motor->actual_pps);
    MOTOR_SET_PWM(motor, motor->pwm_out);
}

void MOTOR_SET_TARGET(Motor_typedef *motor, int32_t target_pps)
{
    motor->target_pps = target_pps;
    free = 0;
}

//调参PID
void MOTOR_SET_PID(float kp, float ki, float kd)
{
    MOTOR_L.pid.kp = kp;
    MOTOR_L.pid.ki = ki;
    MOTOR_L.pid.kd = kd;

    MOTOR_R.pid.kp = kp;
    MOTOR_R.pid.ki = ki;
    MOTOR_R.pid.kd = kd;
}

void MOTOR_RESET_PID(void)   //重新开始前清零PID误差
{
    PID_Reset(&MOTOR_L.pid);
    PID_Reset(&MOTOR_R.pid);
}

void MOTOR_STOP(void)     //停止所有电机,并锁死电机
{
    MOTOR_SET_TARGET(&MOTOR_L, 0);
    MOTOR_SET_TARGET(&MOTOR_R, 0);
    MOTOR_RESET_PID();
    MOTOR_SET_PWM(&MOTOR_L, 0);
    MOTOR_SET_PWM(&MOTOR_R, 0);
}

void MOTOR_FREE(void)
{
    HAL_GPIO_WritePin(MOTOR_L.in_port, MOTOR_L.in1_pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(MOTOR_L.in_port, MOTOR_L.in2_pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(MOTOR_R.in_port, MOTOR_R.in1_pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(MOTOR_R.in_port, MOTOR_R.in2_pin, GPIO_PIN_RESET);
    //直接设置CCR寄存器为0，关闭PWM输出,避免SET_PWN又启动电机
    __HAL_TIM_SET_COMPARE(MOTOR_L.pwm_tim, MOTOR_L.pwm_ch, 0);
    __HAL_TIM_SET_COMPARE(MOTOR_R.pwm_tim, MOTOR_R.pwm_ch, 0);
    //设置记录值
    MOTOR_L.target_pps = 0;
    MOTOR_R.target_pps = 0;
    MOTOR_L.pwm_out = 0;
    MOTOR_R.pwm_out = 0;
    free = 1;
}