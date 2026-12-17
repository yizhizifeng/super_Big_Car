#include "balance.h"
#include "motor.h"
#include "mpu6050.h"
#include "main.h"

#define ANG_OUT_MAX      2000.0f   /* 直立环输出限幅（脉冲）*/
#define FALL_ANGLE       40.0f        /* 倾倒角度阈值（°）*/
#define BALANCE_FREE       0
#define BALANCE_Lieeeeee   1
#define BALANCE_STOP       2

extern MPU6050_typedef mpu;         /* 姿态：mpu.pitch */

float ang_kp = 30.0f;        /* 直立环 P */
float ang_kd = 1.0f;        /* 直立环 D */
float ang_out = 0.0f;
float pitch_offset = 0.0f;    /* 姿态零点偏移*/   

uint8_t state = BALANCE_FREE;

void BAL_Lieeeeee(void)   
{ 
    MOTOR_RESET_PID();
    state=BALANCE_Lieeeeee; 
}
void BAL_FREE(void)       { state=BALANCE_FREE; }
void BAL_STOP(void)       { state=BALANCE_STOP; }

void BAL_LOOP(void)
{
    float ang_err = mpu.pitch - pitch_offset;

    if(state==BALANCE_FREE)
    {
      MOTOR_FREE();
    }
    else if(state==BALANCE_Lieeeeee)
    {
        if(ang_err > FALL_ANGLE ||ang_err < -FALL_ANGLE)
        {
            state = BALANCE_STOP;
            MOTOR_STOP();
            return;
        }
        ang_out = ang_kp * ang_err + ang_kd * mpu.gy_dps;
        if (ang_out >  ANG_OUT_MAX) ang_out =  ANG_OUT_MAX;
        if (ang_out < -ANG_OUT_MAX) ang_out = -ANG_OUT_MAX;

        MOTOR_SET_TARGET(&MOTOR_L, (int32_t)ang_out);
        MOTOR_SET_TARGET(&MOTOR_R, (int32_t)ang_out);
    }
    else if(state==BALANCE_STOP)
    {
       MOTOR_STOP();
    }
}