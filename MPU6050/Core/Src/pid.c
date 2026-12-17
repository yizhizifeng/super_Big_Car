#include "pid.h"

void PID_Init(PID_typedef *pid, float kp, float ki, float kd,float out_max,float out_min)
{
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->out_max = out_max;
    pid->out_min = out_min;
    pid->e0=pid->e1=pid->e2=0.0f;
    pid->out = 0.0f;
}

void PID_Reset(PID_typedef *pid)
{
    pid->e0=pid->e1=pid->e2=0.0f;
    pid->out = 0.0f;
}

float PID_Calc(PID_typedef *pid,float target,float actual)
{
    pid->e0 = target - actual;
    pid->out += pid->kp * (pid->e0 - pid->e1) 
             + pid->ki * pid->e0 
             + pid->kd * (pid->e0 - 2*pid->e1 + pid->e2);
    if(pid->out > pid->out_max) 
    {
        pid->out = pid->out_max;
    }
    if(pid->out < pid->out_min) 
    {
        pid->out = pid->out_min;
    }
    pid->e2 = pid->e1;
    pid->e1 = pid->e0;
    return pid->out;
}
