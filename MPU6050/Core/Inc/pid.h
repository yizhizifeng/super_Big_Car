#ifndef _PID_H_
#define _PID_H_

typedef struct {
    float kp,ki,kd;   //系数
    float out_max,out_min;  //输出最大值，最小值
    float e0,e1,e2;  //误差
    float out;  //输出
} PID_typedef;

void PID_Init(PID_typedef *pid, float kp, float ki, float kd,float out_max,float out_min);
void PID_SetLimits(PID_typedef *pid, float out_max, float out_min);
void PID_Reset(PID_typedef *pid);
float PID_Calc(PID_typedef *pid,float target,float actual);

#endif /* _PID_H_ */