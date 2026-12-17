/**
  ******************************************************************************
  * @file    balance.h
  * @brief   直立环 + 状态机（平衡 / 循迹）
  *
  *   直立环（PD）：pitch 误差 + 角速度阻尼  → 目标速度 (pps)
  *   速度环（PI）：由 motor.c 的 SpeedLoop 完成：目标速度 → PWM
  *
  *   两个环都在 TIM6 的 10ms 中断里跑：
  *       先 Balance_Loop10ms()（算 target），再 SpeedLoop()（算 PWM）
  ******************************************************************************
  */
#ifndef __BALANCE_H
#define __BALANCE_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

typedef enum
{
    BAL_IDLE = 0,     /* 待机：电机不转 */
    BAL_BALANCE,      /* 平衡 */
    BAL_LINE,         /* 平衡 + 循迹 */
    BAL_FALL          /* 倒下了：已停机 */
} BalMode_t;

/* ---- 可调参数（蓝牙命令 A/B 可改）---- */
extern float   g_ang_kp;        /* 直立环 P（输出 pps / 度） */
extern float   g_ang_kd;        /* 直立环 D（输出 pps / (度/s)） */
extern float   g_pitch_offset;  /* 平衡点（度）—— 车停住时的 pitch */
extern float   g_turn_kp;       /* 循迹转向增益（pps / 100 权重） */

/* ---- 运行状态 ---- */
extern BalMode_t g_bal_mode;
extern float     g_ang_out;     /* 调试：最近一次直立环输出 */
extern uint8_t   g_track_raw;   /* 调试：上次读到的 8 位循迹值 */

/* ---- 位置环（手推回原位）---- */
extern float   g_pos_kp;        /* 位置环增益（度 / 脉冲）；0 = 关闭 */
extern float   g_pos_now;       /* 当前积分位置（脉冲，左+右平均） */
extern float   g_pos_target;    /* 目标位置（脉冲） */

void Balance_Init(void);
void Balance_Loop10ms(void);          /* 在 TIM6 中断里调（10ms） */
void Balance_SetMode(BalMode_t m);
const char *Balance_ModeName(void);

void Balance_SetAnglePID(float kp, float kd);
void Balance_SetPitchOffset(float off);
void Balance_SetTurnKp(float kp);
void Balance_SetPosKp(float kp);
void Balance_SetPosTarget(float target);
void Balance_ResetPos(void);          /* 把当前位置清零 */

#ifdef __cplusplus
}
#endif

#endif /* __BALANCE_H */
