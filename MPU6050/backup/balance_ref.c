/**
  ******************************************************************************
  * @file    balance.c
  * @brief   直立环（PD）+ 状态机 + 循迹差速
  *
  *   输出链路：
  *       pitch/gy  ──PD──▶  目标速度 (pps)  ──SpeedLoop(PI)──▶  PWM
  *
  *   ⚠️ BAL_SIGN：如果"车往前倾、轮子往后转"（越倾越倒）→ 改成 -1.0f
  ******************************************************************************
  */
#include "balance.h"
#include "mpu6050.h"
#include "motor.h"
#include "track.h"
#include "main.h"

extern MPU6050_typedef mpu;   /* main.c 里定义 */

/* ============================================================
 *  可调参数（初始保守值，靠 A/B 命令在线调）
 * ============================================================ */
float g_ang_kp       = 6.0f;    /* 直立环 P */
float g_ang_kd       = 0.25f;   /* 直立环 D */
float g_pitch_offset = 0.0f;    /* 平衡点（度） */
float g_turn_kp      = 30.0f;   /* 循迹转向增益 */
float g_ang_out      = 0.0f;    /* 调试 */

/* ---- 位置环 ---- */
float g_pos_kp       = 0.0f;    /* 0 = 关闭；建议 0.001~0.01 */
float g_pos_now      = 0.0f;    /* 当前积分位置（脉冲） */
float g_pos_target   = 0.0f;    /* 目标位置（脉冲） */

/* ============================================================
 *  内部常量
 * ============================================================ */
#define ANG_OUT_MAX     1500.0f   /* 直立环输出限幅（pps） */
#define FALL_ANGLE      40.0f     /* 倾角超过它判为倒下 */
#define BAL_SIGN        (+1.0f)   /* 符号：反了就改 -1.0f */
#define POS_CORR_MAX    5.0f      /* 位置环对平衡点的最大修正（度） */

/* ============================================================
 *  状态
 * ============================================================ */
BalMode_t g_bal_mode  = BAL_IDLE;
uint8_t   g_track_raw = 0;

/* ============================================================
 *  初始化 / 参数设置
 * ============================================================ */
void Balance_Init(void)
{
    g_bal_mode  = BAL_IDLE;
    g_ang_out   = 0.0f;
    g_track_raw = 0;
    g_pos_now   = 0.0f;
    g_pos_target = 0.0f;
}

void Balance_SetMode(BalMode_t m)
{
    g_bal_mode = m;
}

const char *Balance_ModeName(void)
{
    switch (g_bal_mode)
    {
        case BAL_IDLE:    return "IDLE";
        case BAL_BALANCE: return "BALANCE";
        case BAL_LINE:    return "LINE";
        case BAL_FALL:    return "FALL";
        default:          return "?";
    }
}

void Balance_SetAnglePID(float kp, float kd)
{
    g_ang_kp = kp;
    g_ang_kd = kd;
}

void Balance_SetPitchOffset(float off)
{
    g_pitch_offset = off;
}

void Balance_SetTurnKp(float kp)
{
    g_turn_kp = kp;
}

void Balance_SetPosKp(float kp)
{
    g_pos_kp = kp;
}

void Balance_SetPosTarget(float target)
{
    g_pos_target = target;
}

void Balance_ResetPos(void)
{
    g_pos_now    = 0.0f;
    g_pos_target = 0.0f;
}

/* ============================================================
 *  直立环 —— TIM6 中断里每 10ms 调一次
 * ============================================================ */
void Balance_Loop10ms(void)
{
    float raw_err, err, out, pos_corr;
    int32_t tgtL, tgtR;

    g_track_raw = Track_Raw();   /* 总是更新（OLED 显示用） */

    /* ---- 待机：高阻滑行（轮子可自由转）---- */
    if (g_bal_mode == BAL_IDLE)
    {
        Motor_CoastAll();
        return;
    }

    /* ---- 位置积分（10ms，单位：脉冲）---- */
    g_pos_now += 0.5f * (float)(g_motor_l.actual_pps + g_motor_r.actual_pps) * 0.01f;

    /* ---- 位置环：用位置误差修正平衡点 ---- */
    pos_corr = 0.0f;
    if (g_pos_kp != 0.0f)
    {
        pos_corr = g_pos_kp * (g_pos_now - g_pos_target);
        if (pos_corr >  POS_CORR_MAX) pos_corr =  POS_CORR_MAX;
        if (pos_corr < -POS_CORR_MAX) pos_corr = -POS_CORR_MAX;
    }

    /* ---- 倒下保护（用未修正的倾角判断）---- */
    raw_err = mpu.pitch - g_pitch_offset;
    if (raw_err > FALL_ANGLE || raw_err < -FALL_ANGLE)
    {
        g_bal_mode = BAL_FALL;
        Motor_SetTarget(0, 0);
        return;
    }

    /* ---- 直立环（PD）----
     * P：角度偏差 → 追着倾斜方向跑
     * D：角速度  gy → 阻尼，抑制振荡
     */
    err = raw_err - pos_corr;
    out = BAL_SIGN * (g_ang_kp * err + g_ang_kd * mpu.gy_dps);

    if (out >  ANG_OUT_MAX) out =  ANG_OUT_MAX;
    if (out < -ANG_OUT_MAX) out = -ANG_OUT_MAX;
    g_ang_out = out;

    tgtL = (int32_t)out;
    tgtR = (int32_t)out;

    /* ---- 循迹：差速转向 ---- */
    if (g_bal_mode == BAL_LINE)
    {
        int16_t e = Track_GetError();      /* -350 ~ +350，1000 = 丢线 */

        if (e < 900)
        {
            int32_t turn = (int32_t)(g_turn_kp * (float)e / 100.0f);
            tgtL += turn;
            tgtR -= turn;
        }
    }

    Motor_SetTarget(tgtL, tgtR);
}
