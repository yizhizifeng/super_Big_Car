/**
  ******************************************************************************
  * @file    track.h
  * @brief   八路循迹传感器读取 + 位置误差计算
  *
  *   硬件：TRACK1~8 = PC4, PC5, PD0~PD5（GPIO 输入 + 上拉）
  *   极性：TRACK_ACTIVE_LOW = 1 → 低电平表示"压在黑线上"
  *         （如果反过来，把宏改成 0）
  ******************************************************************************
  */
#ifndef __TRACK_H
#define __TRACK_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* 1 = 低电平表示检测到黑线；0 = 高电平表示检测到黑线 */
#define TRACK_ACTIVE_LOW   1

/* 返回 8 位原始值：bit0 = TRACK1 ... bit7 = TRACK8，1 = 检测到黑线 */
uint8_t Track_Raw(void);

/* 返回位置误差：-350 ~ +350（-3.5 路 ~ +3.5 路），1000 = 丢线 */
int16_t Track_GetError(void);

#ifdef __cplusplus
}
#endif

#endif /* __TRACK_H */
