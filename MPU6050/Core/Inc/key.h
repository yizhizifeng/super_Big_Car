#ifndef __KEY_H
#define __KEY_H

#include <stdint.h>

/* 三个按键（Key_Scan 返回的位图）：
 *   bit0 = 确认键  PA0（核心板板载）
 *   bit1 = 左键    PB1（底板 SW1）
 *   bit2 = 右键    PB12（底板 SW3）
 */
#define KEY_BIT_OK     0x01u
#define KEY_BIT_LEFT   0x02u
#define KEY_BIT_RIGHT  0x04u

/**
 * @brief  初始化（把 PB1/PB12 配成上拉输入，即使 CubeMX 没配也能用）
 */
void Key_Init(void);

/**
 * @brief  按键扫描（每 10ms 调用一次）
 * @retval 位图：刚按下的键（KEY_BIT_xxx 的组合）；0 = 没事件
 *
 * 硬件：上拉，按下 = 低电平；20ms 消抖
 */
uint8_t Key_Scan(void);

#endif /* __KEY_H */
