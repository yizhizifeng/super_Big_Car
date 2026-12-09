#ifndef __KEY_H
#define __KEY_H

#include <stdint.h>

/**
 * @brief  按键扫描（每 10ms 调用一次）
 * @retval 1 = 刚按下这一下，0 = 没事件
 *
 * 硬件：PA0 上拉按键（按下 = 低电平）
 */
uint8_t Key_Pressed(void);

#endif /* __KEY_H */
