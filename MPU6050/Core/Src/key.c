#include "key.h"
#include "main.h"

/**
 * @brief  按键扫描（带 20ms 消抖，只报告"按下"这一瞬间）
 * @retval 1 = 刚按下，0 = 没事件
 *
 * 用法：每 10ms 调用一次
 *   if (Key_Pressed()) { ... }
 */
uint8_t Key_Pressed(void)
{
    static uint8_t  last_raw = 0;   /* 上次的原始电平 */
    static uint8_t  last_key = 0;   /* 上次确认的稳定状态 */
    static uint32_t t        = 0;   /* 电平变化时刻 */

    /* 上拉电路：低电平 = 按下 */
    uint8_t raw = (HAL_GPIO_ReadPin(KEY_GPIO_Port, KEY_Pin) == GPIO_PIN_RESET) ? 1u : 0u;

    /* 电平刚变化 → 重新计时，先不处理 */
    if (raw != last_raw)
    {
        last_raw = raw;
        t = HAL_GetTick();
        return 0;
    }

    /* 电平没稳定 20ms → 继续等 */
    if ((HAL_GetTick() - t) < 20u)
    {
        return 0;
    }

    /* 稳定按下（从"没按"变成"按下"）→ 报告一次 */
    if (raw == 1u && last_key == 0u)
    {
        last_key = 1u;
        return 1;
    }

    /* 稳定松开 → 复位 */
    if (raw == 0u)
    {
        last_key = 0u;
    }

    return 0;
}
