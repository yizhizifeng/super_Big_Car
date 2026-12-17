/**
  ******************************************************************************
  * @file    track.c
  * @brief   八路循迹传感器读取 + 位置误差计算
  ******************************************************************************
  */
#include "track.h"
#include "main.h"

/* 读一个引脚，返回 1 = 检测到黑线 */
static uint8_t track_one(GPIO_TypeDef *port, uint16_t pin)
{
    GPIO_PinState s = HAL_GPIO_ReadPin(port, pin);
#if TRACK_ACTIVE_LOW
    return (s == GPIO_PIN_RESET) ? 1u : 0u;
#else
    return (s == GPIO_PIN_SET) ? 1u : 0u;
#endif
}

uint8_t Track_Raw(void)
{
    uint8_t v = 0;

    if (track_one(TRACK1_GPIO_Port, TRACK1_Pin)) v |= (1u << 0);
    if (track_one(TRACK2_GPIO_Port, TRACK2_Pin)) v |= (1u << 1);
    if (track_one(TRACK3_GPIO_Port, TRACK3_Pin)) v |= (1u << 2);
    if (track_one(TRACK4_GPIO_Port, TRACK4_Pin)) v |= (1u << 3);
    if (track_one(TRACK5_GPIO_Port, TRACK5_Pin)) v |= (1u << 4);
    if (track_one(TRACK6_GPIO_Port, TRACK6_Pin)) v |= (1u << 5);
    if (track_one(TRACK7_GPIO_Port, TRACK7_Pin)) v |= (1u << 6);
    if (track_one(TRACK8_GPIO_Port, TRACK8_Pin)) v |= (1u << 7);

    return v;
}

int16_t Track_GetError(void)
{
    uint8_t raw = Track_Raw();
    float wsum = 0.0f;
    float sum  = 0.0f;
    int i;

    /* 权重：-3.5, -2.5, ..., +3.5（TRACK1 最左 → TRACK8 最右）
       ⚠️ 如果装反了，把 (i - 3.5f) 改成 (3.5f - i) */
    for (i = 0; i < 8; i++)
    {
        if (raw & (1u << i))
        {
            wsum += (float)i - 3.5f;
            sum  += 1.0f;
        }
    }

    if (sum == 0.0f)
    {
        return 1000;   /* 丢线 */
    }

    return (int16_t)(wsum / sum * 100.0f);
}
