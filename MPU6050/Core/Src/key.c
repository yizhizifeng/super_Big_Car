#include "key.h"
#include "main.h"

#define KEY_N   3

/* 按键索引：0 = 确认(PA0)，1 = 左(PB1)，2 = 右(PB12) */
static uint8_t  raw_last[KEY_N]  = {0, 0, 0};
static uint8_t  stable[KEY_N]    = {0, 0, 0};
static uint32_t t_change[KEY_N]  = {0, 0, 0};

static uint8_t key_read(uint8_t i)
{
    GPIO_PinState s;

    switch (i)
    {
        case 0:  s = HAL_GPIO_ReadPin(KEY1_GPIO_Port, KEY1_Pin);  break;  /* PA0 */
        case 1:  s = HAL_GPIO_ReadPin(KEY2_GPIO_Port, KEY2_Pin);  break;  /* PB1 */
        default: s = HAL_GPIO_ReadPin(KEY3_GPIO_Port, KEY3_Pin);  break;  /* PB12 */
    }

    return (s == GPIO_PIN_RESET) ? 1u : 0u;   /* 上拉：低电平 = 按下 */
}

void Key_Init(void)
{
    GPIO_InitTypeDef gi = {0};
    uint8_t i;

    /* PB1 / PB12：上拉输入（如果 CubeMX 里没配，这里补上） */
    gi.Pin  = GPIO_PIN_1 | GPIO_PIN_12;
    gi.Mode = GPIO_MODE_INPUT;
    gi.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOB, &gi);

    for (i = 0; i < KEY_N; i++)
    {
        raw_last[i] = 0;
        stable[i]   = 0;
        t_change[i] = 0;
    }
}

uint8_t Key_Scan(void)
{
    uint8_t  ev  = 0;
    uint32_t now = HAL_GetTick();
    uint8_t  i;

    for (i = 0; i < KEY_N; i++)
    {
        uint8_t r = key_read(i);

        if (r != raw_last[i])
        {
            raw_last[i] = r;
            t_change[i] = now;
        }
        else if ((now - t_change[i]) >= 20u)
        {
            if (r == 1u && stable[i] == 0u)
            {
                stable[i] = 1u;
                ev |= (uint8_t)(1u << i);
            }
            else if (r == 0u)
            {
                stable[i] = 0u;
            }
        }
    }

    return ev;
}
