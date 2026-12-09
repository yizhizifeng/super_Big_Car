/**
 ******************************************************************************
 * @file    oled.h
 * @brief   SSD1306 0.96 寸 OLED 驱动（软件 I2C，PB8=SCL, PB9=SDA）
 ******************************************************************************
 */
#ifndef __OLED_H
#define __OLED_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

/* SSD1306 的 7 位 I2C 地址 */
#define OLED_I2C_ADDR7   0x3C

/* 兼容旧的宏名 */
#define OLED_ADDR_3C   (0x3C << 1)
#define OLED_ADDR_3D   (0x3D << 1)

#define OLED_WIDTH     128U
#define OLED_HEIGHT    64U
#define OLED_PAGES     (OLED_HEIGHT / 8U)
#define OLED_LINE_W    21U

uint8_t OLED_Init(I2C_HandleTypeDef *hi2c);
void    OLED_Clear(void);
void    OLED_WriteString(uint8_t page, uint8_t col, const char *str);
void    OLED_PrintLine(uint8_t page, const char *str);

/* 心跳保活：每 3~5 秒调用一次，防止意外黑屏 / 总线卡死
 * 返回 1 = 正常，0 = 触发了重新初始化 */
uint8_t OLED_KeepAlive(void);

#ifdef __cplusplus
}
#endif

#endif /* __OLED_H */