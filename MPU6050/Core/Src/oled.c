/**
 ******************************************************************************
 * @file    oled.c
 * @brief   SSD1306 0.96 寸 OLED 驱动（软件 I2C，PB8=SCL, PB9=SDA）
 *
 * 改用软件模拟 I2C，绕开 STM32F4 硬件 I2C 外设与部分 OLED 模块
 * 配合时"命令能发出去但屏不显示"的兼容性问题。
 ******************************************************************************
 */
#include "oled.h"
#include "oled_font.h"
#include "soft_i2c.h"
#include <string.h>

/* ---------------- 底层收发 ---------------- */

/* I2C 失败计数：超过阈值就重新初始化 OLDE（自愈） */
static uint16_t oled_err_cnt = 0;

/* 写命令：控制字节 0x00 表示后面跟的是命令 */
static void oled_cmd(uint8_t c)
{
  if (!SI2C_WriteReg(OLED_I2C_ADDR7, 0x00, &c, 1))
  {
    oled_err_cnt++;
  }
}

/* 写数据：控制字节 0x40 表示后面跟的是显存数据 */
static void oled_data(const uint8_t *buf, uint16_t len)
{
  if (!SI2C_WriteReg(OLED_I2C_ADDR7, 0x40, buf, len))
  {
    oled_err_cnt++;
  }
}

/* 设置写入起点：第 page 页（0~7），第 col 列（0~127） */
static void oled_set_pos(uint8_t page, uint8_t col)
{
  oled_cmd((uint8_t)(0xB0 | (page & 0x07)));
  oled_cmd((uint8_t)(0x00 | (col & 0x0F)));
  oled_cmd((uint8_t)(0x10 | ((col >> 4) & 0x0F)));
}

/* ---------------- 初始化 ---------------- */
uint8_t OLED_Init(I2C_HandleTypeDef *hi2c)
{
  static const uint8_t init_seq[] = {
    0xAE,
    0xD5, 0x80,
    0xA8, 0x3F,
    0xD3, 0x00,
    0x40,
    0x8D, 0x14,
    0x20, 0x02,
    0xA1,
    0xC8,
    0xDA, 0x12,
    0x81, 0xCF,
    0xD9, 0xF1,
    0xDB, 0x40,
    0xA4,
    0xA6,
    0x2E,
    0xAF
  };
  uint8_t i;

  (void)hi2c;

  SI2C_Init();
  HAL_Delay(50);

  if (!SI2C_Probe(OLED_I2C_ADDR7))
  {
    return 1;              /* 没找到 OLED */
  }

  HAL_Delay(100);

  for (i = 0; i < sizeof(init_seq); i++)
  {
    oled_cmd(init_seq[i]);
    HAL_Delay(1);
  }

  OLED_Clear();
  return 0;
}

/* ---------------- 清屏 ---------------- */
void OLED_Clear(void)
{
  static const uint8_t zero[OLED_WIDTH] = {0};
  uint8_t page;

  for (page = 0; page < OLED_PAGES; page++)
  {
    oled_set_pos(page, 0);
    oled_data(zero, OLED_WIDTH);
  }
  oled_set_pos(0, 0);
}

/* ---------------- 指定位置写字 ---------------- */
void OLED_WriteString(uint8_t page, uint8_t col, const char *str)
{
  uint8_t buf[OLED_WIDTH];
  uint16_t n = 0;
  uint8_t idx;

  if (page >= OLED_PAGES)
  {
    return;
  }

  while ((*str != '\0') && ((uint16_t)(col + OLED_FONT_W) <= OLED_WIDTH))
  {
    idx = (uint8_t)*str;

    if ((idx < OLED_FONT_FIRST) || (idx > OLED_FONT_LAST))
    {
      idx = ' ';
    }
    idx = (uint8_t)(idx - OLED_FONT_FIRST);

    memcpy(&buf[n], oled_font5x7[idx], OLED_FONT_W);
    n += OLED_FONT_W;
    col = (uint8_t)(col + OLED_FONT_W);

    if (n >= (OLED_WIDTH - OLED_FONT_W))
    {
      break;
    }
    str++;
  }

  if (n > 0)
  {
    oled_set_pos(page, (uint8_t)(col - n));
    oled_data(buf, n);
  }
}

/* ---------------- 整行显示 ---------------- */
void OLED_PrintLine(uint8_t page, const char *str)
{
  uint8_t buf[OLED_WIDTH];
  uint16_t n = 0;
  uint8_t idx, col = 0;

  if (page >= OLED_PAGES)
  {
    return;
  }

  while ((str[n] != '\0') && ((uint16_t)(col + OLED_FONT_W) <= OLED_WIDTH))
  {
    idx = (uint8_t)str[n];

    if ((idx < OLED_FONT_FIRST) || (idx > OLED_FONT_LAST))
    {
      idx = ' ';
    }
    idx = (uint8_t)(idx - OLED_FONT_FIRST);

    memcpy(&buf[col], oled_font5x7[idx], OLED_FONT_W);
    col = (uint8_t)(col + OLED_FONT_W);
    n++;
  }

  while (col < OLED_WIDTH)
  {
    buf[col] = 0x00;
    col++;
  }

  oled_set_pos(page, 0);
  oled_data(buf, OLED_WIDTH);
}

/* ---------------- 心跳保活 / 自愈 ----------------
 * 作用：
 *   ① 每调用一次就重发"开显示 0xAF + 对比度"，防止意外黑屏
 *   ② I2C 错误累积过多时，自动重新初始化整块屏
 *
 * 建议每 3~5 秒调用一次。
 *
 * 返回值：1 = 正常，0 = 触发了重新初始化
 */
uint8_t OLED_KeepAlive(void)
{
  /* 错误太多 → 总线可能卡死，整块重新初始化 */
  if (oled_err_cnt > 20u)
  {
    oled_err_cnt = 0;
    (void)OLED_Init(NULL);
    return 0;
  }

  /* 心跳：重发开显示 + 对比度（即使之前被意外关掉也能救回来） */
  oled_cmd(0xAF);        /* 开显示 */
  oled_cmd(0x81);        /* 设置对比度 */
  oled_cmd(0xCF);        /* 对比度值 */

  return 1;
}