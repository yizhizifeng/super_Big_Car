/**
 ******************************************************************************
 * @file    soft_i2c.h
 * @brief   软件模拟 I2C（GPIO 位操作），用于绕开 F4 硬件 I2C 外设的兼容性问题
 *
 * 引脚：
 *   SCL = PB8
 *   SDA = PB9
 *
 * 使用方式：
 *   SI2C_Init();
 *   SI2C_WriteReg(0x3C, 0x00, &cmd, 1);        // 写 1 字节命令
 *   SI2C_ReadRegs(0x68, 0x3B, buf, 14);        // 从 0x3B 连读 14 字节
 ******************************************************************************
 */
#ifndef __SOFT_I2C_H
#define __SOFT_I2C_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

/* 引脚定义 */
#define SI2C_SCL_PIN     GPIO_PIN_8
#define SI2C_SDA_PIN     GPIO_PIN_9
#define SI2C_PORT        GPIOB
#define SI2C_GPIO_CLK()  __HAL_RCC_GPIOB_CLK_ENABLE()

/**
 * @brief  初始化 PB8/PB9 为开漏输出
 */
void SI2C_Init(void);

/**
 * @brief  写寄存器（先发寄存器地址，再发数据）
 * @retval 1=成功 0=NACK
 */
uint8_t SI2C_WriteReg(uint8_t dev7, uint8_t reg, const uint8_t *buf, uint16_t len);

/**
 * @brief  读寄存器（先写寄存器地址，再重复起始读数据）
 * @retval 1=成功 0=NACK
 */
uint8_t SI2C_ReadRegs(uint8_t dev7, uint8_t reg, uint8_t *buf, uint16_t len);

/**
 * @brief  探测设备是否应答
 * @retval 1=有应答 0=无应答
 */
uint8_t SI2C_Probe(uint8_t dev7);

#ifdef __cplusplus
}
#endif

#endif /* __SOFT_I2C_H */
