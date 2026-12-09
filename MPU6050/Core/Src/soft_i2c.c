/**
 ******************************************************************************
 * @file    soft_i2c.c
 * @brief   软件模拟 I2C（PB8=SCL, PB9=SDA）
 *
 * 说明：
 *   - 两个引脚配置为开漏输出，靠模块自带的 4.7K 上拉电阻拉高
 *   - 读取 SDA 时直接读 IDR，开漏输出模式下 IDR 反映真实引脚电平
 *   - 速度约 100kHz（每半周期约 5us）
 ******************************************************************************
 */
#include "soft_i2c.h"

/* ---------------- 引脚操作宏 ---------------- */
#define SCL_H()   HAL_GPIO_WritePin(SI2C_PORT, SI2C_SCL_PIN, GPIO_PIN_SET)
#define SCL_L()   HAL_GPIO_WritePin(SI2C_PORT, SI2C_SCL_PIN, GPIO_PIN_RESET)
#define SDA_H()   HAL_GPIO_WritePin(SI2C_PORT, SI2C_SDA_PIN, GPIO_PIN_SET)
#define SDA_L()   HAL_GPIO_WritePin(SI2C_PORT, SI2C_SDA_PIN, GPIO_PIN_RESET)
#define SDA_READ() HAL_GPIO_ReadPin(SI2C_PORT, SI2C_SDA_PIN)

/* ---------------- 延时：约 2.5us @168MHz ---------------- */
static void i2c_delay(void)
{
    volatile uint32_t n = 42;
    while (n--)
    {
        __NOP();
    }
}

/* ---------------- 初始化 ---------------- */
void SI2C_Init(void)
{
    GPIO_InitTypeDef g = {0};

    SI2C_GPIO_CLK();

    g.Pin   = SI2C_SCL_PIN | SI2C_SDA_PIN;
    g.Mode  = GPIO_MODE_OUTPUT_OD;      /* 开漏：只能拉低，靠外部上拉拉高 */
    g.Pull  = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(SI2C_PORT, &g);

    SCL_H();
    SDA_H();
    i2c_delay();
}

/* ---------------- 基本时序 ---------------- */
static void i2c_start(void)
{
    SDA_H(); i2c_delay();
    SCL_H(); i2c_delay();
    SDA_L(); i2c_delay();      /* SCL 高时 SDA 下降 = START */
    SCL_L(); i2c_delay();
}

static void i2c_stop(void)
{
    SDA_L(); i2c_delay();
    SCL_H(); i2c_delay();
    SDA_H(); i2c_delay();      /* SCL 高时 SDA 上升 = STOP */
}

/* 返回 1 表示收到 ACK（从机拉低），0 表示 NACK */
static uint8_t i2c_write_byte(uint8_t b)
{
    uint8_t i, nack;

    for (i = 0; i < 8; i++)
    {
        if (b & 0x80u) SDA_H();
        else           SDA_L();
        b = (uint8_t)(b << 1);

        i2c_delay();
        SCL_H(); i2c_delay();
        SCL_L(); i2c_delay();
    }

    /* 第 9 个时钟：释放 SDA，读从机的应答 */
    SDA_H();
    i2c_delay();
    SCL_H();
    i2c_delay();
    nack = (SDA_READ() == GPIO_PIN_SET) ? 1u : 0u;
    SCL_L();
    i2c_delay();

    return (nack == 0u) ? 1u : 0u;   /* 低电平 = ACK */
}

static uint8_t i2c_read_byte(uint8_t send_ack)
{
    uint8_t i, b = 0;

    SDA_H();
    for (i = 0; i < 8; i++)
    {
        b = (uint8_t)(b << 1);
        i2c_delay();
        SCL_H();
        i2c_delay();
        if (SDA_READ() == GPIO_PIN_SET) b |= 1u;
        SCL_L();
        i2c_delay();
    }

    /* 主机应答：ACK 拉低，NACK 保持高 */
    if (send_ack) SDA_L();
    else          SDA_H();

    i2c_delay();
    SCL_H(); i2c_delay();
    SCL_L(); i2c_delay();
    SDA_H();

    return b;
}

/* ---------------- 对外接口 ---------------- */

uint8_t SI2C_Probe(uint8_t dev7)
{
    uint8_t ok;

    i2c_start();
    ok = i2c_write_byte((uint8_t)(dev7 << 1));
    i2c_stop();

    return ok;
}

uint8_t SI2C_WriteReg(uint8_t dev7, uint8_t reg, const uint8_t *buf, uint16_t len)
{
    uint16_t i;

    i2c_start();

    if (!i2c_write_byte((uint8_t)(dev7 << 1))) { i2c_stop(); return 0; }
    if (!i2c_write_byte(reg))                  { i2c_stop(); return 0; }

    for (i = 0; i < len; i++)
    {
        if (!i2c_write_byte(buf[i])) { i2c_stop(); return 0; }
    }

    i2c_stop();
    return 1;
}

uint8_t SI2C_ReadRegs(uint8_t dev7, uint8_t reg, uint8_t *buf, uint16_t len)
{
    uint16_t i;

    i2c_start();

    if (!i2c_write_byte((uint8_t)(dev7 << 1))) { i2c_stop(); return 0; }
    if (!i2c_write_byte(reg))                  { i2c_stop(); return 0; }

    /* 重复起始，切换成读方向 */
    i2c_start();
    if (!i2c_write_byte((uint8_t)((dev7 << 1) | 1u))) { i2c_stop(); return 0; }

    for (i = 0; i < len; i++)
    {
        buf[i] = i2c_read_byte((i == (uint16_t)(len - 1u)) ? 0u : 1u);
    }

    i2c_stop();
    return 1;
}
