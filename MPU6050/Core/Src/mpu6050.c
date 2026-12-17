/**
 ******************************************************************************
 * @file    mpu6050.c
 * @brief   MPU6050 驱动 + 互补滤波姿态解算（改进版）
 *
 * 硬件连接（F407 最小系统板）：
 *   MPU6050 VCC ── 3.3V     ⚠️ 不要接 5V
 *   MPU6050 GND ── GND
 *   MPU6050 SCL ── PB6  (I2C1_SCL)
 *   MPU6050 SDA ── PB7  (I2C1_SDA)
 ******************************************************************************
 */
#include "mpu6050.h"
#include "kalman.h"
#include <math.h>

#define RAD2DEG   57.2957795f

static I2C_HandleTypeDef *s_i2c = NULL;
static kalman_typedef s_kalman_pitch;
static kalman_typedef s_kalman_roll;

/* ---------------- 底层读写 ---------------- */
static HAL_StatusTypeDef mpu_write(uint8_t reg, uint8_t val)
{
    return HAL_I2C_Mem_Write(s_i2c, MPU6050_ADDR, reg,
                             I2C_MEMADD_SIZE_8BIT, &val, 1, 100);
}

static HAL_StatusTypeDef mpu_read(uint8_t reg, uint8_t *buf, uint16_t len)
{
    return HAL_I2C_Mem_Read(s_i2c, MPU6050_ADDR, reg,
                            I2C_MEMADD_SIZE_8BIT, buf, len, 100);
}

/* ---------------- 初始化 ---------------- */
uint8_t MPU6050_Init(I2C_HandleTypeDef *hi2c)
{
    uint8_t id = 0;

    s_i2c = hi2c;

    /* 1. 读 WHO_AM_I，确认芯片在线 */
    if (mpu_read(MPU6050_REG_WHO_AM_I, &id, 1) != HAL_OK) {
        return 0;                      /* I2C 无应答 */
    }
    if (id != 0x68) {
        return 0;                      /* 不是 MPU6050 */
    }

    /* 2. 退出睡眠，时钟源用内部 8MHz 陀螺仪振荡器 */
    mpu_write(MPU6050_REG_PWR_MGMT_1, 0x00);
    HAL_Delay(50);

    /* 3. 采样率分频：1kHz / (1+9) = 100Hz */
    mpu_write(MPU6050_REG_SMPLRT_DIV, 0x09);

    /* 4. 数字低通滤波：42Hz 带宽（与 100Hz 采样匹配） */
    mpu_write(MPU6050_REG_CONFIG, 0x03);

    /* 5. 陀螺仪量程 ±500°/s（智能车推荐，精度比 ±2000 高 4 倍） */
    mpu_write(MPU6050_REG_GYRO_CONFIG, MPU6050_GYRO_FS);

    /* 6. 加速度量程 ±2g */
    mpu_write(MPU6050_REG_ACCEL_CONFIG, MPU6050_ACCEL_FS);

    return 1;
}

/* ---------------- 读数据 ---------------- */
uint8_t MPU6050_ReadAll(MPU6050_typedef *d)
{
    uint8_t b[14];

    /* 一次连读 14 字节：加速度 6 + 温度 2 + 陀螺仪 6 */
    if (mpu_read(MPU6050_REG_ACCEL_XOUT_H, b, 14) != HAL_OK) {
        return 0;
    }

    d->ax = (int16_t)((b[0]  << 8) | b[1]);
    d->ay = (int16_t)((b[2]  << 8) | b[3]);
    d->az = (int16_t)((b[4]  << 8) | b[5]);
    d->temp_raw = (int16_t)((b[6] << 8) | b[7]);
    d->gx = (int16_t)((b[8]  << 8) | b[9]);
    d->gy = (int16_t)((b[10] << 8) | b[11]);
    d->gz = (int16_t)((b[12] << 8) | b[13]);

    /* 加速度换算（±2g: 16384 LSB = 1g） */
    d->ax_g = d->ax / MPU6050_ACCEL_SCALE;
    d->ay_g = d->ay / MPU6050_ACCEL_SCALE;
    d->az_g = d->az / MPU6050_ACCEL_SCALE;

    /* 陀螺仪换算 + 扣零偏（±1000°/s: 32.8 LSB = 1°/s，系数见 mpu6050.h） */
    d->gx_dps = ((float)d->gx - d->gx_bias) / MPU6050_GYRO_SCALE;
    d->gy_dps = ((float)d->gy - d->gy_bias) / MPU6050_GYRO_SCALE;
    d->gz_dps = ((float)d->gz - d->gz_bias) / MPU6050_GYRO_SCALE;

    /* 温度：T = raw / 340 + 36.53 */
    d->temp_c = (float)d->temp_raw / 340.0f + 36.53f;

    return 1;
}

/* ---------------- 陀螺仪零偏校准 ---------------- */
uint8_t MPU6050_CalibrateGyro(MPU6050_typedef *d, uint16_t n)
{
    int32_t sx = 0, sy = 0, sz = 0;
    uint16_t ok = 0;
    uint16_t i;

    if (n == 0) return 0;

    /* 校准时先清零，避免把上次的 bias 重复扣掉 */
    d->gx_bias = 0.0f;
    d->gy_bias = 0.0f;
    d->gz_bias = 0.0f;

    for (i = 0; i < n; i++)
    {
        if (MPU6050_ReadAll(d))
        {
            sx += d->gx;
            sy += d->gy;
            sz += d->gz;
            ok++;
        }
        HAL_Delay(5);
    }

    if (ok == 0) return 0;

    d->gx_bias = (float)sx / (float)ok;
    d->gy_bias = (float)sy / (float)ok;
    d->gz_bias = (float)sz / (float)ok;

    return 1;
}

/* ---------------- 姿态初始化 ---------------- */
void MPU6050_InitAttitude(MPU6050_typedef *d)
{
    float ax = d->ax_g, ay = d->ay_g, az = d->az_g;

    /* 直接用加速度算出的倾角作为起始值，上电即准 */
    d->pitch = atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD2DEG;
    d->roll  = atan2f( ay, az) * RAD2DEG;

    KALMAN_INIT(&s_kalman_pitch);
    s_kalman_pitch.angle = d->pitch;
    s_kalman_pitch.P[0][0] = 1.0f;

    KALMAN_INIT(&s_kalman_roll);
    s_kalman_roll.angle = d->roll;
    s_kalman_roll.P[0][0] = 1.0f;
}

/* ---------------- 互补滤波 ---------------- */
// void MPU6050_UpdateAttitude(MPU6050_typedef *d, float dt)
// {
//     float acc_pitch, acc_roll, norm;

//     /* 1. 陀螺仪积分：短期精确，但会漂移 */
//     d->pitch += d->gy_dps * dt;
//     d->roll  += d->gx_dps * dt;

//     /* 2. 加速度算倾角：长期稳定，但受振动/加速影响大 */
//     norm = sqrtf(d->ax_g * d->ax_g + d->ay_g * d->ay_g + d->az_g * d->az_g);

//     acc_pitch = atan2f(-d->ax_g,
//                        sqrtf(d->ay_g * d->ay_g + d->az_g * d->az_g)) * RAD2DEG;
//     acc_roll  = atan2f( d->ay_g, d->az_g) * RAD2DEG;

//     /* 3. 只在"只有重力"时才用加速度修正
//      *    模长偏离 1g 超过 25% 说明车子在加速/刹车，此时加速度不可信 */
//     if (fabsf(norm - 1.0f) < 0.25f)
//     {
//         d->pitch = MPU6050_ALPHA * d->pitch + (1.0f - MPU6050_ALPHA) * acc_pitch;
//         d->roll  = MPU6050_ALPHA * d->roll  + (1.0f - MPU6050_ALPHA) * acc_roll;
//     }
// }

/* ---------------- 卡尔曼滤波 ---------------- */
void MPU6050_UpdateAttitude(MPU6050_typedef *d, float dt)
{
    float acc_pitch, acc_roll, norm;

    norm=sqrtf(d->ax_g * d->ax_g + d->ay_g * d->ay_g + d->az_g * d->az_g);
    acc_pitch=atan2f(-d->ax_g, sqrtf(d->ay_g * d->ay_g + d->az_g * d->az_g)) * RAD2DEG;
    acc_roll=atan2f(d->ay_g, d->az_g) * RAD2DEG;

    if(fabsf(norm - 1.0f) < 0.25f)
    {
        s_kalman_pitch.R_measure = 0.03f;
        s_kalman_roll.R_measure = 0.03f;
    }
    else
    {
        s_kalman_pitch.R_measure = 1000.0f;
        s_kalman_roll.R_measure = 1000.0f;
    }

    d->pitch = KALMAN_UPDATE(&s_kalman_pitch, acc_pitch, d->gy_dps, dt);
    d->roll = KALMAN_UPDATE(&s_kalman_roll, acc_roll, d->gx_dps, dt);
}
