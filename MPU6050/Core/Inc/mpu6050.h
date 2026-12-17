/**
 ******************************************************************************
 * @file    mpu6050.h
 * @brief   MPU6050 六轴传感器驱动 + 互补滤波姿态解算（改进版）
 *          STM32F407VET6 + HAL + 硬件 I2C1 (PB6=SCL, PB7=SDA)
 *
 * 相比初版的改进：
 *   ① 陀螺仪零偏校准（消除静止漂移）
 *   ② pitch/roll 初始化（上电即准，不用等 3 秒收敛）
 *   ③ 加速度模长检查（剧烈加速时不用错误数据）
 *   ④ 姿态解算与参数解耦，dt 由调用者实测传入
 ******************************************************************************
 */
#ifndef __MPU6050_H
#define __MPU6050_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

/* ---- I2C 从机地址（HAL 用 8 位地址） ---- */
#define MPU6050_ADDR            (0x68 << 1)

/* ---- 寄存器 ---- */
#define MPU6050_REG_SMPLRT_DIV   0x19
#define MPU6050_REG_CONFIG       0x1A
#define MPU6050_REG_GYRO_CONFIG  0x1B
#define MPU6050_REG_ACCEL_CONFIG 0x1C
#define MPU6050_REG_ACCEL_XOUT_H 0x3B
#define MPU6050_REG_PWR_MGMT_1   0x6B
#define MPU6050_REG_WHO_AM_I     0x75

/* ---- 量程选择（改这里要同时改下面的 SCALE） ---- */
/* 陀螺仪：0x00=±250  0x08=±500  0x10=±1000  0x18=±2000  */
#define MPU6050_GYRO_FS        0x10        /* ±1000 °/s —— 抗饱和优先 */
#define MPU6050_GYRO_SCALE     32.8f       /* ±1000 °/s 对应 32.8 LSB/(°/s) */

/* 加速度：0x00=±2g  0x08=±4g  0x10=±8g  0x18=±16g */
#define MPU6050_ACCEL_FS       0x00        /* ±2g */
#define MPU6050_ACCEL_SCALE    16384.0f

/* ---- 互补滤波系数 ---- */
#define MPU6050_ALPHA          0.98f       /* 陀螺仪权重（0.95~0.99） */

/* ---- 数据结构 ---- */
typedef struct
{
    /* 原始值 */
    int16_t ax, ay, az;      /* 加速度 */
    int16_t gx, gy, gz;      /* 角速度 */
    int16_t temp_raw;        /* 温度原始值 */

    /* 陀螺仪零偏（校准后写入，读数据时自动减掉） */
    float gx_bias, gy_bias, gz_bias;

    /* 换算后的物理量 */
    float ax_g, ay_g, az_g;      /* g */
    float gx_dps, gy_dps, gz_dps;/* °/s（已扣除零偏） */
    float temp_c;                /* ℃ */

    /* 姿态角（互补滤波输出） */
    float pitch;             /* 俯仰角 ° */
    float roll;              /* 横滚角 ° */
} MPU6050_typedef;

/* ---- 接口 ---- */

/**
 * @brief  初始化 MPU6050（配置量程、滤波、退出睡眠）
 * @retval 1 = 成功，0 = 失败
 */
uint8_t MPU6050_Init(I2C_HandleTypeDef *hi2c);

/**
 * @brief  读一次全部数据并换算成物理量
 * @retval 1 = 成功，0 = I2C 读失败
 */
uint8_t MPU6050_ReadAll(MPU6050_typedef *d);

/**
 * @brief  陀螺仪零偏校准 —— 必须在【完全静止】时调用
 * @param  n  采样次数，建议 200~500
 * @retval 1 = 成功，0 = 读数失败
 *
 * 用法：上电后把板子平放不动，调用一次，约 1~2 秒
 */
uint8_t MPU6050_CalibrateGyro(MPU6050_typedef *d, uint16_t n);

/**
 * @brief  用当前加速度值初始化 pitch/roll
 *         避免上电时角度从 0 慢慢爬升
 *         调用前需要先 MPU6050_ReadAll() 一次
 */
void MPU6050_InitAttitude(MPU6050_typedef *d);

/**
 * @brief  互补滤波更新姿态角
 * @param  dt  本次与上次调用的【实际】时间间隔（秒）
 *             必须实测，不能用固定值
 */
void MPU6050_UpdateAttitude(MPU6050_typedef *d, float dt);

#ifdef __cplusplus
}
#endif

#endif /* __MPU6050_H */
