/**
 ******************************************************************************
 * @file    host_proto.c
 * @brief   上位机通信协议实现
 *
 * 接收：USART1 逐字节中断 → 行缓冲 → 命令解析
 * 发送：printf 输出 CSV 帧
 ******************************************************************************
 */
#include "host_proto.h"
#include "main.h"
#include "usart.h"
#include "motor.h"
#include "mpu6050.h"
#include <stdio.h>
#include <string.h>

/* ---------------- 接收缓冲 ---------------- */
static uint8_t  rx_byte;                 /* 中断收到的单字节 */
static char     rx_line[64];             /* 当前正在拼的行 */
static uint8_t  rx_len = 0;              /* 当前行长度 */
static char     cmd_buf[64];             /* 待处理的完整行 */
static volatile uint8_t cmd_ready = 0;   /* 有新命令待处理 */

/* ---------------- 外部数据（来自 mpu6050.c / motor.c） ---------------- */
extern MPU6050_t g_mpu;                  /* main.c 里定义 */

/* ============================================================
 *  手写浮点解析（不依赖 atof / sscanf，避免 newlib-nano 缺浮点支持）
 * ============================================================ */
static float parse_float(const char *s, const char **end)
{
    float sign = 1.0f;
    float val  = 0.0f;
    float frac = 0.1f;

    if (*s == '-')      { sign = -1.0f; s++; }
    else if (*s == '+') { s++; }

    while (*s >= '0' && *s <= '9')
    {
        val = val * 10.0f + (float)(*s - '0');
        s++;
    }

    if (*s == '.')
    {
        s++;
        while (*s >= '0' && *s <= '9')
        {
            val += (float)(*s - '0') * frac;
            frac *= 0.1f;
            s++;
        }
    }

    if (end) *end = s;
    return sign * val;
}

/* ============================================================
 *  初始化
 * ============================================================ */
void Host_Init(void)
{
    rx_len    = 0;
    cmd_ready = 0;
    HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
}

/* ============================================================
 *  串口接收完成回调（逐字节）
 *  ⚠️ 如果工程里别处已经定义了 HAL_UART_RxCpltCallback，请把这段合并过去
 * ============================================================ */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        char c = (char)rx_byte;

        if (c == '\n' || c == '\r')
        {
            if (rx_len > 0 && !cmd_ready)
            {
                memcpy(cmd_buf, rx_line, rx_len);
                cmd_buf[rx_len] = '\0';
                cmd_ready = 1;
            }
            rx_len = 0;
        }
        else if (rx_len < sizeof(rx_line) - 1)
        {
            rx_line[rx_len++] = c;
        }
        else
        {
            rx_len = 0;                 /* 超长丢弃 */
        }

        HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
    }
}

/* ============================================================
 *  发送一帧
 * ============================================================ */
void Host_SendFrame(void)
{
    printf("%ld,%ld,%ld,%ld,%ld,%ld,%.2f,%.2f,%.1f,%.1f,%.1f\r\n",
           (long)g_motor_l.target_pps,
           (long)g_motor_l.actual_pps,
           (long)g_motor_l.pwm_out,
           (long)g_motor_r.target_pps,
           (long)g_motor_r.actual_pps,
           (long)g_motor_r.pwm_out,
           g_mpu.pitch,
           g_mpu.roll,
           g_mpu.gx_dps,
           g_mpu.gy_dps,
           g_mpu.gz_dps);
}

/* ============================================================
 *  命令处理
 * ============================================================ */
void Host_Poll(void)
{
    char  *p;
    const char *e;

    if (!cmd_ready) return;

    /* 拷贝出来再清标志，避免中断来时覆写 */
    char line[64];
    memcpy(line, cmd_buf, sizeof(line));
    cmd_ready = 0;

    p = line;

    switch (p[0])
    {
    /* ---- T,1000      : 左右同时设目标速度 ---- */
    /* ---- T,1000,800  : 左 1000 / 右 800（差速转向）---- */
    case 'T':
    case 't':
    {
        const char *s = p + 1;
        int32_t vL, vR;

        if (*s == ',' || *s == ' ') s++;
        vL = (int32_t)parse_float(s, &e);

        if (*e == ',')
        {
            vR = (int32_t)parse_float(e + 1, &e);
        }
        else
        {
            vR = vL;
        }

        Motor_SetTarget(vL, vR);
        break;
    }

    /* ---- P,kp,ki,kd : 设置 PID ---- */
    case 'P':
    case 'p':
    {
        const char *s = p + 1;
        float kp, ki, kd;

        if (*s == ',' || *s == ' ') s++;
        kp = parse_float(s, &s);

        if (*s != ',') break;
        s++;
        ki = parse_float(s, &s);

        if (*s != ',') break;
        s++;
        kd = parse_float(s, &s);

        Motor_SetPID(kp, ki, kd);
        break;
    }

    /* ---- S : 急停 ---- */
    case 'S':
    case 's':
        Motor_StopAll();
        break;

    /* ---- C : 重置 PID ---- */
    case 'C':
    case 'c':
        Motor_ResetPID();
        break;

    default:
        break;
    }
}
