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
#include "balance.h"
#include "menu.h"
#include <stdio.h>
#include <string.h>

/* ---------------- 接收缓冲 ---------------- */
static uint8_t  rx_byte;                 /* 中断收到的单字节 */
static uint8_t  rx_byte2;                 /* 中断收到的单字节 */
static char     rx_line[64];             /* 当前正在拼的行 */
static uint8_t  rx_len = 0;              /* 当前行长度 */
static char     cmd_buf[64];             /* 待处理的完整行 */
static volatile uint8_t cmd_ready = 0;   /* 有新命令待处理 */

/* 数据输出端口位图：bit0=USART1(有线)  bit1=USART2(蓝牙)  → 3=两个都发（默认）*/
static uint8_t  out_port = 3;

/* ---------------- 外部数据（来自 mpu6050.c / motor.c） ---------------- */
extern MPU6050_typedef mpu;                  /* main.c 里定义 */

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
    HAL_UART_Receive_IT(&huart2, &rx_byte2, 1);
}

/* ============================================================
 *  USART1 中断服务函数
 *  （CubeMX 里没勾 USART1 global interrupt → stm32f4xx_it.c 里没有它 → 这里补）
 * ============================================================ */
void USART1_IRQHandler(void)
{
    HAL_UART_IRQHandler(&huart1);
}

/* ============================================================
 *  串口接收完成回调（逐字节）
 *  ⚠️ 如果工程里别处已经定义了 HAL_UART_RxCpltCallback，请把这段合并过去
 * ============================================================ */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    char c;

    if (huart->Instance == USART1)
    {
        c = (char)rx_byte;
        HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
    }
    else if (huart->Instance == USART2)
    {
        c = (char)rx_byte2;
        HAL_UART_Receive_IT(&huart2, &rx_byte2, 1);
    }
    else
    {
        return;
    }

    /* 下面原样不动 */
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
        rx_len = 0;
    }
}

/* ============================================================
 *  发送一帧
 * ============================================================ */
void Host_SendFrame(void)
{
    char buf[100];
    int n = snprintf(buf, sizeof(buf),
           "%ld,%ld,%ld,%ld,%ld,%ld,%.2f,%.2f,%.1f,%.1f,%.1f\r\n",
           (long)MOTOR_L.target_pps,
           (long)MOTOR_L.actual_pps,
           (long)MOTOR_L.pwm_out,
           (long)MOTOR_R.target_pps,
           (long)MOTOR_R.actual_pps,
           (long)MOTOR_R.pwm_out,
           mpu.pitch,
           mpu.roll,
           mpu.gx_dps,
           mpu.gy_dps,
           mpu.gz_dps);

    if (n <= 0)
    {
        return;
    }

    /* 按 out_port 决定发哪个口：1=有线 2=蓝牙 3=两个 */
    if (out_port & 1u)
    {
        HAL_UART_Transmit(&huart1, (uint8_t *)buf, (uint16_t)n, 10);
    }
    if (out_port & 2u)
    {
        HAL_UART_Transmit(&huart2, (uint8_t *)buf, (uint16_t)n, 10);
    }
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

        MOTOR_SET_TARGET(&MOTOR_L, vL);
        MOTOR_SET_TARGET(&MOTOR_R, vR);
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

        MOTOR_SET_PID(kp, ki, kd);
        break;
    }

    /* ---- A,kp,kd : 直立环 PD ---- */
    case 'A':
    case 'a':
    {
        const char *s = p + 1;
        float kp, kd;

        if (*s == ',' || *s == ' ') s++;
        kp = parse_float(s, &s);

        if (*s != ',') break;
        s++;
        kd = parse_float(s, &s);

        ang_kp = kp;                          /* 直立环 PD */
        ang_kd = kd;
        Menu_Refresh();                       /* 参数变了 → 刷一下 OLED */
        break;
    }

    /* ---- B,offset : 平衡点（度）---- */
    case 'B':
    case 'b':
    {
        const char *s = p + 1;
        if (*s == ',' || *s == ' ') s++;
        pitch_offset = parse_float(s, &s);    /* 平衡点 */
        break;
    }

    /* ---- M,0/1/2 : 0=FREE(待机) 1=RUN(平衡) 2=STOP(停止) ---- */
    case 'M':
    case 'm':
    {
        const char *s = p + 1;
        int m;

        if (*s == ',' || *s == ' ') s++;
        m = (int)parse_float(s, &s);

        if (m == 0)      BAL_FREE();
        else if (m == 1) BAL_Lieeeeee();
        else if (m == 2) BAL_STOP();
        break;
    }

    /* ---- O,1/2/3 : 数据输出端口  1=有线(USART1) 2=蓝牙(USART2) 3=两个 ---- */
    case 'O':
    case 'o':
    {
        const char *s = p + 1;
        int m;

        if (*s == ',' || *s == ' ') s++;
        m = (int)parse_float(s, &s);

        if (m >= 1 && m <= 3) out_port = (uint8_t)m;
        break;
    }

    /* ---- Q : 位置环增益（还没做 → 暂时忽略）---- */
    case 'Q':
    case 'q':
        break;

    /* ---- Z : 位置清零（还没做 → 暂时忽略）---- */
    case 'Z':
    case 'z':
        break;

    /* ---- S : 急停 ---- */
    case 'S':
    case 's':
        MOTOR_STOP();
        break;

    /* ---- C : 重置 PID ---- */
    case 'C':
    case 'c':
        MOTOR_RESET_PID();
        break;

    default:
        break;
    }
}
