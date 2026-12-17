/**
  ******************************************************************************
  * @file    menu.c
  * @brief   OLED 菜单（3 键：左/右/确认）
  ******************************************************************************
  */
#include "menu.h"
#include "key.h"
#include "oled.h"
#include "balance.h"
#include "motor.h"
#include "track.h"
#include "mpu6050.h"
#include "main.h"
#include <stdio.h>
#include <string.h>

extern MPU6050_typedef mpu;

/* ---------------- 页面 ---------------- */
#define PAGE_MAIN   0
#define PAGE_MODE   1
#define PAGE_PARAM  2
#define PAGE_INFO   3

static uint8_t page    = PAGE_MAIN;
static uint8_t cursor  = 0;
static uint8_t editing = 0;
static char    line[24];

/* ---------------- 模式表 ---------------- */
#define MODE_N  3
static const char *const mode_names[MODE_N] = { "IDLE", "BALANCE", "LINE" };

/* ---------------- 参数表 ---------------- */
typedef struct
{
    const char *name;
    float      *val;
    float       step;
    float       min;
    float       max;
} menu_param_t;

static menu_param_t g_param[] =
{
    { "ANG_KP", &g_ang_kp,         0.5f,    0.0f,  500.0f },
    { "ANG_KD", &g_ang_kd,         0.05f,   0.0f,   50.0f },
    { "OFFSET", &g_pitch_offset,   0.1f,  -10.0f,   10.0f },
    { "SPD_KP", &g_motor_l.pid.kp, 0.002f,  0.0f,    2.0f },
    { "SPD_KI", &g_motor_l.pid.ki, 0.0002f, 0.0f,    0.5f },
    { "POS_KP", &g_pos_kp,         0.001f,  0.0f,    0.05f },
    { "TURN_KP", &g_turn_kp,       2.0f,    0.0f,  200.0f },
};

#define PARAM_N  ((uint8_t)(sizeof(g_param) / sizeof(g_param[0])))

/* ============================================================
 *  绘制
 * ============================================================ */
static void draw_main(void)
{
    OLED_PrintLine(0, "== MENU ==");
    OLED_PrintLine(1, (cursor == 0) ? "> 1 MODE"  : "  1 MODE");
    OLED_PrintLine(2, (cursor == 1) ? "> 2 PARAM" : "  2 PARAM");
    OLED_PrintLine(3, (cursor == 2) ? "> 3 INFO"  : "  3 INFO");
    OLED_PrintLine(4, "");
    OLED_PrintLine(5, "");
    OLED_PrintLine(6, "");
    OLED_PrintLine(7, "");
}

static void draw_mode(void)
{
    uint8_t i;

    OLED_PrintLine(0, "== MODE ==");
    for (i = 0; i < MODE_N; i++)
    {
        snprintf(line, sizeof(line), "%c %s", (cursor == i) ? '>' : ' ', mode_names[i]);
        OLED_PrintLine((uint8_t)(1 + i), line);
    }
    for (; i < 7; i++)
    {
        OLED_PrintLine((uint8_t)(1 + i), "");
    }
}

static void draw_param(void)
{
    uint8_t i;

    OLED_PrintLine(0, (editing != 0) ? "== PARAM (*) ==" : "== PARAM ==");

    for (i = 0; i < PARAM_N; i++)
    {
        char mark = (cursor == i) ? ((editing != 0) ? '*' : '>') : ' ';

        snprintf(line, sizeof(line), "%c%-7s%9.4f", mark, g_param[i].name, *g_param[i].val);
        OLED_PrintLine((uint8_t)(1 + i), line);
    }
    for (; i < 7; i++)
    {
        OLED_PrintLine((uint8_t)(1 + i), "");
    }
}

static void draw_info(void)
{
    snprintf(line, sizeof(line), "MODE:%s", Balance_ModeName());
    OLED_PrintLine(0, line);

    snprintf(line, sizeof(line), "PITCH:%7.2f", mpu.pitch);
    OLED_PrintLine(1, line);

    snprintf(line, sizeof(line), "POS:%8.0f", g_pos_now);
    OLED_PrintLine(2, line);

    snprintf(line, sizeof(line), "TRK:%02X E:%5d", g_track_raw, (int)Track_GetError());
    OLED_PrintLine(3, line);

    snprintf(line, sizeof(line), "L:%5ld/%5ld", (long)g_motor_l.target_pps, (long)g_motor_l.actual_pps);
    OLED_PrintLine(4, line);

    snprintf(line, sizeof(line), "R:%5ld/%5ld", (long)g_motor_r.target_pps, (long)g_motor_r.actual_pps);
    OLED_PrintLine(5, line);

    snprintf(line, sizeof(line), "PWM:%4ld/%4ld", (long)g_motor_l.pwm_out, (long)g_motor_r.pwm_out);
    OLED_PrintLine(6, line);

    snprintf(line, sizeof(line), "ANG:%6ld", (long)g_ang_out);
    OLED_PrintLine(7, line);
}

static void menu_draw(void)
{
    switch (page)
    {
        case PAGE_MAIN:  draw_main();  break;
        case PAGE_MODE:  draw_mode();  break;
        case PAGE_PARAM: draw_param(); break;
        case PAGE_INFO:  draw_info();  break;
        default: break;
    }
}

/* ============================================================
 *  对外接口
 * ============================================================ */
void Menu_Init(void)
{
    page    = PAGE_MAIN;
    cursor  = 0;
    editing = 0;

    OLED_Clear();
    menu_draw();
}

void Menu_Refresh(void)
{
    if (page == PAGE_INFO)
    {
        draw_info();
    }
}

void Menu_Task(uint8_t key_bits)
{
    if (key_bits == 0) return;

    switch (page)
    {
    /* ---------- 主菜单 ---------- */
    case PAGE_MAIN:
        if (key_bits & KEY_BIT_LEFT)  cursor = (uint8_t)((cursor + 2) % 3);
        if (key_bits & KEY_BIT_RIGHT) cursor = (uint8_t)((cursor + 1) % 3);
        if (key_bits & KEY_BIT_OK)
        {
            if (cursor == 0)      { page = PAGE_MODE;  cursor = 0; }
            else if (cursor == 1) { page = PAGE_PARAM; cursor = 0; editing = 0; }
            else                  { page = PAGE_INFO;  }
            OLED_Clear();
        }
        break;

    /* ---------- 模式选择 ---------- */
    case PAGE_MODE:
        if (key_bits & KEY_BIT_LEFT)  { if (cursor > 0) cursor--; }
        if (key_bits & KEY_BIT_RIGHT) { if (cursor < (MODE_N - 1)) cursor++; }
        if (key_bits & KEY_BIT_OK)
        {
            /* IDLE=0 / BALANCE=1 / LINE=2，与 BalMode_t 顺序一致 */
            Balance_SetMode((BalMode_t)cursor);
            page = PAGE_MAIN;
            cursor = 0;
            OLED_Clear();
        }
        break;

    /* ---------- 参数调节 ---------- */
    case PAGE_PARAM:
        if (editing != 0)
        {
            menu_param_t *p = &g_param[cursor];

            if (key_bits & KEY_BIT_LEFT)
            {
                *p->val -= p->step;
                if (*p->val < p->min) *p->val = p->min;
            }
            if (key_bits & KEY_BIT_RIGHT)
            {
                *p->val += p->step;
                if (*p->val > p->max) *p->val = p->max;
            }
            if (key_bits & KEY_BIT_OK)
            {
                editing = 0;
                /* 速度环参数同步到两个电机 */
                Motor_SetPID(g_motor_l.pid.kp, g_motor_l.pid.ki, g_motor_l.pid.kd);
            }
        }
        else
        {
            if (key_bits & KEY_BIT_LEFT)  { if (cursor > 0) cursor--; }
            if (key_bits & KEY_BIT_RIGHT) { if (cursor < (PARAM_N - 1)) cursor++; }
            if (key_bits & KEY_BIT_OK)    { editing = 1; }
        }
        break;

    /* ---------- 实时数据 ---------- */
    case PAGE_INFO:
        /* 任意键返回主菜单 */
        page = PAGE_MAIN;
        cursor = 0;
        OLED_Clear();
        break;

    default:
        page = PAGE_MAIN;
        break;
    }

    menu_draw();
}
