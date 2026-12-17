/**
  ******************************************************************************
  * @file    menu.c
  * @brief   OLED 菜单（3 键：左/右/确认）
  *
  *   流程：  MENU(只有 MODE) → 模式列表(4 个) → 运行页(模式名 + 实时参数)
  *
  *   光标：光标所在那一行的【左右两边】用 'I' 当作竖线
  *         （字库 0x20~0x5A 里没有 '|'，所以用 'I' 代替）
  ******************************************************************************
  */
#include "menu.h"
#include "key.h"
#include "oled.h"
#include "main.h"
#include "motor.h"
#include "mpu6050.h"
#include "balance.h"
#include <stdio.h>

/* ============================================================
 *  数据来源
 * ============================================================ */
extern MPU6050_typedef mpu;     /* main.c 里定义：mpu.pitch / mpu.gy_dps */

/* ============================================================
 *  页面
 * ============================================================ */
#define PAGE_MENU   0
#define PAGE_MODES  1
#define PAGE_RUN    2

static uint8_t page     = PAGE_MENU;
static uint8_t cursor   = 0;
static uint8_t cur_mode = 0;
static char    line[24];

/* 4 个任务模式的名字（<= 16 字符，全大写）*/
static const char *const mode_names[] =
{
    "1 POS HOLD",
    "2 TRACK ABCD",
    "3 TRACK 4LAP",
    "4 REC/REPLAY",
};
#define MODE_N ((uint8_t)(sizeof(mode_names) / sizeof(mode_names[0])))

/* ============================================================
 *  绘制
 * ============================================================ */

/* 光标行：两边画 'I' 当竖线，文字占中间 19 个字符 */
static void draw_cursor_line(uint8_t row, const char *text)
{
    snprintf(line, sizeof(line), "I%-19sI", text);   /* 1 + 19 + 1 = 21 */
    OLED_PrintLine(row, line);
}

/* ---------- 主菜单：只有 MODE ---------- */
static void draw_menu(void)
{
    uint8_t r;

    OLED_PrintLine(0, "== MENU ==");
    draw_cursor_line(1, "> MODE");

    for (r = 2; r < 8; r++)   /* 清掉后面的行 */
    {
        OLED_PrintLine(r, "");
    }
}

/* ---------- 模式列表：4 个 ---------- */
static void draw_modes(void)
{
    uint8_t i;

    OLED_PrintLine(0, "== MODE ==");

    for (i = 0; i < MODE_N; i++)
    {
        if (cursor == i)
        {
            snprintf(line, sizeof(line), "> %s", mode_names[i]);
            draw_cursor_line((uint8_t)(1 + i), line);
        }
        else
        {
            snprintf(line, sizeof(line), "   %s", mode_names[i]);
            OLED_PrintLine((uint8_t)(1 + i), line);
        }
    }

    for (; i < 7; i++)
    {
        OLED_PrintLine((uint8_t)(1 + i), "");
    }
}

/* ---------- 运行页：模式名 + 参数（只在按键 / 参数修改时刷新） ---------- */
static void draw_run(void)
{
    uint8_t r;

    OLED_PrintLine(0, mode_names[cur_mode]);

    snprintf(line, sizeof(line), "KP   %7.2f", ang_kp);
    OLED_PrintLine(1, line);

    snprintf(line, sizeof(line), "KD   %7.2f", ang_kd);
    OLED_PrintLine(2, line);

    for (r = 3; r < 8; r++)
    {
        OLED_PrintLine(r, "");
    }
}

static void menu_draw(void)
{
    switch (page)
    {
        case PAGE_MENU:  draw_menu();  break;
        case PAGE_MODES: draw_modes(); break;
        case PAGE_RUN:   draw_run();   break;
        default: break;
    }
}

/* ============================================================
 *  对外接口
 * ============================================================ */
void Menu_Init(void)
{
    page     = PAGE_MENU;
    cursor   = 0;
    cur_mode = 0;

    OLED_Clear();
    menu_draw();
}

void Menu_Refresh(void)
{
    /* 只有运行页的数据在变 */
    if (page == PAGE_RUN)
    {
        draw_run();
    }
}

void Menu_Task(uint8_t key_bits)
{
    if (key_bits == 0) return;

    switch (page)
    {
    /* ---------- 主菜单：只有确认键能用 ---------- */
    case PAGE_MENU:
        if (key_bits & KEY_BIT_OK)
        {
            page   = PAGE_MODES;
            cursor = 0;
            OLED_Clear();
        }
        break;

    /* ---------- 模式列表 ---------- */
    case PAGE_MODES:
        if (key_bits & KEY_BIT_LEFT)  { if (cursor > 0) cursor--; }
        if (key_bits & KEY_BIT_RIGHT) { if (cursor < (MODE_N - 1)) cursor++; }

        if (key_bits & KEY_BIT_OK)
        {
            cur_mode = cursor;
            BAL_Lieeeeee();              /* ← 现在 4 个模式都先进"平衡" */
            page = PAGE_RUN;
            OLED_Clear();
        }
        break;

    /* ---------- 运行页 ---------- */
    case PAGE_RUN:
        if (key_bits & KEY_BIT_OK)       /* 确认 = 停止 + 返回 */
        {
            BAL_STOP();
            page   = PAGE_MODES;
            cursor = cur_mode;
            OLED_Clear();
        }
        break;

    default:
        page = PAGE_MENU;
        break;
    }

    menu_draw();
}
