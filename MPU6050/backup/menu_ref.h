/**
  ******************************************************************************
  * @file    menu.h
  * @brief   OLED 菜单（3 键：左/右/确认）
  *
  *   主菜单
  *     ├─ MODE  : 选择发车模式（IDLE / BALANCE / LINE）
  *     ├─ PARAM : 调节参数（直立环 PD / 平衡点 / 速度环 PI / 位置环 / 循迹）
  *     └─ INFO  : 实时数据
  *
  *   操作：
  *     左/右 = 移动光标（或减小/增大数值）
  *     确认  = 进入 / 开始编辑 / 结束编辑
  ******************************************************************************
  */
#ifndef __MENU_H
#define __MENU_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

void Menu_Init(void);
void Menu_Task(uint8_t key_bits);   /* 主循环里调：传 Key_Scan() 的结果 */
void Menu_Refresh(void);            /* 周期调（~500ms）：刷 INFO 页数据 */

#ifdef __cplusplus
}
#endif

#endif /* __MENU_H */
