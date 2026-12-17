
#ifndef __MENU_H
#define __MENU_H


#include <stdint.h>

void Menu_Init(void);               /* 开机调一次：显示主菜单 */
void Menu_Task(uint8_t key_bits);   /* 主循环每 10ms 调：传 Key_Scan() 的结果 */
void Menu_Refresh(void);            /* 500ms 调一次：刷运行页的实时参数 */


#endif /* __MENU_H */
