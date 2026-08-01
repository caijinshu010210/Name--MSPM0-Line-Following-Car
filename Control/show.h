#ifndef __SHOW_H
#define __SHOW_H
#include "board.h"

extern float Velocity_Left, Velocity_Right;  // 实际速度
extern float turn_diff;                       // 转向差值
void oled_show(void);
void ovl_offline_show(void);
void APP_Show(void);
void DataScope(void);

#endif
