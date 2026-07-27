/*
 * 继电器/电磁铁控制模块
 * PA26 = 按键输入 (内部上拉, 按下=0)
 * PA27 = 继电器输出 (推挽, 低电平触发吸合)
 */
#ifndef _RELAY_H_
#define _RELAY_H_

#include <stdint.h>
#include <stdbool.h>

void Relay_Init(void);
void Relay_ForceOff(void);
void Relay_ButtonTask(void);

#endif
