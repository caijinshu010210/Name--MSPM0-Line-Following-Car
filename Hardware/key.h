/*
 * 按键驱动头文件
 * 按键连接: PA25 (低电平有效)
 */
#ifndef _KEY_H
#define _KEY_H
#include "ti_msp_dl_config.h"
#include "board.h"

/* 按键状态枚举 */
typedef enum {
    USEKEY_stateless,      // 无操作
    USEKEY_single_click,   // 单击
    USEKEY_double_click,   // 双击
    USEKEY_long_click      // 长按
} UserKeyState_t;

UserKeyState_t key_scan(uint16_t freq);

#endif
