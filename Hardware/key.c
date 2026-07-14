/*
 * 按键驱动
 * 支持单击、双击、长按检测
 * 按键连接: PA25 (低电平有效, 需上拉电阻)
 */
#include "key.h"

/*
 * 读取按键电平
 * 返回: 1=按下(低电平), 0=释放(高电平)
 */
uint8_t keyValue(void) {
    return (DL_GPIO_readPins(KEY_PORT, KEY_key_PIN) & KEY_key_PIN) > 0 ? 1 : 0;
}

/*
 * 按键扫描状态机
 * 参数: freq - 调用频率 (Hz)
 * 返回: UserKeyState_t 枚举值
 *
 * 检测逻辑:
 *   1. 按下时开始计时
 *   2. 超过500ms → 长按
 *   3. 释放后0~300ms内再次按下 → 双击
 *   4. 释放后超过300ms无操作 → 单击
 */
UserKeyState_t key_scan(uint16_t freq) {
    static uint16_t time_core;          // 释放计时
    static uint16_t long_press_time;    // 按下计时
    static uint8_t press_flag = 0;      // 按下标志
    static uint8_t check_once = 0;      // 已识别标志
    float Count_time = (((float)(1.0f / (float)freq)) * 1000.0f);

    /* 上次识别完成后重置状态 */
    if (check_once) {
        press_flag = 0;
        time_core = 0;
        long_press_time = 0;
    }
    /* 按键释放后允许下次扫描 */
    if (check_once && 1 == keyValue()) check_once = 0;

    /* 按键按下检测 */
    if (0 == keyValue() && check_once == 0) {
        press_flag = 1;
        long_press_time++;
    }

    /* 长按检测 (>500ms) */
    if (long_press_time > (uint16_t)(500.0f / Count_time)) {
        check_once = 1;
        return USEKEY_long_click;
    }

    /* 释放后开始计时 */
    if (press_flag && 1 == keyValue()) {
        time_core++;
    }

    /* 双击检测 (释放后0~300ms内再次按下) */
    if (press_flag && (time_core > (uint16_t)(50.0f / Count_time) &&
                       time_core < (uint16_t)(300.0f / Count_time))) {
        if (0 == keyValue()) {
            check_once = 1;
            return USEKEY_double_click;
        }
    }
    /* 单击检测 (释放后超过300ms无操作) */
    else if (press_flag && time_core > (uint16_t)(300.0f / Count_time)) {
        check_once = 1;
        return USEKEY_single_click;
    }

    return USEKEY_stateless;
}
