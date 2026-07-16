/*
 * 八路灰度巡线模块驱动 (CD4051多路复用器)
 * 硬件: 8路数字灰度模块, 内部CD4051选择通道
 * 接线:
 *   OUT = PA14 (GPIO输入, 上拉)  ← CD4051 COM 输出
 *   AD0 = PB19 (GPIO输出)        ← 通道选择 A (最低位)
 *   AD1 = PA7  (GPIO输出)        ← 通道选择 B
 *   AD2 = PB24 (GPIO输出)        ← 通道选择 C (最高位)
 * 极性 (实测确认):
 *   gray_raw[i] = 1 → 白底
 *   gray_raw[i] = 0 → 黑线
 */
#ifndef _IR_GRAYSCALE8_H_
#define _IR_GRAYSCALE8_H_

#include "ti_msp_dl_config.h"

/* 8路原始值: 0=黑线, 1=白底 (GPIO实际读数, 不反相) */
extern uint8_t gray_raw[8];
/* 8路循迹值: 1=检测到黑线, 0=白底 */
extern uint8_t gray_line[8];

/* 调试变量 (CCS Watch可观测) */
extern volatile int32_t gray_active_count;
extern volatile int32_t gray_weighted_sum;
extern volatile int32_t gray_line_error;
extern volatile float   gray_turn_correction;
extern volatile float   gray_left_target;
extern volatile float   gray_right_target;
extern volatile uint8_t gray_line_lost;

void Gray8_Init(void);
void Gray8_ReadAll(uint8_t result[8]);
void Gray8_LineTrack(void);

#endif
