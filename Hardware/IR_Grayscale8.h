/*
 * 八路灰度巡线模块驱动 (CD4051多路复用器)
 * 硬件: 8路数字灰度模块, 内部CD4051选择通道
 * 接线:
 *   OUT = PA14 (GPIO输入, 上拉)  ← CD4051 COM 输出
 *   AD0 = PB19 (GPIO输出)        ← 通道选择 A (最低位)
 *   AD1 = PA7  (GPIO输出)        ← 通道选择 B
 *   AD2 = PB24 (GPIO输出)        ← 通道选择 C (最高位)
 * 通道映射:
 *   AD2:AD1:AD0 = 000 → X1 (最左)
 *   AD2:AD1:AD0 = 001 → X2
 *   ...
 *   AD2:AD1:AD0 = 111 → X8 (最右)
 * 实测极性：黑线=1，白底=0
 */
#ifndef _IR_GRAYSCALE8_H_
#define _IR_GRAYSCALE8_H_

#include "ti_msp_dl_config.h"

/* 8路原始GPIO电平：1=黑线，0=白底 */
extern uint8_t gray_raw[8];

/* 8路控制语义：1=检测到黑线，0=白底 */
extern uint8_t gray_line[8];

void Gray8_Init(void);
void Gray8_ReadAll(uint8_t result[8]);

#endif
