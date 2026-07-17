/*
 * 编码器驱动头文件
 */
#ifndef _ENCODER_H
#define _ENCODER_H
#include "ti_msp_dl_config.h"
#include "board.h"

extern int Get_Encoder_countA, Get_Encoder_countB;

void ENCODER_PollService(void);

#endif
