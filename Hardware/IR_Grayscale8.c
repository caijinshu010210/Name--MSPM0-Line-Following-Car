/*
 * 八路灰度巡线模块驱动 (CD4051多路复用器)
 */
#include "IR_Grayscale8.h"
#include "board.h"  /* for delay_us */

/* 8路灰度原始值 (0或1, 未反相) */
uint8_t gray_raw[8];
/* 8路循迹值: 1=检测到黑线, 0=白底 (当前与gray_raw相同) */
uint8_t gray_line[8];

/*
 * 选择CD4051通道 (0~7)
 * channel: 0=X1, 1=X2, ..., 7=X8
 * AD2(C) AD1(B) AD0(A) = channel 的 bit2 bit1 bit0
 */
static void Gray8_SelectChannel(uint8_t channel)
{
    /* AD0 = PB19 (bit0) */
    if (channel & 0x01)
        DL_GPIO_setPins(GRAY_AD0_PORT, GRAY_AD0_PIN_AD0_PIN);
    else
        DL_GPIO_clearPins(GRAY_AD0_PORT, GRAY_AD0_PIN_AD0_PIN);

    /* AD1 = PA7 (bit1) */
    if (channel & 0x02)
        DL_GPIO_setPins(GRAY_AD1_PORT, GRAY_AD1_PIN_AD1_PIN);
    else
        DL_GPIO_clearPins(GRAY_AD1_PORT, GRAY_AD1_PIN_AD1_PIN);

    /* AD2 = PB24 (bit2) */
    if (channel & 0x04)
        DL_GPIO_setPins(GRAY_AD2_PORT, GRAY_AD2_PIN_AD2_PIN);
    else
        DL_GPIO_clearPins(GRAY_AD2_PORT, GRAY_AD2_PIN_AD2_PIN);
}

/*
 * 读取当前选中通道的电平
 * 返回: 1=高电平, 0=低电平 (未反相, 极性待确认)
 */
static uint8_t Gray8_ReadOUT(void)
{
    return (DL_GPIO_readPins(GRAY_OUT_PORT, GRAY_OUT_PIN_OUT_PIN) != 0) ? 1 : 0;
}

/*
 * 初始化: 将AD0/AD1/AD2全部拉低, 选中通道0 (X1)
 * 注意: GPIO方向由SYSCFG_DL_init()配置, 此处不重复配置
 */
void Gray8_Init(void)
{
    DL_GPIO_clearPins(GRAY_AD0_PORT, GRAY_AD0_PIN_AD0_PIN);
    DL_GPIO_clearPins(GRAY_AD1_PORT, GRAY_AD1_PIN_AD1_PIN);
    DL_GPIO_clearPins(GRAY_AD2_PORT, GRAY_AD2_PIN_AD2_PIN);
}

/*
 * 一次读取X1~X8, 结果存入gray_raw[]和result[]
 * result[0]=X1(最左), result[7]=X8(最右)
 * 每通道选通后延时约50us等待信号稳定
 * 耗时: 8通道 × ~55us ≈ 440us
 */
void Gray8_ReadAll(uint8_t result[8])
{
    uint8_t ch;
    for (ch = 0; ch < 8; ch++) {
        Gray8_SelectChannel(ch);
        delay_us(50);           /* CD4051输出稳定时间 */
        result[ch] = Gray8_ReadOUT();
    }
    /* 同步到全局数组 */
    for (ch = 0; ch < 8; ch++) {
        gray_raw[ch] = result[ch];
        gray_line[ch] = result[ch]; /* 当前极性: 1=黑线, 0=白底, 与raw相同 */
    }
}
