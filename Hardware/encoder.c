/*
 * 编码器驱动
 * 通过GPIO外部中断读取AB相编码器脉冲
 */
#include "encoder.h"
#include "led.h"

uint32_t gpio_interrup1, gpio_interrup2;
int Get_Encoder_countA, Get_Encoder_countB;

/*
 * GPIO中断服务函数 (编码器A和编码器B)
 * 根据AB相位关系判断旋转方向并累加计数
 */
void GROUP1_IRQHandler(void) {
    /* 读取中断标志 */
    gpio_interrup1 = DL_GPIO_getEnabledInterruptStatus(ENCODERA_PORT,
                        ENCODERA_E1A_PIN | ENCODERA_E1B_PIN);
    gpio_interrup2 = DL_GPIO_getEnabledInterruptStatus(ENCODERB_PORT,
                        ENCODERB_E2A_PIN | ENCODERB_E2B_PIN);

    /* 编码器A处理 */
    if ((gpio_interrup1 & ENCODERA_E1A_PIN) == ENCODERA_E1A_PIN) {
        if (!DL_GPIO_readPins(ENCODERA_PORT, ENCODERA_E1B_PIN))
            Get_Encoder_countA--;
        else
            Get_Encoder_countA++;
    } else if ((gpio_interrup1 & ENCODERA_E1B_PIN) == ENCODERA_E1B_PIN) {
        if (!DL_GPIO_readPins(ENCODERA_PORT, ENCODERA_E1A_PIN))
            Get_Encoder_countA++;
        else
            Get_Encoder_countA--;
    }

    /* 编码器B处理 */
    if ((gpio_interrup2 & ENCODERB_E2A_PIN) == ENCODERB_E2A_PIN) {
        if (!DL_GPIO_readPins(ENCODERB_PORT, ENCODERB_E2B_PIN))
            Get_Encoder_countB--;
        else
            Get_Encoder_countB++;
    } else if ((gpio_interrup2 & ENCODERB_E2B_PIN) == ENCODERB_E2B_PIN) {
        if (!DL_GPIO_readPins(ENCODERB_PORT, ENCODERB_E2A_PIN))
            Get_Encoder_countB++;
        else
            Get_Encoder_countB--;
    }

    /* 清除中断标志 */
    DL_GPIO_clearInterruptStatus(ENCODERA_PORT, ENCODERA_E1A_PIN | ENCODERA_E1B_PIN);
    DL_GPIO_clearInterruptStatus(ENCODERB_PORT, ENCODERB_E2A_PIN | ENCODERB_E2B_PIN);
}
