/*
 * 编码器驱动
 * 通过GPIO外部中断读取AB相编码器脉冲
 */
#include "encoder.h"
#include "led.h"

uint32_t gpio_interrup1, gpio_interrup2;
int Get_Encoder_countA, Get_Encoder_countB;

/* 编码器诊断变量 (CCS Watch可观测) */
extern volatile uint32_t encoder_diag_count_left;
extern volatile uint32_t encoder_diag_count_right;
extern volatile uint32_t encoder_diag_irq_left;
extern volatile uint32_t encoder_diag_irq_right;

/* ENCODER_PollService 诊断变量 */
volatile uint32_t encoder_poll_call_count       = 0;
volatile uint32_t encoder_poll_dispatch_count    = 0;
volatile uint32_t encoder_poll_pending_mask      = 0;
volatile uint32_t encoder_poll_guard_abort_count = 0;

static volatile uint8_t encoder_poll_busy = 0;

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

    /* 编码器A处理 (E1A = 物理右轮) */
    if ((gpio_interrup1 & ENCODERA_E1A_PIN) == ENCODERA_E1A_PIN) {
        encoder_diag_irq_right++;
        if (!DL_GPIO_readPins(ENCODERA_PORT, ENCODERA_E1B_PIN))
            Get_Encoder_countA--;
        else
            Get_Encoder_countA++;
    } else if ((gpio_interrup1 & ENCODERA_E1B_PIN) == ENCODERA_E1B_PIN) {
        encoder_diag_irq_right++;
        if (!DL_GPIO_readPins(ENCODERA_PORT, ENCODERA_E1A_PIN))
            Get_Encoder_countA++;
        else
            Get_Encoder_countA--;
    }

    /* 编码器B处理 (E2A = 物理左轮) */
    if ((gpio_interrup2 & ENCODERB_E2A_PIN) == ENCODERB_E2A_PIN) {
        encoder_diag_irq_left++;
        if (!DL_GPIO_readPins(ENCODERB_PORT, ENCODERB_E2B_PIN))
            Get_Encoder_countB--;
        else
            Get_Encoder_countB++;
    } else if ((gpio_interrup2 & ENCODERB_E2B_PIN) == ENCODERB_E2B_PIN) {
        encoder_diag_irq_left++;
        if (!DL_GPIO_readPins(ENCODERB_PORT, ENCODERB_E2A_PIN))
            Get_Encoder_countB++;
        else
            Get_Encoder_countB--;
    }

    /* 清除中断标志 */
    DL_GPIO_clearInterruptStatus(ENCODERA_PORT, ENCODERA_E1A_PIN | ENCODERA_E1B_PIN);
    DL_GPIO_clearInterruptStatus(ENCODERB_PORT, ENCODERB_E2A_PIN | ENCODERB_E2B_PIN);
}

/*
 * 编码器软件轮询服务
 * 检查GPIOA编码器引脚中断挂起状态, 软件调用GROUP1_IRQHandler
 * 非重入保护, 最多循环8次排空多个挂起源
 */
void ENCODER_PollService(void)
{
    uint32_t enc_mask;
    uint8_t loops = 0;

    if (encoder_poll_busy != 0U) {
        return;
    }
    encoder_poll_busy = 1U;
    encoder_poll_call_count++;

    enc_mask = ENCODERA_E1A_PIN | ENCODERA_E1B_PIN |
               ENCODERB_E2A_PIN | ENCODERB_E2B_PIN;

    while (loops < 8U) {
        /* 读取编码器引脚原始中断状态 (不清除) */
        encoder_poll_pending_mask = DL_GPIO_getRawInterruptStatus(GPIOA, enc_mask);
        if (encoder_poll_pending_mask == 0U) {
            break;
        }
        /* 有挂起: 由GROUP1_IRQHandler读取并清除 */
        GROUP1_IRQHandler();
        encoder_poll_dispatch_count++;
        loops++;
    }

    if (loops >= 8U) {
        encoder_poll_guard_abort_count++;
    }

    encoder_poll_busy = 0U;
}
