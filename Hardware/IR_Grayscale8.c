/*
 * 八路灰度巡线模块驱动 (CD4051多路复用器)
 */
#include "IR_Grayscale8.h"
#include "board.h"  /* for delay_us */
#include "control.h" /* for MotorA, MotorB, Get_Target_Encoder */

/*==========================================================================
 * 全局数据
 *==========================================================================*/

/* 8路原始值: 0=黑线, 1=白底 (GPIO实际读数) */
uint8_t gray_raw[8];
/* 8路循迹值: 1=检测到黑线, 0=白底 */
uint8_t gray_line[8];

/*==========================================================================
 * 调试变量 (CCS Watch可观测)
 *==========================================================================*/
volatile int32_t gray_active_count    = 0;
volatile int32_t gray_weighted_sum    = 0;
volatile int32_t gray_line_error      = 0;
volatile float   gray_turn_correction = 0.0f;
volatile float   gray_left_target     = 0.0f;
volatile float   gray_right_target    = 0.0f;
volatile uint8_t gray_line_lost       = 0;

/*==========================================================================
 * 循迹参数
 *==========================================================================*/
#define GRAY_BASE_SPEED   140.0f   /* 基础速度 mm/s (正常速度的~70%) */
#define GRAY_KP           15.0f    /* 比例增益 */
#define GRAY_MAX_CORRECT  50.0f    /* 最大修正量 mm/s (~36% of base) */

/* 八路权重: X1=-7 ... X8=+7 */
static const int8_t gray_weights[8] = {-7, -5, -3, -1, 1, 3, 5, 7};

/*==========================================================================
 * CD4051 底层操作
 *==========================================================================*/

/*
 * 选择CD4051通道 (0~7)
 * AD2(C) AD1(B) AD0(A) = channel 的 bit2 bit1 bit0
 */
static void Gray8_SelectChannel(uint8_t channel)
{
    if (channel & 0x01)
        DL_GPIO_setPins(GRAY_AD0_PORT, GRAY_AD0_PIN_AD0_PIN);
    else
        DL_GPIO_clearPins(GRAY_AD0_PORT, GRAY_AD0_PIN_AD0_PIN);

    if (channel & 0x02)
        DL_GPIO_setPins(GRAY_AD1_PORT, GRAY_AD1_PIN_AD1_PIN);
    else
        DL_GPIO_clearPins(GRAY_AD1_PORT, GRAY_AD1_PIN_AD1_PIN);

    if (channel & 0x04)
        DL_GPIO_setPins(GRAY_AD2_PORT, GRAY_AD2_PIN_AD2_PIN);
    else
        DL_GPIO_clearPins(GRAY_AD2_PORT, GRAY_AD2_PIN_AD2_PIN);
}

/*
 * 读取当前选中通道的电平
 * 返回: 1=高电平, 0=低电平
 */
static uint8_t Gray8_ReadOUT(void)
{
    return (DL_GPIO_readPins(GRAY_OUT_PORT, GRAY_OUT_PIN_OUT_PIN) != 0) ? 1 : 0;
}

/*==========================================================================
 * 公共接口
 *==========================================================================*/

void Gray8_Init(void)
{
    DL_GPIO_clearPins(GRAY_AD0_PORT, GRAY_AD0_PIN_AD0_PIN);
    DL_GPIO_clearPins(GRAY_AD1_PORT, GRAY_AD1_PIN_AD1_PIN);
    DL_GPIO_clearPins(GRAY_AD2_PORT, GRAY_AD2_PIN_AD2_PIN);
}

/*
 * 读取X1~X8, 存入gray_raw[]和gray_line[]
 * 耗时: 8通道 × ~55us ≈ 440us
 */
void Gray8_ReadAll(uint8_t result[8])
{
    uint8_t ch;
    for (ch = 0; ch < 8; ch++) {
        Gray8_SelectChannel(ch);
        delay_us(50);
        result[ch] = Gray8_ReadOUT();
    }
    for (ch = 0; ch < 8; ch++) {
        gray_raw[ch]  = result[ch];
        gray_line[ch] = (result[ch] == 0U) ? 1U : 0U; /* 反相: 0→1=黑线 */
    }
}

/*==========================================================================
 * 八路循迹控制 (在5ms定时器ISR中调用)
 *
 * 流程:
 *   1. Gray8_ReadAll → gray_raw, gray_line
 *   2. 加权位置误差
 *   3. P控制 → 修正量
 *   4. 左右轮目标速度 → MotorA/B.Target_Encoder
 *==========================================================================*/
void Gray8_LineTrack(void)
{
    int32_t weighted_sum = 0;
    int32_t active_count = 0;
    int32_t line_error   = 0;
    float   correction   = 0.0f;
    float   left_speed, right_speed;
    uint8_t buf[8];

    /* 1. 读取8路灰度 */
    Gray8_ReadAll(buf);
    (void)buf; /* 结果已存入全局数组 */

    /* 2. 计算加权位置 */
    for (uint8_t i = 0; i < 8; i++) {
        if (gray_line[i]) {
            weighted_sum += gray_weights[i];
            active_count++;
        }
    }

    gray_active_count = active_count;
    gray_weighted_sum = weighted_sum;

    /* 3. 丢线处理 (全白) */
    if (active_count == 0) {
        gray_line_lost = 1;
        gray_line_error = 0;
        gray_turn_correction = 0.0f;
        /* 丢线: 低速直行寻线 (不停车, 不原地旋转) */
        left_speed  = GRAY_BASE_SPEED * 0.5f * 0.001f;  /* 50%基础速度 */
        right_speed = GRAY_BASE_SPEED * 0.5f * 0.001f;
        MotorA.Target_Encoder = left_speed;
        MotorB.Target_Encoder = right_speed;
        gray_left_target  = left_speed  * 1000.0f;
        gray_right_target = right_speed * 1000.0f;
        return;
    }

    /* 4. 全黑检测 (十字/宽线) */
    if (active_count == 8) {
        gray_line_lost = 2;  /* 状态标志: 全黑 */
        /* 十字路口: 保持直行, 不自动转弯 */
        line_error = 0;
    } else {
        gray_line_lost = 0;
        line_error = weighted_sum / active_count;
    }

    gray_line_error = line_error;

    /* 5. P控制: 误差 → 修正量 */
    correction = (float)line_error * GRAY_KP;

    /* 修正量限幅 */
    if (correction >  GRAY_MAX_CORRECT) correction =  GRAY_MAX_CORRECT;
    if (correction < -GRAY_MAX_CORRECT) correction = -GRAY_MAX_CORRECT;

    gray_turn_correction = correction;

    /* 6. 计算左右轮目标速度 (mm/s → m/s)
     * 误差为负(黑线在左) → 需要左转 → 左轮降速, 右轮升速
     * 误差为正(黑线在右) → 需要右转 → 左轮升速, 右轮降速
     */
    left_speed  = (GRAY_BASE_SPEED - correction) * 0.001f;
    right_speed = (GRAY_BASE_SPEED + correction) * 0.001f;

    /* 限幅: 不允许负速度 (禁止普通循迹时电机反转) */
    if (left_speed  < 0.0f) left_speed  = 0.0f;
    if (right_speed < 0.0f) right_speed = 0.0f;

    /* 限幅: 最大速度 = 基础速度 */
    if (left_speed  > GRAY_BASE_SPEED * 0.001f) left_speed  = GRAY_BASE_SPEED * 0.001f;
    if (right_speed > GRAY_BASE_SPEED * 0.001f) right_speed = GRAY_BASE_SPEED * 0.001f;

    /* 7. 设置电机目标速度 (直接写入, 不经过Get_Target_Encoder) */
    MotorA.Target_Encoder = left_speed;
    MotorB.Target_Encoder = right_speed;

    gray_left_target  = left_speed  * 1000.0f;
    gray_right_target = right_speed * 1000.0f;
}
