/*
 * 电机驱动
 * 通过GPIO方向引脚 + PWM占空比控制电机转速和方向
 */
#include "motor.h"

/*
 * 设置左右电机PWM
 * 参数: pwmL - 左电机PWM (正:前进, 负:后退)
 *       pwmR - 右电机PWM (正:前进, 负:后退)
 */
void Set_PWM(int pwmL, int pwmR) {
    /* 左电机方向控制 */
    if (pwmL > 0) {
        DL_GPIO_setPins(AIN_PORT, AIN_AIN2_PIN);
        DL_GPIO_clearPins(AIN_PORT, AIN_AIN1_PIN);
        DL_Timer_setCaptureCompareValue(PWM_0_INST, ABS(pwmL), GPIO_PWM_0_C0_IDX);
    } else {
        DL_GPIO_setPins(AIN_PORT, AIN_AIN1_PIN);
        DL_GPIO_clearPins(AIN_PORT, AIN_AIN2_PIN);
        DL_Timer_setCaptureCompareValue(PWM_0_INST, ABS(pwmL), GPIO_PWM_0_C0_IDX);
    }

    /* 右电机方向控制 */
    if (pwmR > 0) {
        DL_GPIO_setPins(BIN_PORT, BIN_BIN2_PIN);
        DL_GPIO_clearPins(BIN_PORT, BIN_BIN1_PIN);
        DL_Timer_setCaptureCompareValue(PWM_0_INST, ABS(pwmR), GPIO_PWM_0_C1_IDX);
    } else {
        DL_GPIO_setPins(BIN_PORT, BIN_BIN1_PIN);
        DL_GPIO_clearPins(BIN_PORT, BIN_BIN2_PIN);
        DL_Timer_setCaptureCompareValue(PWM_0_INST, ABS(pwmR), GPIO_PWM_0_C1_IDX);
    }
}
