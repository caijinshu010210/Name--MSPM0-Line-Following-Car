/*
 * 8路循迹传感器驱动
 * 传感器布局 (从左到右): S1 S2 S3 S4 S5 S6 S7 S8
 * 检测到黑线时输出低电平(0), 白色区域输出高电平(1)
 *
 * GPIO引脚分配 (实际接线):
 *   S1 = PB25 (最左)
 *   S2 = PB24
 *   S3 = PB20
 *   S4 = PA14
 *   S5 = PB18
 *   S6 = PB19
 *   S7 = PB10
 *   S8 = PA7  (最右)
 */
#ifndef _IR_MODULE_H
#define _IR_MODULE_H
#include "ti_msp_dl_config.h"
#include "board.h"

/* 8路传感器状态变量 (0=检测到黑线, 1=白色区域) */
extern uint32_t ir_s[8];

/* 传感器读取宏定义 (0=黑线, 1=白底) */
/* 注意: 传感器在白底上输出LOW, 黑线上输出HIGH(pull-up), 需要取反 */
#define IR_S1_Read()   (DL_GPIO_readPins(GPIOB, DL_GPIO_PIN_25) ? 0 : 1)  // PB25 最左
#define IR_S2_Read()   (DL_GPIO_readPins(GPIOB, DL_GPIO_PIN_24) ? 0 : 1)  // PB24
#define IR_S3_Read()   (DL_GPIO_readPins(GPIOB, DL_GPIO_PIN_20) ? 0 : 1)  // PB20
#define IR_S4_Read()   (DL_GPIO_readPins(GPIOA, DL_GPIO_PIN_14) ? 0 : 1)  // PA14
#define IR_S5_Read()   (DL_GPIO_readPins(GPIOB, DL_GPIO_PIN_18) ? 0 : 1)  // PB18
#define IR_S6_Read()   (DL_GPIO_readPins(GPIOB, DL_GPIO_PIN_19) ? 0 : 1)  // PB19
#define IR_S7_Read()   (DL_GPIO_readPins(GPIOB, DL_GPIO_PIN_10) ? 0 : 1)  // PB10
#define IR_S8_Read()   (DL_GPIO_readPins(GPIOA, DL_GPIO_PIN_7)  ? 0 : 1)  // PA7  最右
/* 循迹参数 (外部声明, 可通过APP调节) */
extern float Turn90Angle;      // 90度转弯角度
extern float TurnMaxAngle;     // 大转弯角度
extern float TurnMidAngle;     // 中转弯角度
extern float TurnMinAngle;     // 小转弯角度
extern float base_speed_mm;    // 基础速度 (mm/s)
extern float BaseSpeed;        // 基础速度设定值
extern float ForwardLimit;     // 前进限制角度
extern float turn_diff;        // 转向差值
/* 函数声明 */
void IR_Module_Read(void);          // 读取8路传感器状态
void IRDM_line_inspection(void);    // 循迹控制主函数
#endif
