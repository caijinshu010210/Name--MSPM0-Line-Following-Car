/*
 * 板级支持包头文件
 * 包含所有硬件驱动和类型定义
 */
#ifndef _BOARD_H_
#define _BOARD_H_
#include "stdio.h"
#include "string.h"
#include "ti_msp_dl_config.h"
#include "oled.h"
#include "led.h"
#include "key.h"
#include "motor.h"
#include "encoder.h"
#include "show.h"
#include "control.h"
#include "DataScope_DP.h"
#include "uart_callback.h"
#include "IR_Module.h"
#include "adc.h"

#define ABS(a)  (a > 0 ? a : (-a))

/* 类型定义 */
typedef int32_t  s32;
typedef int16_t  s16;
typedef int8_t   s8;
typedef const int32_t sc32;
typedef const int16_t sc16;
typedef const int8_t  sc8;

typedef volatile int32_t  vs32;
typedef volatile int16_t  vs16;
typedef volatile int8_t   vs8;
typedef volatile const int32_t vsc32;
typedef volatile const int16_t vsc16;
typedef volatile const int8_t  vsc8;

typedef uint32_t  u32;
typedef uint16_t  u16;
typedef uint8_t   u8;
typedef const uint32_t uc32;
typedef const uint16_t uc16;
typedef const uint8_t  uc8;

typedef volatile uint32_t vu32;
typedef volatile uint16_t vu16;
typedef volatile uint8_t  vu8;
typedef volatile const uint32_t vuc32;
typedef volatile const uint16_t vuc16;
typedef volatile const uint8_t  vuc8;

/*
 * 小车类型枚举
 * Mec_Car: 麦克纳姆轮  Omni_Car: 全向轮  Akm_Car: 阿克曼
 * Diff_Car: 差速车     FourWheel_Car: 四驱  Tank_Car: 坦克
 */
typedef enum {
    Mec_Car = 0,
    Omni_Car,
    Akm_Car,
    Diff_Car,
    FourWheel_Car,
    Tank_Car
} CarMode;

/* 全局变量外部声明 */
extern u8 Way_Angle;
extern u16 determine;
extern int Motor_Left, Motor_Right;
extern volatile u8 Flag_Stop, Flag_Show;
extern int Middle_angle;
extern float Voltage, Angle_Balance, Gyro_Balance, Gyro_Turn;
extern u8 LD_Successful_Receive_flag;
extern int Temperature;
extern u32 Distance;
extern u8 Flag_follow, Flag_avoid, delay_50, delay_flag, PID_Send;
extern float Acceleration_Z;
extern float Balance_Kp, Balance_Kd, Velocity_Kp, Velocity_Ki, Turn_Kp, Turn_Kd;
extern float RC_Velocity, RC_Turn_Velocity, Move_X, Move_Y, Move_Z, PS2_ON_Flag;
extern u8 one_frame_data_success_flag, one_lap_data_success_flag;
extern int lap_count, PointDataProcess_count, test_once_flag, Dividing_point;
extern float Velocity_Left, Velocity_Right;
extern uint8_t recv0_flag;
extern u16 test_num, show_cnt;
extern u8 Car_Mode;
extern volatile unsigned long tick_ms;

/* SysTick相关定义 */
#define SysTickMAX_COUNT    0xFFFFFF
#define SysTickFre          80000000
#define SysTick_MS(x)       ((SysTickFre / 1000U) * (uint32_t)(x))
#define SysTick_US(x)       ((SysTickFre / 1000000U) * (uint32_t)(x))

/* 延时函数声明 */
uint32_t Systick_getTick(void);
void delay_ms(uint32_t ms);
void delay_us(uint32_t us);
void delay_1us(unsigned long __us);
void delay_1ms(unsigned long ms);

#endif
