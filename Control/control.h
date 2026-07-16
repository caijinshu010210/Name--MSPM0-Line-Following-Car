/*
 * 电机控制核心模块头文件
 */
#ifndef __CONTROL_H
#define __CONTROL_H
#include "board.h"

extern int Sensor_Left, Sensor_Middle, Sensor_Right, Sensor;

/* 编码器参数 */
#define EncoderMultiples    2           // 编码器倍频数
#define CONTROL_FREQUENCY   200         // 控制频率 (Hz)
#define Black_WheelDiameter 0.065f      // 轮子直径 (m)
#define Perimeter           0.204203519 // 轮子周长 (m)
#define MOTOR_GEAR_RATIO    28.0f       // 电机减速比
#define ENCODER_RESOLUTION  13.0f       // 编码器线数
#define Wheelspacing        0.1610f     // 轮距 (m)
#define PI                  3.1415926

/*
 * 电机参数结构体
 * Current_Encoder: 当前实际速度 (m/s)
 * Motor_Pwm:      当前PWM值
 * Target_Encoder:  目标速度 (m/s)
 */
typedef struct {
    float Current_Encoder;
    float Motor_Pwm;
    float Target_Encoder;
    float Velocity;
} Motor_parameter;

/* 编码器数据结构体 */
typedef struct {
    int A;
    int B;
} Encoder;

/* 全局变量声明 */
extern float Move_X, Move_Z;
extern Encoder OriginalEncoder;
extern Motor_parameter MotorA, MotorB;
extern float Voltage_Count, Voltage_All, Voltage;
extern float Velocity_KP, Velocity_KI;
extern volatile int Run_Mode;

/* 函数声明 */
void Get_Velocity_From_Encoder(int Encoder1, int Encoder2);
void Get_Target_Encoder(float Vx, float Vz);
int Incremental_PI_Left(float Encoder, float Target);
int Incremental_PI_Right(float Encoder, float Target);
int Turn_Off(void);
int myabs(int a);
void Get_RC(void);
void Key(void);
void TIMER0_PollService(void);

#endif
