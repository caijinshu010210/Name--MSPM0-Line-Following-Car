/*
 * Copyright (c) 2021, Texas Instruments Incorporated
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * *  Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 *
 * *  Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * *  Neither the name of Texas Instruments Incorporated nor the names of
 *    its contributors may be used to endorse or promote products derived
 *    from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
 * PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR
 * CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
 * EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
 * PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS;
 * OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
 * WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR
 * OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE,
 * EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */
#include "board.h"
#include "IR_Grayscale8.h"

/* 灰度独立验证模式: 1=仅验证灰度(跳过主循环), 0=正常运行 */
#define GRAY8_VERIFY_ONLY 0

volatile uint32_t gray_debug_tick = 0;
u8 Car_Mode=Diff_Car;
int Motor_Left,Motor_Right;                 //电机PWM值 对应Motor变量
u8 PID_Send;            //是否发送PID参数标志位
float RC_Velocity=200,RC_Turn_Velocity,Move_X,Move_Y,Move_Z,PS2_ON_Flag;               //遥控控制的目标速度
float Velocity_Left,Velocity_Right; //左右轮速度(mm/s)
u16 test_num,show_cnt;
float Voltage=0;

int main(void)
{
    // 系统初始化
    SYSCFG_DL_init();  // 初始化系统时钟
    // 清除所有外设中断挂起状态
    NVIC_ClearPendingIRQ(GPIO_MULTIPLE_GPIOA_INT_IRQN);    // 清除GPIOA中断
//    NVIC_ClearPendingIRQ(ENCODERB_INT_IRQN);    // 清除编码器B中断
    NVIC_ClearPendingIRQ(UART_0_INST_INT_IRQN);  // UART0串口中断
    NVIC_ClearPendingIRQ(UART_1_INST_INT_IRQN);  // UART1串口中断
    // 使能各个外设中断
    NVIC_EnableIRQ(GPIO_MULTIPLE_GPIOA_INT_IRQN);    // 使能GPIO A中断
//    NVIC_EnableIRQ(ENCODERB_INT_IRQN);    // 使能编码器B中断
    NVIC_EnableIRQ(UART_0_INST_INT_IRQN); // 使能UART0中断
    NVIC_EnableIRQ(UART_1_INST_INT_IRQN); // 使能UART1中断
    // 使能定时器和ADC外部中断
    NVIC_ClearPendingIRQ(TIMER_0_INST_INT_IRQN);  // 清除定时器0中断挂起
    NVIC_EnableIRQ(TIMER_0_INST_INT_IRQN);        // 使能定时器0中断
    NVIC_EnableIRQ(ADC12_VOLTAGE_INST_INT_IRQN);
    OLED_Init();  // 初始化OLED显示屏
    Gray8_Init();  // 初始化八路灰度CD4051通道选择

#if GRAY8_VERIFY_ONLY
    /* ===== 灰度独立验证模式 =====
     * 跳过主循环中所有UART/OLED/电机操作
     * 仅循环读取灰度, 通过CCS Watch观察 gray_raw[8]
     * 断点打在 gray_debug_tick++ 这一行
     */
    while (1) {
        Gray8_ReadAll(gray_raw);
        gray_debug_tick++;
    }
#else
    // 主循环
    while (1)
    {
        Voltage = Get_battery_volt();//获取小车当前电压
        BTBufferHandler();    // 蓝牙数据缓冲区处理
        oled_show();         //  OLED显示函数
        APP_Show();          //  APP显示函数

        /* 八路灰度读取 → gray_raw[8] 和 gray_line[8] (CCS Watch可观测) */
        Gray8_ReadAll(gray_raw);
    }
#endif /* GRAY8_VERIFY_ONLY */
}
