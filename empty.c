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
#include "mpu6050.h"
#include "relay.h"

/* 灰度独立验证模式: 1=仅验证灰度(跳过主循环), 0=正常运行 */
#define GRAY8_VERIFY_ONLY 0

/* 输入诊断模式: 1=跳过OLED/UART, 仅测试定时器中断+按键+灰度, 0=正常运行 */
#define INPUT_DIAG_ONLY 0

volatile uint32_t gray_debug_tick = 0;
volatile uint32_t input_diag_loop_count = 0;
u8 Car_Mode=Diff_Car;
int Motor_Left,Motor_Right;                 //电机PWM值 对应Motor变量
u8 PID_Send;            //是否发送PID参数标志位
float RC_Velocity=200,RC_Turn_Velocity,Move_X,Move_Y,Move_Z,PS2_ON_Flag;               //遥控控制的目标速度
float Velocity_Left,Velocity_Right; //左右轮速度(mm/s)
u16 test_num,show_cnt;
float Voltage=0;

/* TIMER0_PollService 声明在 control.h 中 */

int main(void)
{
    // 系统初始化

#if INPUT_DIAG_ONLY
    __disable_irq();   // 关全局中断, 防止SYSCFG_DL_init中途触发未准备好的ISR
    SYSCFG_DL_init();
#else
    SYSCFG_DL_init();
#endif

    Gray8_Init();  // 初始化八路灰度CD4051通道选择 (必须在__enable_irq之前)

#if INPUT_DIAG_ONLY
    /* 输入诊断模式: 从始至终只启用 TIMG0 */
    NVIC_DisableIRQ(GPIO_MULTIPLE_GPIOA_INT_IRQN);
    NVIC_DisableIRQ(UART_0_INST_INT_IRQN);
    NVIC_DisableIRQ(UART_1_INST_INT_IRQN);
    NVIC_DisableIRQ(ADC12_VOLTAGE_INST_INT_IRQN);

    NVIC_ClearPendingIRQ(GPIO_MULTIPLE_GPIOA_INT_IRQN);
    NVIC_ClearPendingIRQ(UART_0_INST_INT_IRQN);
    NVIC_ClearPendingIRQ(UART_1_INST_INT_IRQN);
    NVIC_ClearPendingIRQ(ADC12_VOLTAGE_INST_INT_IRQN);

    NVIC_DisableIRQ(TIMER_0_INST_INT_IRQN);
    NVIC_ClearPendingIRQ(TIMER_0_INST_INT_IRQN);

    __enable_irq();    // 开全局中断, TIMER_0已就绪, 灰度驱动已初始化

#else
    /* 正常运行模式: GPIOA编码器保留外设IMASK, 仅使用软件轮询 */
    NVIC_ClearPendingIRQ(GPIO_MULTIPLE_GPIOA_INT_IRQN);
    NVIC_ClearPendingIRQ(UART_0_INST_INT_IRQN);
    NVIC_ClearPendingIRQ(UART_1_INST_INT_IRQN);
    NVIC_ClearPendingIRQ(TIMER_0_INST_INT_IRQN);

    NVIC_DisableIRQ(GPIO_MULTIPLE_GPIOA_INT_IRQN);
    NVIC_EnableIRQ(UART_0_INST_INT_IRQN);
    NVIC_EnableIRQ(UART_1_INST_INT_IRQN);
    NVIC_DisableIRQ(TIMER_0_INST_INT_IRQN);
    NVIC_ClearPendingIRQ(TIMER_0_INST_INT_IRQN);
    NVIC_EnableIRQ(ADC12_VOLTAGE_INST_INT_IRQN);

#endif

#if GRAY8_VERIFY_ONLY
    /* ===== 灰度独立验证模式 ===== */
    while (1) {
        Gray8_ReadAll(gray_raw);
        gray_debug_tick++;
    }
#elif INPUT_DIAG_ONLY
    /* ===== 输入诊断模式 =====
     * 跳过OLED/UART, 隔离测试: 定时器中断 + 按键 + 灰度
     * 断点: timer0_isr_count++ / input_diag_loop_count++ / key_pa25_press_count++
     */
    while (1) {
        uint8_t buf[8];
        Gray8_ReadAll(buf);
        /* 极性: 黑线=1, 白底=0 (与gray_raw相同, 不反相) */
        uint8_t active = 0;
        for (uint8_t i = 0; i < 8; i++) {
            gray_line[i] = buf[i]; /* 极性已确认: gray_raw==gray_line */
            if (gray_line[i]) active++;
        }
        gray_active_count = active;

        /* 轮询TIMG0 MIS寄存器, 软件调用ISR (NVIC已禁用, 不经硬件中断) */
        if ((TIMER_0_INST->CPU_INT.MIS & DL_TIMERG_INTERRUPT_ZERO_EVENT) != 0U) {
            TIMER_0_INST_IRQHandler();
        }

        input_diag_loop_count++;
    }
#else
    OLED_Init();  // 初始化OLED显示屏
    MPU6050_DiagInit();  // PA11/PA10独立软件I2C, 仅用于静态诊断
    Relay_Init();  // 继电器/电磁铁 PA26+PB14 (SysConfig后再初始化避免被覆盖)
    /* ===== 正常主循环 ===== */
    while (1)
    {
        TIMER0_PollService();
        ENCODER_PollService();
        MPU6050_PollService();  // 消费TIMG0产生的100Hz采样标志, 最多读取一次
        TIMER0_PollService();
        Voltage = Get_battery_volt();//获取小车当前电压
        TIMER0_PollService();
        BTBufferHandler();    // 蓝牙数据缓冲区处理
        TIMER0_PollService();
        if (Run_Mode == 2 && Flag_Stop && ovl_diag_valid)
            ovl_offline_show();  // OVL离线诊断页面
        else
            oled_show();         //  OLED显示函数
        TIMER0_PollService();
        Relay_ButtonTask();  //  电磁铁按键检测
        APP_Show();          //  APP显示函数
        TIMER0_PollService();
    }
#endif
}
