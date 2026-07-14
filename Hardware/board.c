/*
 * 板级支持包
 * 功能: printf重定向、SysTick延时函数
 */
#include "ti_msp_dl_config.h"
#include "board.h"

volatile unsigned long tick_ms;
volatile uint32_t start_time;

/* printf重定向到UART1 */
int fputc(int ch, FILE *stream) {
    while (DL_UART_isBusy(UART_1_INST) == true);
    DL_UART_Main_transmitDataBlocking(UART_1_INST, ch);
    return ch;
}

int fputs(const char *restrict s, FILE *restrict stream) {
    uint16_t i, len;
    len = strlen(s);
    for (i = 0; i < len; i++) {
        DL_UART_Main_transmitDataBlocking(UART_1_INST, s[i]);
    }
    return len;
}

int puts(const char *_ptr) {
    int count = fputs(_ptr, stdout);
    count += fputs("\n", stdout);
    return count;
}

/* 获取SysTick当前计数值 */
uint32_t Systick_getTick(void) {
    return (SysTick->VAL);
}

/* 毫秒延时 (基于SysTick) */
void delay_ms(uint32_t ms) {
    for (int i = 0; i < 1000; i++) {
        delay_us(ms);
    }
}

/* 微秒延时 (基于SysTick) */
void delay_us(uint32_t us) {
    if (us > SysTickMAX_COUNT / (SysTickFre / 1000000))
        us = SysTickMAX_COUNT / (SysTickFre / 1000000);

    us = us * (SysTickFre / 1000000);  // 单位转换

    uint32_t runningtime = 0;
    uint32_t InserTick = Systick_getTick();
    uint32_t tick = 0;
    uint8_t countflag = 0;

    while (1) {
        tick = Systick_getTick();
        if (tick > InserTick) countflag = 1;
        if (countflag)
            runningtime = InserTick + SysTickMAX_COUNT - tick;
        else
            runningtime = InserTick - tick;
        if (runningtime >= us) break;
    }
}

void delay_1us(unsigned long __us) { delay_us(__us); }
void delay_1ms(unsigned long ms)   { delay_ms(ms); }
