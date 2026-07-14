/*
 * ADC驱动
 * 功能: 电池电压检测
 * ADC通道: PA27, 分压比: 10
 */
#include "adc.h"

volatile bool gCheckADC;    // ADC采集完成标志

/*
 * 读取电池电压
 * 返回: 电压值 (单位: V)
 * 计算: ADC值 × 3.3V × 11 / 4096
 */
float Get_battery_volt(void) {
    float gAdcResult = 0;
    DL_ADC12_startConversion(ADC12_VOLTAGE_INST);
    /* 等待ADC转换完成 */
    delay_us(100);
    gAdcResult = DL_ADC12_getMemResult(ADC12_VOLTAGE_INST, ADC12_VOLTAGE_ADCMEM_0)
                 * 3.3 * 11.0 / 4096;
    gCheckADC = false;
    return gAdcResult;
}

/* ADC中断服务函数 */
void ADC12_VOLTAGE_INST_IRQHandler(void) {
    switch (DL_ADC12_getPendingInterrupt(ADC12_VOLTAGE_INST)) {
        case DL_ADC12_IIDX_MEM0_RESULT_LOADED:
            gCheckADC = true;
            break;
        default:
            break;
    }
}
