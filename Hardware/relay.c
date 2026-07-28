/*
 * 继电器/电磁铁控制模块
 *
 * PA26 = 电磁铁控制按键 (内部上拉, 按下接GND=0)
 * PB14 = 继电器模块IN (推挽输出, 高电平触发吸合, 实测PB14=3.3V→吸合)
 *
 * 操作: 按一下吸合, 再按一下释放; 按住期间不重复翻转。
 * 上电/复位默认断开。紧急停止时强制断开。
 *
 * PA29只连接继电器模块IN, 不能直接驱动线圈。
 * 继电器模块须支持3.3V GPIO触发, 线圈由5V供电。
 * 电磁铁由其额定电源独立供电, 工作电流不得经过MSPM0或PA27。
 */
#include "relay.h"
#include "ti_msp_dl_config.h"
#include "board.h"

/* 继电器模块触发极性: 0=高电平吸合 (实测PB14=3.3V→吸合) */
#define RELAY_ACTIVE_LOW 0

/* 按键消抖: 需连续稳定约25ms (5个采样周期在主循环约6ms间隔) */
#define RELAY_DEBOUNCE_COUNT 4U

/* PA26=IOMUX_PINCM59(按键), PB14=IOMUX_PINCM31(继电器输出) */
#define RELAY_BTN_IOMUX  IOMUX_PINCM59
#define RELAY_OUT_IOMUX  IOMUX_PINCM31
#define RELAY_BTN_PORT   GPIOA
#define RELAY_BTN_PIN    DL_GPIO_PIN_26
#define RELAY_OUT_PORT   GPIOB
#define RELAY_OUT_PIN    DL_GPIO_PIN_14

static bool relay_on = false;

static void Relay_Set(bool on)
{
    relay_on = on;
#if RELAY_ACTIVE_LOW
    if (on) {
        DL_GPIO_clearPins(RELAY_OUT_PORT, RELAY_OUT_PIN);
    } else {
        DL_GPIO_setPins(RELAY_OUT_PORT, RELAY_OUT_PIN);
    }
#else
    if (on) {
        DL_GPIO_setPins(RELAY_OUT_PORT, RELAY_OUT_PIN);
    } else {
        DL_GPIO_clearPins(RELAY_OUT_PORT, RELAY_OUT_PIN);
    }
#endif
}

void Relay_ForceOff(void)
{
    Relay_Set(false);
}

void Relay_Init(void)
{
    /* PA26=IOMUX_PINCM59: 按键输入, 内部上拉 */
    DL_GPIO_initDigitalInputFeatures(
        RELAY_BTN_IOMUX,
        DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_PULL_UP,
        DL_GPIO_HYSTERESIS_DISABLE, DL_GPIO_WAKEUP_DISABLE);

    /* PB14=IOMUX_PINCM31: 继电器输出, 初始=断开 */
    DL_GPIO_initDigitalOutput(RELAY_OUT_IOMUX);
    Relay_ForceOff();
}

void Relay_ButtonTask(void)
{
    static uint8_t debounce_cnt = 0U;
    static uint8_t last_stable = 1U;  /* 松开=1 */
    static uint8_t prev_raw = 1U;
    uint8_t raw;

    raw = (DL_GPIO_readPins(RELAY_BTN_PORT, RELAY_BTN_PIN) != 0U) ? 1U : 0U;

    if (raw == prev_raw) {
        if (debounce_cnt < RELAY_DEBOUNCE_COUNT) {
            debounce_cnt++;
            if (debounce_cnt >= RELAY_DEBOUNCE_COUNT) {
                /* 稳定状态更新, 检测下降沿(松开→按下) */
                if (last_stable == 1U && raw == 0U) {
                    Relay_Set(!relay_on);
                }
                last_stable = raw;
            }
        }
    } else {
        debounce_cnt = 0U;
    }
    prev_raw = raw;
}
