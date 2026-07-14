/*
 * LED驱动
 * LED连接: PB27 (低电平点亮)
 */
#include "led.h"

void LED_ON(void) {
    DL_GPIO_clearPins(LED_PORT, LED_led_PIN);
}

void LED_OFF(void) {
    DL_GPIO_setPins(LED_PORT, LED_led_PIN);
}

void LED_Toggle(void) {
    DL_GPIO_togglePins(LED_PORT, LED_led_PIN);
}

/*
 * LED闪烁
 * 参数: time - 闪烁周期计数 (0=常亮)
 */
void LED_Flash(uint16_t time) {
    static uint16_t temp;
    if (time == 0)
        LED_ON();
    else if (++temp == time)
        LED_Toggle(), temp = 0;
}
