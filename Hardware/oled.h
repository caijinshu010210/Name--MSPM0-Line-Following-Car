/*
 * SSD1306 I2C OLED Driver (128x64)
 * 硬件连接: VCC, GND, SCL(PA31), SDA(PA28)
 */
#ifndef __OLED_H
#define __OLED_H
#include "ti_msp_dl_config.h"
#include "board.h"

/* SSD1306 I2C 地址 (7位地址, 写操作时末位为0) */
#define SSD1306_I2C_ADDR        0x3C

/* 控制字节 */
#define SSD1306_CMD             0x00    // 后续字节为命令
#define SSD1306_DATA            0x40    // 后续字节为数据
/* 显示缓冲区 */
extern uint8_t OLED_GRAM[128][8];

/* 基本操作函数 */
void OLED_WR_Byte(uint8_t dat, uint8_t cmd);
void OLED_Display_On(void);
void OLED_Display_Off(void);
void OLED_Refresh_Gram(void);
void OLED_Init(void);
void OLED_Clear(void);

/* 绘图函数 */
void OLED_DrawPoint(uint8_t x, uint8_t y, uint8_t t);

/* 显示函数 */
void OLED_ShowChar(uint8_t x, uint8_t y, uint8_t chr, uint8_t size, uint8_t mode);
void OLED_ShowNumber(uint8_t x, uint8_t y, uint32_t num, uint8_t len, uint8_t size);
void OLED_ShowString(uint8_t x, uint8_t y, const uint8_t *p);
void OLED_ShowCHinese(uint8_t x, uint8_t y, uint8_t no, uint8_t font_width, uint8_t font_height);
void OLED_Set_Pos(unsigned char x, unsigned char y);

#endif
