/*
 * SSD1306 I2C OLED Driver (128x64)
 * 使用软件I2C (bit-bang) 实现, 兼容所有GPIO引脚
 * 硬件连接: SCL=PA31, SDA=PA28
 */
#include "oled.h"
#include "stdlib.h"
#include "oledfont.h"
#include "board.h"
#include "mpu6050.h"

/* 显示缓冲区: 128列 x 8页 = 1024字节 */
uint8_t OLED_GRAM[128][8];

/*==========================================================================
 * 软件I2C底层函数
 * SCL = PA31 (OLED_SCL_PORT / OLED_SCL_PIN_SCL_PIN)
 * SDA = PA28 (OLED_SDA_PORT / OLED_SDA_PIN_SDA_PIN)
 *==========================================================================*/

/* SCL 引脚操作 */
static inline void I2C_SCL_H(void) { DL_GPIO_setPins(OLED_SCL_PORT, OLED_SCL_PIN_SCL_PIN); }
static inline void I2C_SCL_L(void) { DL_GPIO_clearPins(OLED_SCL_PORT, OLED_SCL_PIN_SCL_PIN); }

/* SDA 引脚操作 (输出模式) */
static inline void I2C_SDA_H(void) { DL_GPIO_setPins(OLED_SDA_PORT, OLED_SDA_PIN_SDA_PIN); }
static inline void I2C_SDA_L(void) { DL_GPIO_clearPins(OLED_SDA_PORT, OLED_SDA_PIN_SDA_PIN); }

/* SDA 引脚读取 (输入模式) */
static inline uint8_t I2C_SDA_Read(void) {
    return (DL_GPIO_readPins(OLED_SDA_PORT, OLED_SDA_PIN_SDA_PIN) != 0) ? 1 : 0;
}

/* 将SDA切换为输入模式 (释放总线, 使能上拉电阻) */
static void SDA_Input_Mode(void) {
    DL_GPIO_initDigitalInputFeatures(OLED_SDA_PIN_SDA_IOMUX,
        DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_PULL_UP,
        DL_GPIO_HYSTERESIS_DISABLE, DL_GPIO_WAKEUP_DISABLE);
}

/* 将SDA切换为输出模式 */
static void SDA_Output_Mode(void) {
    DL_GPIO_initDigitalOutputFeatures(OLED_SDA_PIN_SDA_IOMUX,
        DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_NONE,
        DL_GPIO_DRIVE_STRENGTH_LOW, DL_GPIO_HIZ_DISABLE);
}

/* I2C 起始信号 */
static void I2C_Start(void) {
    SDA_Output_Mode();
    I2C_SDA_H();
    I2C_SCL_H();
    delay_us(2);
    I2C_SDA_L();    // SDA下降沿
    delay_us(2);
    I2C_SCL_L();    // 拉低SCL, 准备发送数据
}

/* I2C 停止信号 */
static void I2C_Stop(void) {
    SDA_Output_Mode();
    I2C_SDA_L();
    I2C_SCL_H();
    delay_us(2);
    I2C_SDA_H();    // SDA上升沿
    delay_us(2);
}

/* I2C 等待ACK */
static uint8_t I2C_WaitAck(void) {
    uint8_t ack;
    I2C_SCL_L();            // 先拉低SCL
    delay_us(2);
    SDA_Input_Mode();       // 在SCL低电平时切换SDA为输入(释放总线)
    I2C_SCL_H();            // 拉高SCL, 从机在SDA上返回ACK
    delay_us(2);
    ack = I2C_SDA_Read();   // 0=ACK, 1=NACK
    I2C_SCL_L();            // 拉低SCL, 结束ACK位
    delay_us(2);
    SDA_Output_Mode();      // 在SCL低电平时切换SDA为输出
    return ack;
}

/* I2C 发送一个字节 (MSB先发) */
static void I2C_WriteByte(uint8_t data) {
    uint8_t i;
    SDA_Output_Mode();
    for (i = 0; i < 8; i++) {
        if (data & 0x80)
            I2C_SDA_H();
        else
            I2C_SDA_L();
        data <<= 1;
        I2C_SCL_H();
        delay_us(2);
        I2C_SCL_L();
        delay_us(2);
    }
    I2C_WaitAck();
    ENCODER_PollService();  /* 字节+ACK完成, 总线空闲, 服务编码器计数 */
    TIMER0_PollService();   /* 字节+ACK完成, 总线空闲, 服务5ms控制周期 */
    MPU6050_PollService();  /* OLED字节安全边界, MPU独立总线最多读取一次 */
}

/*==========================================================================
 * SSD1306 I2C 写入函数
 *==========================================================================*/

/*
 * 向SSD1306写入一个字节
 * dat: 要写入的数据
 * cmd: 0=命令, 1=数据
 */
void OLED_WR_Byte(uint8_t dat, uint8_t cmd) {
    I2C_Start();
    I2C_WriteByte(SSD1306_I2C_ADDR << 1);  // 发送设备地址 + 写位
    if (cmd)
        I2C_WriteByte(SSD1306_DATA);        // 控制字节: 数据
    else
        I2C_WriteByte(SSD1306_CMD);         // 控制字节: 命令
    I2C_WriteByte(dat);
    I2C_Stop();
}

/*==========================================================================
 * SSD1306 显示控制函数
 *==========================================================================*/

/* 开启显示 */
void OLED_Display_On(void) {
    OLED_WR_Byte(0x8D, SSD1306_CMD);    // 电荷泵设置
    OLED_WR_Byte(0x14, SSD1306_CMD);    // 开启电荷泵
    OLED_WR_Byte(0xAF, SSD1306_CMD);    // 开启显示
}

/* 关闭显示 */
void OLED_Display_Off(void) {
    OLED_WR_Byte(0x8D, SSD1306_CMD);    // 电荷泵设置
    OLED_WR_Byte(0x10, SSD1306_CMD);    // 关闭电荷泵
    OLED_WR_Byte(0xAE, SSD1306_CMD);    // 关闭显示
}

/*
 * 刷新OLED显示 (将GRAM缓冲区内容写入屏幕)
 * 按页扫描方式刷新: 8页, 每页128列
 */
void OLED_Refresh_Gram(void) {
    uint8_t i, n;
    for (i = 0; i < 8; i++) {
        OLED_WR_Byte(0xB0 + i, SSD1306_CMD);   // 设置页地址 (0~7)
        OLED_WR_Byte(0x00, SSD1306_CMD);        // 设置列低地址
        OLED_WR_Byte(0x10, SSD1306_CMD);        // 设置列高地址
        for (n = 0; n < 128; n++)
            OLED_WR_Byte(OLED_GRAM[n][i], SSD1306_DATA);
    }
}

/* 清屏 (清除GRAM缓冲区并刷新) */
void OLED_Clear(void) {
    uint8_t i, n;
    for (i = 0; i < 8; i++)
        for (n = 0; n < 128; n++)
            OLED_GRAM[n][i] = 0x00;
    OLED_Refresh_Gram();
}

/*==========================================================================
 * 绘图函数
 *==========================================================================*/

/*
 * 画点
 * x: 0~127, y: 0~63, t: 1=点亮, 0=熄灭
 */
void OLED_DrawPoint(uint8_t x, uint8_t y, uint8_t t) {
    uint8_t pos, bx, temp = 0;
    if (x > 127 || y > 63) return;  // 超出范围
    pos = 7 - y / 8;                // 计算页地址
    bx = y % 8;                     // 计算位偏移
    temp = 1 << (7 - bx);
    if (t)
        OLED_GRAM[x][pos] |= temp;     // 置1
    else
        OLED_GRAM[x][pos] &= ~temp;    // 清0
}

/*==========================================================================
 * 显示函数
 *==========================================================================*/

/*
 * 在指定位置显示一个字符
 * x: 0~127, y: 0~63, chr: 字符, size: 字体大小(12/16), mode: 0=反白, 1=正常
 */
void OLED_ShowChar(uint8_t x, uint8_t y, uint8_t chr, uint8_t size, uint8_t mode) {
    uint8_t temp, t, t1;
    uint8_t y0 = y;
    chr = chr - ' ';    // 获取字符在字库中的偏移
    for (t = 0; t < size; t++) {
        if (size == 12)
            temp = oled_asc2_1206[chr][t];  // 1206字体
        else
            temp = oled_asc2_1608[chr][t];  // 1608字体
        for (t1 = 0; t1 < 8; t1++) {
            if (temp & 0x80)
                OLED_DrawPoint(x, y, mode);
            else
                OLED_DrawPoint(x, y, !mode);
            temp <<= 1;
            y++;
            if ((y - y0) == size) {
                y = y0;
                x++;
                break;
            }
        }
    }
}

/* 计算m的n次方 */
uint32_t oled_pow(uint8_t m, uint8_t n) {
    uint32_t result = 1;
    while (n--) result *= m;
    return result;
}

/*
 * 显示数字
 * x,y: 起始坐标, num: 数值(0~4294967295), len: 位数, size: 字体大小
 */
void OLED_ShowNumber(uint8_t x, uint8_t y, uint32_t num, uint8_t len, uint8_t size) {
    uint8_t t, temp;
    uint8_t enshow = 0;
    for (t = 0; t < len; t++) {
        temp = (num / oled_pow(10, len - t - 1)) % 10;
        if (enshow == 0 && t < (len - 1)) {
            if (temp == 0) {
                OLED_ShowChar(x + (size / 2) * t, y, ' ', size, 1);
                continue;
            } else
                enshow = 1;
        }
        OLED_ShowChar(x + (size / 2) * t, y, temp + '0', size, 1);
    }
}

/*
 * 显示字符串
 * x,y: 起始坐标, *p: 字符串首地址
 */
void OLED_ShowString(uint8_t x, uint8_t y, const uint8_t *p) {
    #define MAX_CHAR_POSX 122
    #define MAX_CHAR_POSY 58
    while (*p != '\0') {
        if (x > MAX_CHAR_POSX) { x = 0; y += 16; }
        if (y > MAX_CHAR_POSY) { y = x = 0; OLED_Clear(); }
        OLED_ShowChar(x, y, *p, 12, 1);
        x += 8;
        p++;
    }
}

/*
 * 设置显示位置
 * x: 列地址(0~127), y: 页地址(0~7)
 */
void OLED_Set_Pos(unsigned char x, unsigned char y) {
    OLED_WR_Byte(0xB0 + y, SSD1306_CMD);
    OLED_WR_Byte(((x & 0xF0) >> 4) | 0x10, SSD1306_CMD);
    OLED_WR_Byte((x & 0x0F), SSD1306_CMD);
}

/*
 * 显示汉字 (需要预先生成字模数据)
 * x,y: 起始坐标, no: 字库序号, font_width: 字宽, font_height: 字高
 */
void OLED_ShowCHinese(uint8_t x, uint8_t y, uint8_t no, uint8_t font_width, uint8_t font_height) {
    uint8_t t, i;
    for (i = 0; i < (font_height / 8); i++) {
        OLED_Set_Pos(x, y + i);
        for (t = 0; t < font_width; t++) {
            OLED_WR_Byte(Hzk16[(font_height / 8) * no + i][t], SSD1306_DATA);
        }
    }
}

/*==========================================================================
 * SSD1306 初始化 (I2C模式)
 *==========================================================================*/
void OLED_Init(void) {
    delay_ms(100);  // 等待SSD1306上电稳定

    /* 基本初始化序列 */
    OLED_WR_Byte(0xAE, SSD1306_CMD);    // 关闭显示
    OLED_WR_Byte(0xD5, SSD1306_CMD);    // 设置时钟分频
    OLED_WR_Byte(0x80, SSD1306_CMD);    // 默认值
    OLED_WR_Byte(0xA8, SSD1306_CMD);    // 设置多路复用率
    OLED_WR_Byte(0x3F, SSD1306_CMD);    // 1/64 duty
    OLED_WR_Byte(0xD3, SSD1306_CMD);    // 设置显示偏移
    OLED_WR_Byte(0x00, SSD1306_CMD);    // 无偏移
    OLED_WR_Byte(0x40, SSD1306_CMD);    // 设置起始行0
    OLED_WR_Byte(0x8D, SSD1306_CMD);    // 电荷泵设置
    OLED_WR_Byte(0x14, SSD1306_CMD);    // 开启电荷泵
    OLED_WR_Byte(0x20, SSD1306_CMD);    // 设置内存地址模式
    OLED_WR_Byte(0x02, SSD1306_CMD);    // 页地址模式
    OLED_WR_Byte(0xA1, SSD1306_CMD);    // 段重映射: 列127映射到SEG0
    OLED_WR_Byte(0xC0, SSD1306_CMD);    // COM扫描方向: 正常
    OLED_WR_Byte(0xDA, SSD1306_CMD);    // COM引脚配置
    OLED_WR_Byte(0x12, SSD1306_CMD);    // 交替模式, 禁用COM左右重映射
    OLED_WR_Byte(0x81, SSD1306_CMD);    // 对比度设置
    OLED_WR_Byte(0xCF, SSD1306_CMD);    // 对比度值(0~255)
    OLED_WR_Byte(0xD9, SSD1306_CMD);    // 预充电周期
    OLED_WR_Byte(0xF1, SSD1306_CMD);    // Phase1=15, Phase2=1
    OLED_WR_Byte(0xDB, SSD1306_CMD);    // VCOMH电压
    OLED_WR_Byte(0x30, SSD1306_CMD);    // 0.83*VCC
    OLED_WR_Byte(0xA4, SSD1306_CMD);    // 全局显示开启 (正常显示)
    OLED_WR_Byte(0xA6, SSD1306_CMD);    // 正常显示 (非反色)
    OLED_WR_Byte(0xAF, SSD1306_CMD);    // 开启显示
    OLED_Clear();
}
