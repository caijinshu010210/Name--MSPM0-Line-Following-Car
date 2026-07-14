# Claude Code 会话交接文件

> 生成时间: 2026-07-13
> 项目路径: `d:\TI\merchant_source\gray_level\WHEELTEC_C07A_IRF_CAR (2)\WHEELTEC_C07A_IRF_CAR\empty_LP_MSPM0G3507_nortos_ticlang_1`
> 工程类型: TI MSPM0G3507, 无RTOS, TI Clang (ticlang) 编译器
> 系统: Windows 11, 无Git安装, 无GitHub CLI

---

## 一、项目结构

```
empty_LP_MSPM0G3507_nortos_ticlang_1/
├── empty.c                  # 主函数入口 + 主循环
├── empty.h
├── Debug/
│   ├── ti_msp_dl_config.c   # SysConfig生成的外设初始化 (GPIO/PWM/Timer/UART/ADC/DMA)
│   └── ti_msp_dl_config.h   # 所有引脚定义、外设实例名、中断号
├── Hardware/
│   ├── board.h              # 总头文件, 类型定义, 全局变量extern声明
│   ├── oled.c / oled.h      # SSD1306 软件I2C OLED驱动 (128x64)
│   ├── key.c / key.h        # 按键驱动 (PA25, 支持单击/双击/长按状态机)
│   ├── motor.c / motor.h    # 电机驱动 (GPIO方向 + PWM占空比)
│   ├── encoder.c / encoder.h # 编码器 (GPIO中断方式, GROUP1_IRQHandler)
│   ├── led.c / led.h        # LED驱动 (PB27, 低电平点亮)
│   ├── adc.c / adc.h        # ADC电压采集
│   └── IR_Module.c / IR_Module.h # 8路循迹传感器 + 循迹主逻辑
├── Control/
│   ├── control.c / control.h # 核心控制: 定时器中断ISR, PI控制器, 按键处理
│   ├── show.c / show.h       # OLED显示内容布局 + 蓝牙APP数据发送
│   └── uart_callback.c/h     # UART回调
```

---

## 二、已确认的项目事实 (Confirmed Facts)

### 2.1 硬件引脚 (来源: `Debug/ti_msp_dl_config.h`)

| 功能 | 引脚 | 说明 |
|------|------|------|
| OLED SCL | PA31 | 软件I2C |
| OLED SDA | PA28 | 软件I2C, 运行时切换输入/输出模式 |
| 按键 KEY | PA25 | 低电平有效, 内部上拉 |
| LED | PB27 | 低电平点亮 |
| 电机PWM | PB15(CCP0), PB16(CCP1) | TIMG8, 8000周期(5kHz) |
| 电机方向 | AIN1=PA13, AIN2=PA12, BIN1=PB0, BIN2=PB1 | |
| 编码器A | E1A=PA16, E1B=PA15 | GPIO中断 |
| 编码器B | E2A=PA24, E2B=PA17 | GPIO中断 |
| 传感器 | S1=PB25, S2=PB24, S3=PB20, S4=PA14, S5=PB18, S6=PB19, S7=PB10, S8=PA7 | 用户确认接线正确 |
| UART0 | TX=PA0, RX=PA1 | 调试/蓝牙, 115200 |
| UART1 | TX=PB6, RX=PB7 | APP通信, 9600 |

### 2.2 中断架构 (来源: `Debug/ti_msp_dl_config.c` + 源码)

| 中断源 | IRQ Handler | 优先级 | 周期/触发 |
|--------|-------------|--------|-----------|
| TIMG0 (定时器0) | `TIMER_0_INST_IRQHandler` (= `TIMG0_IRQHandler`) | 未特别设置 | 5ms (200Hz) |
| GPIOA (编码器) | `GROUP1_IRQHandler` | 0 (最高) | 边沿触发 |
| UART0 | `UART0_IRQHandler` | 未设置 | - |
| UART1 | `UART1_IRQHandler` | 1 | DMA接收 |
| ADC0 | `ADC0_IRQHandler` | 未设置 | 自动连续采样 |

### 2.3 定时器0 ISR 内部执行顺序 (来源: `Control/control.c:23-62`)

```
每5ms执行:
  1. 按键扫描 (边沿检测 + 200ms消抖)
  2. LED_Flash(100)
  3. 读编码器 → 计算实际速度
  4. 根据Run_Mode选择: Get_RC() 或 IRDM_line_inspection()
  5. PI控制器计算PWM
  6. 根据Flag_Stop输出PWM或0
```

### 2.4 主循环结构 (来源: `empty.c:61-68`)

```c
while (1) {
    Voltage = Get_battery_volt();   // ADC读电压
    BTBufferHandler();              // 蓝牙缓冲处理
    oled_show();                    // OLED全屏刷新
    APP_Show();                     // 蓝牙发送数据
}
```

主循环无延时, 由 `oled_show()` 中的 I2C 软件通信自然限速。一次 `OLED_Refresh_Gram()` 写入 8页×128列=1024字节, 每字节约112µs, 总计约 **115ms/帧**。

### 2.5 用户确认的事实

- **LED在按键时会翻转** → 按键检测正常, `Flag_Stop` 确实在翻转
- **传感器接线与代码一致** → `IR_Module.h` 中的宏定义正确
- **200mm/s 是合适的基础速度**

---

## 三、原始需求与当前状态

### 3.1 需求1: OLED按按键后显示ON

**用户报告**: 按下按键后OLED不刷新到ON, 停留在初始界面。

**当前状态**: **未解决**。LED翻转证明 `Flag_Stop` 确实在改变, 但OLED显示始终不更新。

**已尝试但无效的方案**:
1. ~~给 `Flag_Stop` 加 `volatile`~~ — 已加, 无效
2. ~~把按键检测从ISR移到主循环~~ — 导致小车不动, 已撤回
3. ~~I2C协议修复: WaitAck中SDA方向切换只在SCL低电平时进行~~ — 保留了, 但未验证是否有效
4. ~~I2C总线恢复机制 (I2C_Bus_Recovery + 重试)~~ — 导致OLED完全不显示, 已撤回
5. ~~主循环加delay_ms(50) + 计数器限频~~ — 已撤回

**待核实的假设**:
- [ ] 软件I2C是否存在时序问题需要示波器验证PA31(SCL)和PA28(SDA)
- [ ] SDA在输入模式下是否需要外部上拉电阻 (当前已启用内部上拉)
- [ ] GPIOA的编码器中断(GROUP1_IRQHandler)是否会影响I2C时序
- [ ] `OLED_ShowString(x, y, "OFF")` 中字符串字面量 `const char*` 与参数 `const uint8_t*` 是否存在类型不匹配问题
- [ ] 对比度/显示位置是否正确, 显示内容是否实际写到了屏幕可见区域

**当前OLED代码关键改动** (来源: `Hardware/oled.c`):
- `SDA_Input_Mode()`: 使用 `DL_GPIO_RESISTOR_PULL_UP` (原始为 `DL_GPIO_RESISTOR_NONE`)
- `I2C_WaitAck()`: 先 `I2C_SCL_L()` 再 `SDA_Input_Mode()`, 先 `I2C_SCL_L()` 再 `SDA_Output_Mode()` (原始版本在SCL高电平期间切换SDA方向)

### 3.2 需求2: 提高循迹速度

**当前状态**: BaseSpeed=200mm/s, 用户确认合适。

### 3.3 需求3: 直角弯流畅转弯

**用户报告**: 循迹时摇摆严重, 直角弯转弯角度过小。

**当前状态**: 调整了参数但用户反馈摇摆更严重。

### 3.4 需求4: 递增式起步

**用户报告**: 起步加速度过大。

**当前状态**: 已实现, 但用户反馈加速度仍然大。

---

## 四、所有修改的文件清单 (当前状态 vs 原始)

### 4.1 `Control/control.c` — 当前修改

**行15**: PI参数
```c
// 原始: float Velocity_KP = 400, Velocity_KI = 400;
float Velocity_KP = 450, Velocity_KI = 400;
```

**行16-17**: volatile声明
```c
// 原始: int Run_Mode = 1;
// 原始: u8 Flag_Stop = 1;
volatile int Run_Mode = 1;
volatile u8 Flag_Stop = 1;
```

**行26-37**: 按键扫描替换 (原始使用 `Key()` 函数 + `key_scan(200)` 状态机)
```c
// 原始: Key();
// 替换为边沿检测 + 200ms消抖:
{
    static u8 key_last = 1;
    static u16 debounce_cnt = 0;
    u8 key_now = (DL_GPIO_readPins(KEY_PORT, KEY_key_PIN) & KEY_key_PIN) ? 1 : 0;
    if (debounce_cnt > 0) debounce_cnt--;
    if (key_last == 1 && key_now == 0 && debounce_cnt == 0) {
        Flag_Stop = !Flag_Stop;
        debounce_cnt = 40;  // 200ms
    }
    key_last = key_now;
}
```
**注意**: 原始 `Key()` 函数 (行212-222) 仍保留在文件中但未被调用。

### 4.2 `Control/control.h` — 当前修改

**行45**: volatile声明
```c
// 原始: extern int Run_Mode;
extern volatile int Run_Mode;
```

### 4.3 `Hardware/board.h` — 当前修改

**行71**: volatile声明
```c
// 原始: extern u8 Flag_Stop, Flag_Show;
extern volatile u8 Flag_Stop, Flag_Show;
```

### 4.4 `Hardware/IR_Module.c` — 当前修改

**行18-23**: 循迹参数
```c
// 原始值: Turn90Angle=150, TurnMaxAngle=100, TurnMidAngle=50, TurnMinAngle=25, BaseSpeed=120, ForwardLimit=60
float Turn90Angle  = 160;
float TurnMaxAngle = 100;
float TurnMidAngle = 50;
float TurnMinAngle = 25;
float BaseSpeed = 200;
float ForwardLimit = 180;
```

**行120-122, 131-133**: 新增 0x0F 和 0xF0 传感器状态
```c
// 新增 (原始无此case):
case 0x0F: turn_diff = TurnMaxAngle; break;   // S5-S8
case 0xF0: turn_diff = -TurnMaxAngle; break;  // S1-S4
```

**行148-166**: 丢线处理增强
```c
// 原始: 丢线时保持上次转向, 使用中等角度
// 修改为: 根据上次偏离程度升级转弯力度 (小→大, 中→90, 大→超90)
// 原始默认: turn_diff = 0
// 修改默认: turn_diff = TurnMaxAngle
```

**行201-231**: 速度曲线 + 递增起步
```c
// 原始速度计算:
//   if (turn_diff < ForwardLimit) base_speed_mm = BaseSpeed;
//   else base_speed_mm = 0;
// 修改为渐进式:
//   base_speed_mm = BaseSpeed - (BaseSpeed * 0.7f * |turn_diff| / ForwardLimit);
//   大转弯保持30%速度

// 新增递增起步 (原始无):
#define MAX_ACCEL 0.0015f  // 约0.3m/s²
// 目标速度每5ms最多变化MAX_ACCEL
```

### 4.5 `Hardware/IR_Module.h` — 未修改

### 4.6 `Hardware/oled.c` — 当前修改

**行33-38**: SDA_Input_Mode 改为启用上拉
```c
// 原始: DL_GPIO_RESISTOR_NONE
DL_GPIO_RESISTOR_PULL_UP
```

**行69-81**: I2C_WaitAck 修复
```c
// 原始:
//   SDA_Input_Mode();   ← SCL可能为高
//   I2C_SCL_H();
// 修改为:
//   I2C_SCL_L();        ← 先确保SCL低
//   SDA_Input_Mode();
//   I2C_SCL_H();
```

### 4.7 `Control/show.c` — 当前修改

**行22**: 第1行显示简化
```c
// 原始: 根据Car_Mode显示 "Mec"/"Omni"/"AKM"/"Diff"/"4WD"/"Tank"
// 修改为: 只显示 "Diff" (Car_Mode==3)
if (Car_Mode == 3)  OLED_ShowString(0, 0, "Diff");
```

**行32-38**: 第3行新增速度显示
```c
// 原始: 只显示 "VZ" + turn_diff
// 修改为: "VZ" + turn_diff + "SP" + base_speed_mm
```

**行68-77**: 第6行电压后显示OFF/ON
```c
// 与原始相同位置 (95, 50)
if (Flag_Stop)   OLED_ShowString(95, 50, "OFF");
if (!Flag_Stop)  OLED_ShowString(95, 50, "ON ");
```

### 4.8 `empty.c` — 当前修改

主循环结构与原始相同, 无修改。

---

## 五、已尝试但失败的方案 (供参考避免重复)

| 方案 | 失败表现 | 原因分析 |
|------|---------|---------|
| 主循环inline按键检测 | 小车不动 | Flag_Stop初始=1, 主循环按键检测不可靠; 与ISR双重翻转 |
| I2C_Bus_Recovery + 重试 | OLED完全不显示 | 恢复逻辑干扰正常I2C通信, 可能在SDA读取后未正确恢复输出模式 |
| 主循环 delay_ms(50) + oled_cnt | OLED不显示 | 减少了刷新频率但未解决根本问题 |
| Flag_Stop移到第一行显示 "RUN"/"STOP" | 用户未确认效果 | 后来因I2C恢复逻辑导致OLED完全不显示, 撤回 |

---

## 六、尚未验证的假设 (TODO)

### 6.1 OLED核心问题 (最优先)

1. **I2C总线是否正常**: 需要用示波器/逻辑分析仪检查PA31(SCL)和PA28(SDA)的波形
2. **是否存在外部上拉电阻**: 软件I2C通常需要外部4.7kΩ上拉电阻。当前已启用MSPM0内部上拉, 但阻值可能不够 (通常~40kΩ)
3. **GPIOA中断是否干扰I2C**: `GROUP1_IRQHandler` 处理编码器PA15/PA16/PA17/PA24, 不涉及PA28/PA31, 但同一GPIO端口的中断可能有隐藏影响
4. **OLED初始化后I2C状态**: `OLED_Init()` → `OLED_Clear()` 是否正确结束, 后续 `OLED_WR_Byte` 是否能正常开始新事务

### 6.2 循迹问题

5. **转弯角度参数是否合适**: 当前 Turn90Angle=160, 用户反馈仍摇摆。原始值150可能才是正确的基线
6. **丢线处理力度升级是否导致振荡**: 丢线时从小弯直接跳到大弯可能造成过纠正
7. **递增起步MAX_ACCEL是否生效**: 0.0015/5ms = 0.3m/s², 从0到200mm/s需约0.67秒, 用户仍感觉加速度大, 可能需要进一步降低

---

## 七、建议的下一步调试顺序

### 优先级1: 恢复OLED显示

1. **最小化测试**: 在 `OLED_Init()` 之后直接写一个固定内容, 不进入主循环, 验证I2C硬件是否工作
   ```c
   OLED_Init();
   OLED_ShowString(0, 0, "TEST");
   OLED_Refresh_Gram();
   while(1);  // 停在这里
   ```
2. **检查上拉电阻**: 用万用表量PA28空闲电压, 应为3.3V。如果是0V或浮空, 需要外部4.7kΩ上拉
3. **对比原始oled.c**: 如果上面测试失败, 恢复原始 `oled.c` (不做任何修改) 再测试

### 优先级2: 循迹参数调优

4. **恢复原始循迹参数基线**: Turn90Angle=150, TurnMaxAngle=100, BaseSpeed=120, ForwardLimit=60
5. **只加递增起步**: 保留 MAX_ACCEL 机制, 从0.001f 开始测试
6. **逐步提高BaseSpeed**: 120 → 150 → 180 → 200, 每步测试稳定性
7. **直角弯单独调优**: 只增大 Turn90Angle (150→180→200), 其他参数不动

### 优先级3: 起步加速度

8. **降低MAX_ACCEL**: 从 0.001f (0.2m/s²) 开始, 如果仍然大, 降到 0.0005f (0.1m/s²)

---

## 八、文件校验和 (当前状态)

以下为当前各文件关键行号, 用于快速定位:

| 文件 | 关键位置 | 内容 |
|------|---------|------|
| `control.c:15` | Velocity_KP/KI | 450/400 |
| `control.c:16-17` | volatile声明 | Flag_Stop, Run_Mode |
| `control.c:26-37` | 按键扫描 | 边沿检测+消抖 |
| `IR_Module.c:18-23` | 循迹参数 | Turn90=160, BaseSpeed=200 |
| `IR_Module.c:120-133` | 新增case | 0x0F, 0xF0 |
| `IR_Module.c:148-166` | 丢线处理 | 力度升级 |
| `IR_Module.c:222` | MAX_ACCEL | 0.0015f |
| `oled.c:34-38` | SDA_Input_Mode | PULL_UP |
| `oled.c:69-81` | I2C_WaitAck | 修复SCL/SDA时序 |
| `show.c:22` | 第1行 | "Diff" |
| `show.c:32-38` | 第3行 | VZ+SP |
| `show.c:68-77` | 第6行 | V+OFF/ON |
| `empty.c:61-68` | 主循环 | 与原始相同 |
