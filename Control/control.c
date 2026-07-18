/*
 * 电机控制核心模块
 * 功能: 编码器读取、PI速度控制、定时器中断处理、按键控制
 *
 * 版本: 5.7
 * 更新: 2021-04-29
 */
#include "control.h"
#include "IR_Grayscale8.h" /* Gray8_LineTrack */
#include "mpu6050.h"

u8 CCD_count, ELE_count;
int Sensor_Left, Sensor_Middle, Sensor_Right, Sensor;

/* 输入诊断变量 (CCS Watch可观测) */
volatile uint32_t timer0_irq_entry_count = 0;  /* CPU进入TIMG0中断函数即+1, 不论IIDX */
volatile uint32_t timer0_isr_count       = 0;  /* 识别到真实ZERO事件后才+1 */
volatile uint8_t  key_pa25_raw           = 1;
volatile uint32_t key_pa25_press_count   = 0;

/* 电机数据流诊断变量 (CCS Watch可观测, 不参与控制逻辑) */
volatile float motor_diag_target_left    = 0.0f;  /* 物理左轮目标速度 (mm/s), 来自PI_Left输入Target×1000 */
volatile float motor_diag_target_right   = 0.0f;  /* 物理右轮目标速度 (mm/s), 来自PI_Right输入Target×1000 */
volatile float motor_diag_encoder_left   = 0.0f;  /* 物理左轮编码器速度 (m/s), 来自PI_Left输入Encoder */
volatile float motor_diag_encoder_right  = 0.0f;  /* 物理右轮编码器速度 (m/s), 来自PI_Right输入Encoder */
volatile float motor_diag_pwm_left       = 0.0f;  /* 物理左轮PWM, Set_PWM第一个参数 */
volatile float motor_diag_pwm_right      = 0.0f;  /* 物理右轮PWM, Set_PWM第二个参数 */
volatile int32_t encoder_diag_count_left   = 0;    /* 编码器E2A(左轮)原始累计计数 (有符号) */
volatile int32_t encoder_diag_count_right  = 0;    /* 编码器E1A(右轮)原始累计计数 (有符号) */
volatile uint32_t encoder_diag_irq_left    = 0;    /* GROUP1_IRQHandler中E2A中断进入次数 */
volatile uint32_t encoder_diag_irq_right   = 0;    /* GROUP1_IRQHandler中E1A中断进入次数 */

Encoder OriginalEncoder;                // 编码器原始数据
Motor_parameter MotorA, MotorB;         // 左右电机参数
// [2026-07-13] KP 450→400: 降低PI对turn_diff离散跳变的响应强度，测试是否减少直线摆动
// 原始值: Velocity_KP = 450
float Velocity_KP = 400, Velocity_KI = 400;  // PI控制参数
volatile int Run_Mode = 1;                   // 运行模式: 0=APP遥控, 1=循迹
volatile u8 Flag_Stop = 1;                   // 停止标志: 1=停止, 0=运行 (volatile: 中断修改)

/* 增量PI持久状态: 硬停车时统一清零, 防止恢复后沿用停车前残留 */
static float pi_left_pwm       = 0.0f;
static float pi_left_last_bias = 0.0f;
static float pi_right_pwm       = 0.0f;
static float pi_right_last_bias = 0.0f;

static void Reset_Incremental_PI_State(void)
{
    pi_left_pwm        = 0.0f;
    pi_left_last_bias  = 0.0f;
    pi_right_pwm       = 0.0f;
    pi_right_last_bias = 0.0f;
}

/*
 * 定时器0中断服务函数 (5ms周期, 200Hz)
 * 功能: 按键扫描、LED闪烁、编码器读取、运动控制、PI计算、PWM输出
 */
void TIMER_0_INST_IRQHandler(void) {
    uint8_t hard_stop = 0U;

    timer0_irq_entry_count++;  /* 诊断: CPU进入ISR即+1, 放在任何IIDX判断之前 */
    switch (DL_TimerG_getPendingInterrupt(TIMER_0_INST)) {
        case DL_TIMER_IIDX_ZERO:
            timer0_isr_count++;  /* 诊断: ISR执行计数 */
            MPU6050_Tick5ms();    /* 仅产生100Hz采样到期标志, 不访问I2C */

            /* 按键扫描 (边沿检测 + 200ms消抖, 防止机械抖动导致多次翻转) */
            {
                static u8 key_last = 1;
                static u16 debounce_cnt = 0;  // 消抖计数器
                u8 key_now = (DL_GPIO_readPins(KEY_PORT, KEY_key_PIN) & KEY_key_PIN) ? 1 : 0;
                key_pa25_raw = key_now;  /* 诊断: PA25原始电平 */
                if (debounce_cnt > 0) debounce_cnt--;  // 消抖倒计时 (每5ms减1)
                if (key_last == 1 && key_now == 0 && debounce_cnt == 0) {  // 下降沿且消抖期已过
                    Flag_Stop = !Flag_Stop;
                    key_pa25_press_count++;  /* 诊断: 有效按键计数 */
                    if (!Flag_Stop) {
                        Gray8_EnterReacquire();  /* 启动时进入REACQUIRE, 清除残留状态 */
                    }
                    debounce_cnt = 40;  // 40 * 5ms = 200ms消抖期
                }
                key_last = key_now;
            }
            /* LED闪烁指示 */
            LED_Flash(100);
            /* 读取编码器并计算速度 (E1A接右轮, E2A接左轮, 交换) */
            encoder_diag_count_left  = (int32_t)Get_Encoder_countB;  /* E2A = 左轮, 清零前记录 */
            encoder_diag_count_right = (int32_t)Get_Encoder_countA;  /* E1A = 右轮, 清零前记录 */
            Get_Velocity_From_Encoder(-Get_Encoder_countB, -Get_Encoder_countA);
            Get_Encoder_countA = Get_Encoder_countB = 0;

            /* 根据运行模式选择控制方式 */
            if (Run_Mode == 0) {
                Get_RC();               // APP遥控模式
            } else if (Run_Mode == 1) {
                Gray8_LineTrack();      // 八路灰度循迹 (替代旧 IRDM_line_inspection)
            }

            /* 目标生成后判定本周期硬停车: 停止标志或循迹丢线/全黑 */
            hard_stop = ((Flag_Stop != 0U) ||
                         ((Run_Mode == 1) && (gray_line_lost != 0U))) ? 1U : 0U;

            if (hard_stop != 0U) {
                /* 跳过正常PI并清除增量状态, 本周期最终硬输出0 */
                Reset_Incremental_PI_State();
                MotorA.Motor_Pwm = 0.0f;
                MotorB.Motor_Pwm = 0.0f;
            } else {
                /* 正常路径保持原有左右PI计算顺序 */
                MotorA.Motor_Pwm = Incremental_PI_Left(MotorA.Current_Encoder, MotorA.Target_Encoder);
                MotorB.Motor_Pwm = Incremental_PI_Right(MotorB.Current_Encoder, MotorB.Target_Encoder);
            }

            /* 记录诊断变量 (PI输入和输出, Set_PWM交换前) */
            motor_diag_target_left  = MotorB.Target_Encoder * 1000.0f;  /* 物理左轮目标 mm/s */
            motor_diag_target_right = MotorA.Target_Encoder * 1000.0f;  /* 物理右轮目标 mm/s */
            motor_diag_encoder_left  = MotorB.Current_Encoder; /* 物理左轮编码器 = MotorB */
            motor_diag_encoder_right = MotorA.Current_Encoder; /* 物理右轮编码器 = MotorA */
            motor_diag_pwm_left  = MotorB.Motor_Pwm;           /* 物理左轮PWM = MotorB (Set_PWM第一个参数) */
            motor_diag_pwm_right = MotorA.Motor_Pwm;           /* 物理右轮PWM = MotorA (Set_PWM第二个参数) */

            /* 硬停车优先; 正常输出保持物理左MotorB、物理右MotorA映射 */
            if (hard_stop != 0U) {
                Set_PWM(0, 0);
            } else {
                Set_PWM(MotorB.Motor_Pwm, MotorA.Motor_Pwm);
            }
            break;

        default:
            break;
    }
}

/*
 * 从编码器获取实际速度
 * 将编码器脉冲数转换为线速度 (m/s)
 *
 * 参数:
 *   Encoder1 - 左编码器脉冲数
 *   Encoder2 - 右编码器脉冲数
 */
void Get_Velocity_From_Encoder(int Encoder1, int Encoder2) {
    float Encoder_A_pr, Encoder_B_pr;
    OriginalEncoder.A = -Encoder1;
    OriginalEncoder.B = -Encoder2;
    Encoder_A_pr = OriginalEncoder.A;
    Encoder_B_pr = -OriginalEncoder.B;

    /* 编码器脉冲 → 线速度 (m/s) */
    MotorA.Current_Encoder = Encoder_A_pr * CONTROL_FREQUENCY * Perimeter
                             / (EncoderMultiples * ENCODER_RESOLUTION * MOTOR_GEAR_RATIO);
    MotorB.Current_Encoder = Encoder_B_pr * CONTROL_FREQUENCY * Perimeter
                             / (EncoderMultiples * ENCODER_RESOLUTION * MOTOR_GEAR_RATIO);
}

/*
 * 运动学逆解: 根据目标速度计算左右电机目标速度
 *
 * 参数:
 *   Vx - 目标线速度 (m/s)
 *   Vz - 目标角速度 (rad/s)
 */
void Get_Target_Encoder(float Vx, float Vz) {
    float amplitude = 3.5f;  // 轮子目标速度限幅
    if (Vx < 0) Vz = -Vz;

    /* 差速运动学逆解 */
    MotorA.Target_Encoder = Vx - Vz * Wheelspacing / 2.0f;  // 左轮目标速度
    MotorB.Target_Encoder = Vx + Vz * Wheelspacing / 2.0f;  // 右轮目标速度
}

/*
 * 绝对值函数
 */
int myabs(int a) {
    int temp;
    if (a < 0) temp = -a;
    else temp = a;
    return temp;
}

/*
 * 过压保护检测 (当前未启用)
 */
int Turn_Off(void) {
    u8 temp = 0;
    return temp;
}

/*
 * PWM限幅函数
 *
 * 参数:
 *   IN  - 输入值
 *   max - 最大值
 *   min - 最小值
 */
float PWM_Limit(float IN, float max, float min) {
    float OUT = IN;
    if (OUT > max) OUT = max;
    if (OUT < min) OUT = min;
    return OUT;
}

/*
 * 左电机增量式PI控制器
 * 公式: PWM += Kp*[e(k)-e(k-1)] + Ki*e(k)
 *
 * 参数:
 *   Encoder - 当前实际速度 (m/s)
 *   Target  - 目标速度 (m/s)
 * 返回: PWM值
 */
int Incremental_PI_Left(float Encoder, float Target) {
    float Bias;
    Bias = Target - Encoder;                                // 计算偏差
    pi_left_pwm += Velocity_KP * (Bias - pi_left_last_bias) + Velocity_KI * Bias;  // 增量式PI
    if (Flag_Stop) pi_left_pwm = 0;
    if (pi_left_pwm > 7800) pi_left_pwm = 7800;
    if (pi_left_pwm < -7800) pi_left_pwm = -7800;
    pi_left_last_bias = Bias;                               // 保存上次偏差
    return pi_left_pwm;
}

/*
 * 右电机增量式PI控制器
 */
int Incremental_PI_Right(float Encoder, float Target) {
    float Bias;
    Bias = Target - Encoder;
    pi_right_pwm += Velocity_KP * (Bias - pi_right_last_bias) + Velocity_KI * Bias;
    if (Flag_Stop) pi_right_pwm = 0;
    if (pi_right_pwm > 7800) pi_right_pwm = 7800;
    if (pi_right_pwm < -7800) pi_right_pwm = -7800;
    pi_right_last_bias = Bias;
    return pi_right_pwm;
}

/*
 * APP遥控模式处理
 * 根据蓝牙接收到的方向指令设置目标速度
 */
void Get_RC(void) {
    u8 Flag_Move = 1;
    switch (Flag_Direction) {
        case 1: Move_X = +RC_Velocity; Move_Z = 0;        break;  // 前进
        case 2: Move_X = +RC_Velocity; Move_Z = -PI / 2;  break;  // 右前
        case 3: Move_X = 0;            Move_Z = -PI / 2;  break;  // 右转
        case 4: Move_X = -RC_Velocity; Move_Z = -PI / 2;  break;  // 右后
        case 5: Move_X = -RC_Velocity; Move_Z = 0;        break;  // 后退
        case 6: Move_X = -RC_Velocity; Move_Z = +PI / 2;  break;  // 左后
        case 7: Move_X = 0;            Move_Z = +PI / 2;  break;  // 左转
        case 8: Move_X = +RC_Velocity; Move_Z = +PI / 2;  break;  // 左前
        default: Move_X = 0;           Move_Z = 0;        break;  // 停止
    }

    /* 旋转控制 */
    if (Flag_Left == 1)       Move_Z = PI / 2;   // 左旋
    else if (Flag_Right == 1) Move_Z = -PI / 2;  // 右旋

    /* 根据车型调整Z轴控制 */
    if (Car_Mode == Akm_Car) {
        Move_Z = Move_Z * 2 / 9;   // 阿克曼车型前轮转角转换
    } else if (Car_Mode == Diff_Car || Car_Mode == Tank_Car || Car_Mode == FourWheel_Car) {
        Move_Z = Move_Z * RC_Velocity / 200;
    }

    /* 单位转换: mm/s → m/s */
    Move_X = Move_X / 1000;
    Move_Y = Move_Y / 1000;

    /* 运动学逆解, 获取电机目标速度 */
    Get_Target_Encoder(Move_X, Move_Z);
}

/*
 * 按键处理函数
 * 单击: 切换启动/停止
 * 双击: 切换运行模式 (APP/循迹)
 */
void Key(void) {
    u8 tmp;
    tmp = key_scan(200);
    if (tmp == 1) {
        Flag_Stop = !Flag_Stop;     // 单击: 启动/停止
        LED_Toggle();               // 调试: 按键时翻转LED
    } else if (tmp == 2) {
        Run_Mode++;                  // 双击: 切换模式
        Run_Mode %= 2;
    }
}

/*
 * TIMG0 软件轮询服务
 * 主循环调用, 检查MIS寄存器ZERO事件后直接调用ISR
 * busy标志防止ISR内部delay_us/OLED路径意外重入
 */
static volatile uint8_t timer0_poll_busy = 0U;

void TIMER0_PollService(void)
{
    if (timer0_poll_busy != 0U) {
        return;
    }

    if ((TIMER_0_INST->CPU_INT.MIS &
         DL_TIMERG_INTERRUPT_ZERO_EVENT) != 0U) {
        timer0_poll_busy = 1U;
        TIMER_0_INST_IRQHandler();
        timer0_poll_busy = 0U;
    }
}
