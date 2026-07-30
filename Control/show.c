/*
 * OLED显示和APP数据发送
 * 显示内容: 小车模式、传感器状态、转向、电机速度、电压
 */
#include "show.h"
#include "IR_Grayscale8.h" /* gray_line[8], gray_track_correction, gray_dynamic_base_speed */

/*
 * OLED显示函数
 * 显示布局:
 *   第1行: 小车模式 + 运行模式
 *   第2行: 8路CD4051灰度传感器状态 (从左到右, 1=黑线)
 *   第3行: 纠偏量 + 基础速度
 *   第4行: 左电机目标/实际速度
 *   第5行: 右电机目标/实际速度
 *   第6行: 电压 + 运行状态
 */
/* 校准诊断变量 (由control.c中MOTOR_EQUAL_PWM_CAL_ENABLE模块更新) */
#if MOTOR_EQUAL_PWM_CAL_ENABLE
extern volatile uint8_t  vs_cal_state;
extern volatile uint8_t  vs_cal_step;
extern volatile uint32_t vs_cal_elapsed_ms;
extern volatile uint16_t vs_cal_pwm_raw;
extern volatile int16_t  vs_cal_left_spd;
extern volatile int16_t  vs_cal_right_spd;
extern volatile int32_t  vs_cal_left_cnt;
extern volatile int32_t  vs_cal_right_cnt;
extern volatile int16_t  vs_cal_diff;
extern volatile uint16_t vs_cal_completed;
extern volatile int32_t  cal_diff_permille[4];  /* D_permille: (R-L)*2000/(R+L) */
extern volatile uint16_t cal_pwm_percent[4];
extern volatile uint8_t  cal_result_valid[4];
extern volatile int32_t  cal_left_delta_r[4];
extern volatile int32_t  cal_right_delta_r[4];
extern volatile uint32_t encoder_diag_irq_left;
extern volatile uint32_t encoder_diag_irq_right;
#endif

void oled_show(void) {
    uint8_t i;
    memset(OLED_GRAM, 0, 128 * 8 * sizeof(uint8_t));

#if MOTOR_EQUAL_PWM_CAL_ENABLE
    /* ===== 机械校准OLED页面 ===== */
    {
        static uint8_t cal_show_step = 0U;
        static uint16_t cal_show_cnt = 0U;
        uint8_t pct = cal_pwm_percent[cal_show_step];

        /* 行0: MCAL S<state> N<step> */
        OLED_ShowString(0, 0, (const uint8_t *)"MCAL");
        OLED_ShowString(40, 0, (const uint8_t *)"S");
        OLED_ShowNumber(48, 0, vs_cal_state, 1, 12);
        OLED_ShowString(60, 0, (const uint8_t *)"N");
        OLED_ShowNumber(68, 0, (vs_cal_state == 4U) ? cal_show_step : vs_cal_step, 1, 12);

        if (vs_cal_state == 4U) {
            /* DONE: 循环显示4组锁存结果 */
            OLED_ShowString(0, 10, (const uint8_t *)"PWM");
            OLED_ShowNumber(30, 10, pct, 2, 12);
            OLED_ShowString(48, 10, (const uint8_t *)"%");

            if (cal_result_valid[cal_show_step] == 0U) {
                /* 无效结果 */
                OLED_ShowString(0, 20, (const uint8_t *)"ERR");
            } else {
                /* 行2: NL 左轮脉冲 */
                OLED_ShowString(0, 20, (const uint8_t *)"NL");
                OLED_ShowNumber(18, 20, (uint32_t)(cal_left_delta_r[cal_show_step] >= 0 ? cal_left_delta_r[cal_show_step] : -cal_left_delta_r[cal_show_step]), 5, 12);

                /* 行3: NR 右轮脉冲 */
                OLED_ShowString(0, 30, (const uint8_t *)"NR");
                OLED_ShowNumber(18, 30, (uint32_t)(cal_right_delta_r[cal_show_step] >= 0 ? cal_right_delta_r[cal_show_step] : -cal_right_delta_r[cal_show_step]), 5, 12);

                /* 行4: D% (D正=右轮快) */
                OLED_ShowString(0, 40, (const uint8_t *)"D");
                {
                    int32_t d = cal_diff_permille[cal_show_step];
                    uint32_t d_abs = (uint32_t)(d >= 0 ? d : -d);
                    if (d >= 0) OLED_ShowString(10, 40, (const uint8_t *)"+");
                    else        OLED_ShowString(10, 40, (const uint8_t *)"-");
                    OLED_ShowNumber(18, 40, d_abs / 10, 3, 12);
                    OLED_ShowString(42, 40, (const uint8_t *)".");
                    OLED_ShowNumber(48, 40, d_abs % 10, 1, 12);
                    OLED_ShowString(56, 40, (const uint8_t *)"%");
                }
            }

            cal_show_cnt++;
            if (cal_show_cnt >= 300U) {
                cal_show_cnt = 0U;
                cal_show_step = (cal_show_step + 1U) & 0x03U;
            }
        } else {
            /* 测试中: 实时显示当前档位 */
            OLED_ShowString(0, 10, (const uint8_t *)"PWM");
            OLED_ShowNumber(30, 10, (vs_cal_state > 0U) ? cal_pwm_percent[vs_cal_step] : 0, 2, 12);
            OLED_ShowString(48, 10, (const uint8_t *)"% R");
            OLED_ShowNumber(68, 10, vs_cal_pwm_raw, 4, 12);

            /* 行2: HL 左轮中断累计 (IDLE时人工验证映射) */
            OLED_ShowString(0, 20, (const uint8_t *)"HL");
            OLED_ShowNumber(18, 20, (uint32_t)encoder_diag_irq_left, 5, 12);

            /* 行3: HR 右轮中断累计 */
            OLED_ShowString(0, 30, (const uint8_t *)"HR");
            OLED_ShowNumber(18, 30, (uint32_t)encoder_diag_irq_right, 5, 12);
        }

        /* 行5: 电压 */
        OLED_ShowString(0, 50, (const uint8_t *)"V");
        OLED_ShowNumber(10, 50, (int)Voltage, 2, 12);
        OLED_ShowString(26, 50, (const uint8_t *)".");
        OLED_ShowNumber(32, 50, (u16)(Voltage * 10) % 10, 1, 12);

        cal_show_step = cal_show_step; /* suppress unused warning */
    }
    OLED_Refresh_Gram();
    return;
#endif

    /* 第1行: 小车模式 + 固件标识 + 运行模式 */
    OLED_ShowString(0, 0, "GRAY");
    OLED_ShowString(48, 0, (const uint8_t *)"CB8");

    if (Run_Mode == 0)       OLED_ShowString(90, 0, "APP");
    else if (Run_Mode == 1)  OLED_ShowString(90, 0, "IRF");
    else if (Run_Mode == 2)  OLED_ShowString(90, 0, "OVL");

    /* 第2行: 8路CD4051灰度传感器 (1=黑线) */
    for (i = 0; i < 8; i++) {
        OLED_ShowNumber(i * 16, 10, gray_line[i], 1, 12);
    }

    /* 第3行: 纠偏量 + 基础速度 */
    OLED_ShowString(0, 20, "CR");
    if (gray_track_correction < 0)  OLED_ShowString(24, 20, "-");
    else                             OLED_ShowString(24, 20, "+");
    OLED_ShowNumber(32, 20, myabs((int)(gray_track_correction)), 4, 12);
    OLED_ShowString(72, 20, "SP");
    OLED_ShowNumber(92, 20, (int)gray_dynamic_base_speed, 3, 12);

    /* 第4行: OVL统计 时间 或 左电机 */
    if (Run_Mode == 2) {
        uint32_t sec = oval_v2_run_ms / 1000U;
        uint8_t  min = (uint8_t)(sec / 60U);
        uint8_t  s   = (uint8_t)(sec % 60U);
        uint8_t  cs  = (uint8_t)((oval_v2_run_ms % 1000U) / 10U);
        OLED_ShowString(0, 30, oval_v2_running ? "RUN" : "STP");
        OLED_ShowString(30, 30, (const uint8_t *)"T");
        OLED_ShowNumber(42, 30, min, 2, 12);
        OLED_ShowString(54, 30, (const uint8_t *)":");
        OLED_ShowNumber(60, 30, s, 2, 12);
        OLED_ShowString(72, 30, (const uint8_t *)".");
        OLED_ShowNumber(78, 30, cs, 2, 12);
    } else {
        OLED_ShowString(0, 30, "L");
        if ((MotorA.Target_Encoder * 1000) < 0)
            OLED_ShowString(16, 30, "-"),
            OLED_ShowNumber(26, 30, myabs((int)(MotorA.Target_Encoder * 1000)), 4, 12);
        else
            OLED_ShowString(16, 30, "+"),
            OLED_ShowNumber(26, 30, myabs((int)(MotorA.Target_Encoder * 1000)), 4, 12);

        if (MotorA.Current_Encoder < 0)  OLED_ShowString(60, 30, "-");
        else                              OLED_ShowString(60, 30, "+");
        OLED_ShowNumber(68, 30, myabs((int)(MotorA.Current_Encoder * 1000)), 4, 12);
        OLED_ShowString(96, 30, "mm/s");
    }

    /* 第5行: OVL统计 RMS/MAX/FLIPS/X1X8 或 右电机 */
    if (Run_Mode == 2) {
        uint16_t ra = (uint16_t)(oval_v2_disp_rms >= 0 ? oval_v2_disp_rms : -oval_v2_disp_rms);
        uint16_t ma = (uint16_t)(oval_v2_disp_max >= 0 ? oval_v2_disp_max : -oval_v2_disp_max);
        OLED_ShowString(0, 40, (const uint8_t *)"R");
        OLED_ShowNumber(6, 40, ra / 10U, 2, 12);
        OLED_ShowString(18, 40, (const uint8_t *)".");
        OLED_ShowNumber(24, 40, ra % 10U, 1, 12);
        OLED_ShowString(36, 40, (const uint8_t *)"M");
        OLED_ShowNumber(42, 40, ma / 10U, 2, 12);
        OLED_ShowString(54, 40, (const uint8_t *)".");
        OLED_ShowNumber(60, 40, ma % 10U, 1, 12);
        OLED_ShowString(72, 40, (const uint8_t *)"F");
        OLED_ShowNumber(78, 40, oval_v2_disp_flips, 2, 12);
        OLED_ShowString(94, 40, (const uint8_t *)"X");
        OLED_ShowNumber(100, 40, oval_v2_disp_x1x8, 2, 12);
    } else {
        OLED_ShowString(0, 40, "R");
        if ((MotorB.Target_Encoder * 1000) < 0)
            OLED_ShowString(16, 40, "-"),
            OLED_ShowNumber(26, 40, myabs((int)(MotorB.Target_Encoder * 1000)), 4, 12);
        else
            OLED_ShowString(16, 40, "+"),
            OLED_ShowNumber(26, 40, myabs((int)(MotorB.Target_Encoder * 1000)), 4, 12);

        if (MotorB.Current_Encoder < 0)  OLED_ShowString(60, 40, "-");
        else                              OLED_ShowString(60, 40, "+");
        OLED_ShowNumber(68, 40, myabs((int)(MotorB.Current_Encoder * 1000)), 4, 12);
        OLED_ShowString(96, 40, "mm/s");
    }

    /* 第6行: 电压 + 运行状态 (OVL时附加 L/C) */
    OLED_ShowString(0, 50, "V");
    OLED_ShowString(30, 50, ".");
    OLED_ShowString(64, 50, "V");
    OLED_ShowNumber(19, 50, (int)Voltage, 2, 12);
    OLED_ShowNumber(39, 50, (u16)(Voltage * 10) % 10, 2, 12);
    if (Run_Mode == 2) {
        /* 行6: LOST/CLIP BIAS/ENTRY */
        int16_t bias_abs = (int16_t)(oval_curve_bias >= 0.0f ? oval_curve_bias : -oval_curve_bias);
        OLED_ShowString(68, 50, (const uint8_t *)"B");
        OLED_ShowNumber(76, 50, (uint16_t)bias_abs, 2, 12);
        OLED_ShowString(88, 50, (const uint8_t *)"E");
        OLED_ShowNumber(96, 50, oval_curve_bias_entry_count, 2, 12);
    } else {
        if (Flag_Stop)   OLED_ShowString(95, 50, "OFF");
        if (!Flag_Stop)  OLED_ShowString(95, 50, "ON ");
    }

    /* 刷新显示 */
    OLED_Refresh_Gram();
}

/*
 * 发送数据到APP (蓝牙串口)
 * 格式: {A左速度:右速度:电压:0}$ 或 {Bx:y:z}$
 */
void APP_Show(void) {
    static u8 flag;
    int Encoder_Left_Show, Encoder_Right_Show, Voltage_Show;

    Voltage_Show = (Voltage - 1000) * 2 / 3;
    if (Voltage_Show < 0) Voltage_Show = 0;
    if (Voltage_Show > 100) Voltage_Show = 100;

    Encoder_Right_Show = Velocity_Right * 1.1;
    if (Encoder_Right_Show < 0) Encoder_Right_Show = -Encoder_Right_Show;
    Encoder_Left_Show = Velocity_Left * 1.1;
    if (Encoder_Left_Show < 0) Encoder_Left_Show = -Encoder_Left_Show;

    flag = !flag;

    if (PID_Send == 1) {
        /* 发送PID参数到APP */
        printf("{C%d:%d:%d:%d:%d:%d:%d:%d:%d:}$",
            (int)Velocity_KP, (int)Velocity_KI, (int)BaseSpeed,
            (int)(Turn90Angle), (int)(TurnMaxAngle), (int)(TurnMidAngle),
            (int)(TurnMinAngle), (int)ForwardLimit, (int)0);
        PID_Send = 0;
    } else if (flag == 0) {
        /* 发送速度和电压数据 */
        printf("{A%d:%d:%d:%d}$",
            (int)Encoder_Left_Show, (int)Encoder_Right_Show,
            (int)Voltage_Show, (int)0);
    } else {
        /* 发送姿态角数据 */
        printf("{B%d:%d:%d}$", (int)0, (int)0, (int)0);
    }
}

/*
 * 虚拟示波器数据发送 (上位机)
 */
void DataScope(void) {
    u8 i;
    unsigned char Send_Count;
    DataScope_Get_Channel_Data(0, 1);   // 通道1
    DataScope_Get_Channel_Data(0, 2);   // 通道2
    DataScope_Get_Channel_Data(0, 3);   // 通道3
    Send_Count = DataScope_Data_Generate(3);
    for (i = 0; i < Send_Count; i++) {
        // uart0_send_char(DataScope_OutPut_Buffer[i]);  // 如需发送, 取消注释
    }
}
