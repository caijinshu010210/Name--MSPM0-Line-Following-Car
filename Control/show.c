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
void oled_show(void) {
    uint8_t i;
    memset(OLED_GRAM, 0, 128 * 8 * sizeof(uint8_t));

    /* 第1行: 小车模式 + 运行模式 */
    OLED_ShowString(0, 0, "GRAY");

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

    /* 第4行: OVL Q2诊断 或 左电机 */
    if (Run_Mode == 2) {
        /* 行4: S<state> A<active> K<start_clear> */
        uint32_t t_ms = oval_q2_completed ? oval_q2_finish_time_ms : oval_v2_run_ms;
        OLED_ShowString(0, 30, (const uint8_t *)"S");
        OLED_ShowNumber(8, 30, oval_q2_state, 1, 12);
        OLED_ShowString(20, 30, (const uint8_t *)"A");
        OLED_ShowNumber(28, 30, (uint16_t)gray_active_count, 1, 12);
        OLED_ShowString(40, 30, (const uint8_t *)"K");
        OLED_ShowNumber(48, 30, oval_q2_start_clear_cnt, 2, 12);
        /* 时间 */
        OLED_ShowString(64, 30, (const uint8_t *)"T");
        OLED_ShowNumber(72, 30, t_ms / 1000U, 2, 12);
        OLED_ShowString(86, 30, (const uint8_t *)".");
        OLED_ShowNumber(92, 30, (t_ms % 1000U) / 100U, 1, 12);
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

    /* 第5行: OVL Q2距离/图案 或 右电机 */
    if (Run_Mode == 2) {
        /* 行5: D<distance> P<pattern> C<confirm> F<completed> H<hits> */
        int16_t dist_i = (int16_t)(oval_q2_distance_mm > 9999.0f ? 9999 :
                          (oval_q2_distance_mm < -999.0f ? -999 : oval_q2_distance_mm));
        OLED_ShowString(0, 40, (const uint8_t *)"D");
        OLED_ShowNumber(8, 40, (uint16_t)(dist_i >= 0 ? dist_i : -dist_i), 4, 12);
        OLED_ShowString(40, 40, (const uint8_t *)"P");
        OLED_ShowNumber(48, 40, oval_q2_finish_pattern, 1, 12);
        OLED_ShowString(56, 40, (const uint8_t *)"C");
        OLED_ShowNumber(64, 40, oval_q2_finish_confirm_cnt, 1, 12);
        OLED_ShowString(72, 40, (const uint8_t *)"F");
        OLED_ShowNumber(80, 40, oval_q2_completed, 1, 12);
        OLED_ShowString(88, 40, (const uint8_t *)"H");
        OLED_ShowNumber(96, 40, oval_q2_diag_pattern_hits, 3, 12);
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
        /* 行6: 已锁存时显示latch, 否则显示peak */
        if (oval_q2_state >= 3U) {
            OLED_ShowString(72, 50, (const uint8_t *)"L");
            OLED_ShowNumber(78, 50, oval_q2_latched_active, 1, 12);
            OLED_ShowString(86, 50, (const uint8_t *)"S");
            OLED_ShowNumber(92, 50, oval_q2_latched_span, 1, 12);
            OLED_ShowString(100, 50, (const uint8_t *)"M");
            OLED_ShowNumber(108, 50, oval_q2_latched_mask, 3, 12);
        } else {
            OLED_ShowString(72, 50, (const uint8_t *)"P");
            OLED_ShowNumber(78, 50, oval_q2_diag_peak_active, 1, 12);
            OLED_ShowString(86, 50, (const uint8_t *)"S");
            OLED_ShowNumber(92, 50, oval_q2_diag_peak_span, 1, 12);
            OLED_ShowString(100, 50, (const uint8_t *)"M");
            OLED_ShowNumber(108, 50, oval_q2_diag_peak_mask, 3, 12);
        }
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
