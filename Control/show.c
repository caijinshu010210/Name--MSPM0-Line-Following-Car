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

    /* 第4行: OVL遥测 或 左电机 */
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

    /* 第5行: OVL统计 或 右电机 */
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
        OLED_ShowString(72, 50, (const uint8_t *)"L");
        OLED_ShowNumber(78, 50, oval_v2_disp_lost, 2, 12);
        OLED_ShowString(94, 50, (const uint8_t *)"C");
        OLED_ShowNumber(100, 50, oval_v2_disp_clip, 2, 12);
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

/*
 * OVL离线诊断页面 (停车后显示, 最多6页自动翻页)
 * 前提: 仅在Run_Mode==2、Flag_Stop!=0、ovl_diag_valid!=0时调用
 *       此时5ms循迹已停止, 不存在与控制路径的竞争
 * 翻页: 基于timer0_irq_entry_count (200Hz), 每3秒切换
 * 页0-1: 偏移统计 / 目标速度+灰度
 * 页2-5: 事件历史 (每页2条, 最新优先)
 */
extern volatile uint32_t timer0_irq_entry_count; /* control.c, 200Hz ISR入口计数 */

#define OVL_PAGE_TICKS 600U  /* 200Hz × 3s = 600 ticks */
#define OVL_BASE_PAGES 2U    /* 固定基础页数 */

/* 显示单条事件 (行0或行1, 每条占24像素高) */
static void ovl_show_event(uint8_t y_base, const OvlDiagEvent *ep) {
    uint16_t abs_e, abs_c;
    uint8_t bit;
    /* 顺序号 + 方向 */
    OLED_ShowNumber(0, y_base, ep->seq, 4, 12);
    OLED_ShowString(30, y_base, ep->dir ? (const uint8_t *)"P" : (const uint8_t *)"N");
    /* error */
    abs_e = (uint16_t)(ep->error >= 0 ? ep->error : -ep->error);
    if (ep->error < 0) OLED_ShowString(40, y_base, (const uint8_t *)"-");
    OLED_ShowNumber(48, y_base, abs_e, 4, 12);
    /* correction */
    abs_c = (uint16_t)(ep->corr >= 0 ? ep->corr : -ep->corr);
    if (ep->corr < 0) OLED_ShowString(80, y_base, (const uint8_t *)"-");
    OLED_ShowNumber(88, y_base, abs_c, 4, 12);
    /* 灰度8位 (第二行) */
    for (bit = 0; bit < 8; bit++) {
        OLED_ShowNumber(bit * 8, y_base + 12, (ep->gray8 >> bit) & 1U, 1, 12);
    }
    /* L/R目标速度 */
    OLED_ShowString(66, y_base + 12, (const uint8_t *)"L");
    OLED_ShowNumber(74, y_base + 12, (uint16_t)(ep->ltarg >= 0 ? ep->ltarg : -ep->ltarg), 3, 12);
    OLED_ShowString(96, y_base + 12, (const uint8_t *)"R");
    OLED_ShowNumber(104, y_base + 12, (uint16_t)(ep->rtarg >= 0 ? ep->rtarg : -ep->rtarg), 3, 12);
}

void ovl_offline_show(void) {
    static uint8_t  ovl_page = 0U;
    static uint8_t  ovl_prev_valid = 0U;
    static uint32_t ovl_page_prev_cnt = 0U;
    uint16_t abs_val;
    uint8_t total_pages;
    uint8_t evt_pages;

    /* 新一轮停车: 重置翻页状态 */
    if (ovl_prev_valid == 0U && ovl_diag_valid != 0U) {
        ovl_page = 0U;
        ovl_page_prev_cnt = timer0_irq_entry_count;
    }
    ovl_prev_valid = ovl_diag_valid;

    /* 计算总页数: 基础2页 + 事件页 (每页2条) */
    evt_pages = (ovl_evt_count + 1U) / 2U;
    if (evt_pages > 4U) evt_pages = 4U;
    total_pages = OVL_BASE_PAGES + evt_pages;

    /* 自动翻页 */
    {
        uint32_t elapsed = timer0_irq_entry_count - ovl_page_prev_cnt;
        if (elapsed >= OVL_PAGE_TICKS) {
            ovl_page++;
            if (ovl_page >= total_pages) ovl_page = 0U;
            ovl_page_prev_cnt = timer0_irq_entry_count;
        }
    }

    memset(OLED_GRAM, 0, 128 * 8 * sizeof(uint8_t));

    if (ovl_page == 0U) {
        /* === 第1页: 标题 + 偏移统计 + error/correction === */
        OLED_ShowString(0, 0, (const uint8_t *)"OVL OFFLINE V1");
        OLED_ShowString(0, 12, (const uint8_t *)"SNAP:");
        OLED_ShowString(42, 12, ovl_diag_valid ? (const uint8_t *)"OK" : (const uint8_t *)"--");
        OLED_ShowString(0, 24, (const uint8_t *)"+");
        OLED_ShowNumber(8, 24, ovl_diag_pos_count, 5, 12);
        OLED_ShowString(56, 24, (const uint8_t *)"-");
        OLED_ShowNumber(64, 24, ovl_diag_neg_count, 5, 12);
        OLED_ShowString(0, 36, (const uint8_t *)"E");
        abs_val = (uint16_t)(ovl_diag_last_err >= 0 ? ovl_diag_last_err : -ovl_diag_last_err);
        if (ovl_diag_last_err < 0) OLED_ShowString(8, 36, (const uint8_t *)"-");
        OLED_ShowNumber(16, 36, abs_val, 4, 12);
        OLED_ShowString(48, 36, (const uint8_t *)"C");
        abs_val = (uint16_t)(ovl_diag_last_corr >= 0 ? ovl_diag_last_corr : -ovl_diag_last_corr);
        if (ovl_diag_last_corr < 0) OLED_ShowString(56, 36, (const uint8_t *)"-");
        OLED_ShowNumber(64, 36, abs_val, 4, 12);
    } else if (ovl_page == 1U) {
        /* === 第2页: 目标速度 + 灰度8位 + 页码 === */
        uint8_t i;
        OLED_ShowString(0, 0, (const uint8_t *)"OVL OFFLINE V2");
        OLED_ShowString(0, 12, (const uint8_t *)"L");
        if (ovl_diag_last_ltarg < 0) {
            OLED_ShowString(8, 12, (const uint8_t *)"-");
            OLED_ShowNumber(16, 12, (uint16_t)(-ovl_diag_last_ltarg), 4, 12);
        } else {
            OLED_ShowNumber(16, 12, (uint16_t)ovl_diag_last_ltarg, 4, 12);
        }
        OLED_ShowString(56, 12, (const uint8_t *)"R");
        if (ovl_diag_last_rtarg < 0) {
            OLED_ShowString(64, 12, (const uint8_t *)"-");
            OLED_ShowNumber(72, 12, (uint16_t)(-ovl_diag_last_rtarg), 4, 12);
        } else {
            OLED_ShowNumber(72, 12, (uint16_t)ovl_diag_last_rtarg, 4, 12);
        }
        OLED_ShowString(100, 12, (const uint8_t *)"mm");
        for (i = 0; i < 8; i++) {
            OLED_ShowNumber(i * 16, 28, gray_line[i], 1, 12);
        }
        OLED_ShowString(0, 48, (const uint8_t *)"PG:");
        OLED_ShowNumber(24, 48, ovl_page + 1U, 1, 12);
    } else {
        /* === 第3-6页: 事件历史 (每页2条, 最新优先) === */
        uint8_t evt_page_idx = ovl_page - OVL_BASE_PAGES; /* 0-based事件页索引 */
        uint8_t newest_idx;  /* 最新事件在buf中的索引 */
        uint8_t slot;
        OLED_ShowString(0, 0, (const uint8_t *)"EVT");
        OLED_ShowNumber(24, 0, ovl_page + 1U, 1, 12);
        OLED_ShowString(0, 48, (const uint8_t *)"PG:");
        OLED_ShowNumber(24, 48, ovl_page + 1U, 1, 12);

        /* 最新事件索引: (wpos - 1) & 0x07 */
        newest_idx = (ovl_evt_wpos + OVL_EVT_BUF_CAP - 1U) & 0x07U;

        for (slot = 0; slot < 2; slot++) {
            uint8_t age = evt_page_idx * 2U + slot; /* 0=最新, 1=次新, ... */
            if (age < ovl_evt_count) {
                uint8_t idx = (newest_idx + OVL_EVT_BUF_CAP - age) & 0x07U;
                ovl_show_event(slot == 0U ? 12U : 36U, &ovl_evt_buf[idx]);
            } else {
                OLED_ShowString(0, slot == 0U ? 12U : 36U, (const uint8_t *)"--");
            }
        }
    }

    OLED_Refresh_Gram();
}
