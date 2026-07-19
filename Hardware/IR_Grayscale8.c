/*
 * 八路灰度巡线模块驱动 (CD4051多路复用器)
 *
 * 状态机 (gray_curve_state):
 *   0 = STOP           Flag_Stop=1
 *   1 = REACQUIRE      启动后等待稳定黑线
 *   2 = STRAIGHT       |error_x10| < 15
 *   3 = MEDIUM_CURVE   15 ≤ |error_x10| < 35
 *   4 = SHARP_CURVE    |error_x10| ≥ 35 或边缘传感器
 *   5 = LINE_LOST      active_count=0
 *   6 = ALL_BLACK      active_count=8
 *
 * 子区域 (gray_curve_subzone):
 *   0 = CENTER        |error_x10| < 10
 *   1 = NEAR_CENTER   10 ≤ |error_x10| < 30
 *   2 = MEDIUM        30 ≤ |error_x10| < 55 或非边缘外侧传感器
 *   3 = SHARP         |error_x10| ≥ 55 或边缘传感器
 *
 * 急弯分级 (gray_sharp_stage):
 *   0 = NOT_SHARP     非急弯
 *   1 = SHARP_ENTRY   边缘传感器刚进入 (82mm/s)
 *   2 = SHARP_DEEP    边缘持续 ≥3 周期或误差极大 (75mm/s)
 */
#include "IR_Grayscale8.h"
#include "board.h"
#include "control.h"

/*==========================================================================
 * 全局数据
 *==========================================================================*/
uint8_t gray_raw[8];
uint8_t gray_line[8];

/*==========================================================================
 * 调试变量
 *==========================================================================*/
volatile int32_t gray_active_count    = 0;
volatile int32_t gray_weighted_sum    = 0;
volatile int32_t gray_line_error      = 0;
volatile float   gray_turn_correction = 0.0f;
volatile float   gray_left_target     = 0.0f;
volatile float   gray_right_target    = 0.0f;
volatile uint8_t gray_line_lost       = 0;

volatile int16_t gray_track_error         = 0;
volatile int16_t gray_track_error_x10     = 0;
volatile float   gray_track_correction    = 0.0f;
volatile float   gray_track_left_cmd      = 0.0f;
volatile float   gray_track_right_cmd     = 0.0f;
volatile uint8_t gray_track_sensor_mask   = 0;
volatile uint8_t gray_curve_state         = 0;
volatile uint8_t gray_curve_subzone       = 0;
volatile uint8_t gray_track_first_active  = 0;
volatile uint8_t gray_track_last_active   = 0;
volatile uint8_t gray_track_active_span   = 0;
volatile float   gray_dynamic_base_speed  = 0.0f;
volatile float   gray_correction_gain_scale = 1.0f;
volatile uint8_t gray_edge_sensor_active  = 0;

volatile uint8_t gray_reacquire_cycles    = 0;
volatile uint8_t gray_target_curve_state  = 0;

volatile float   gray_raw_left_cmd   = 0.0f;
volatile float   gray_raw_right_cmd  = 0.0f;
volatile uint8_t gray_cmd_slew_active = 0;

volatile uint8_t gray_sharp_stage         = 0;
volatile uint8_t gray_edge_persist_cycles = 0;
volatile uint8_t gray_edge_release_cycles = 0;

volatile int8_t  gray_turn_direction          = 0;
volatile float   gray_turn_gain               = 1.0f;
volatile float   gray_correction_before_trim  = 0.0f;
volatile float   gray_correction_after_trim   = 0.0f;
volatile uint8_t gray_temp_mech_comp_active   = 0;

volatile uint8_t  gray_corner_diag_candidate       = 0;
volatile uint8_t  gray_corner_diag_persist_cycles  = 0;
volatile uint8_t  gray_corner_diag_latched         = 0;
volatile uint8_t  gray_corner_diag_rearm_cycles    = 0;
volatile uint32_t gray_corner_diag_event_count     = 0U;
volatile uint32_t gray_corner_diag_cancel_count    = 0U;
volatile uint8_t  gray_corner_diag_last_event_mask = 0;

static uint8_t  prev_flag_stop      = 1;
static uint8_t  curve_downgrade_cnt = 0;
static float    prev_left_cmd       = 0.0f;
static float    prev_right_cmd      = 0.0f;

/*==========================================================================
 * 循迹参数
 *==========================================================================*/
#define GRAY_KP               19.0f
#define GRAY_MAX_CORRECT      50.0f
#define GRAY_SAFE_MAX_CORRECT 33.0f

/* 曲线状态阈值 */
#define CURVE_MEDIUM_THRESH   15
#define CURVE_SHARP_THRESH    35
#define CURVE_DOWNGRADE_CYC   3

/* 子区域阈值 */
#define SUBZONE_CENTER_THRESH     10
#define SUBZONE_NEAR_THRESH       30
#define SUBZONE_MEDIUM_THRESH     55

/* 各子区域速度和增益 */
#define SPEED_CENTER              115.0f
#define SPEED_NEAR_CENTER         100.0f
#define SPEED_MEDIUM              90.0f
#define SPEED_REACQUIRE           70.0f

/* 急弯分级速度 */
#define SPEED_SHARP_ENTRY         86.0f
#define SPEED_SHARP_DEEP          88.0f

/* 急弯分级增益 */
#define GAIN_CENTER               1.0f
#define GAIN_NEAR_CENTER          1.0f
#define GAIN_MEDIUM               1.25f
#define GAIN_SHARP_ENTRY          1.4f
#define GAIN_SHARP_DEEP           1.5f

/* 急弯分级最大修正量 */
#define MAX_CORRECT_CENTER        25.0f
#define MAX_CORRECT_NEAR_CENTER   25.0f
#define MAX_CORRECT_MEDIUM        45.0f
#define MAX_CORRECT_SHARP_ENTRY   56.0f
#define MAX_CORRECT_SHARP_DEEP    73.0f

/* 急弯分级内侧轮最低速度 */
#define CURVE_INNER_MIN_NORMAL    15.0f
#define CURVE_INNER_MIN_ENTRY     30.0f
#define CURVE_INNER_MIN_DEEP      15.0f

/* 急弯分级滞回参数 */
#define SHARP_ENTRY_PERSIST_CYC   3   /* 边缘持续N周期后进入SHARP_DEEP */
#define SHARP_DEEP_RELEASE_CYC    2   /* 边缘消失N周期后退回SHARP_ENTRY */
#define SHARP_DEEP_ERROR_THRESH   60  /* error_x10绝对值直接进入SHARP_DEEP */

/* 斜坡限制 (每5ms周期最大变化量, mm/s) */
#define SLEW_DOWN_NORMAL          8.0f
#define SLEW_UP_NORMAL            4.0f
#define SLEW_DOWN_SHARP           10.0f
#define SLEW_UP_SHARP             4.0f

#define REACQUIRE_MIN_CYCLES      4

#define EDGE_SENSOR_MASK          0xC3U   /* bit0(S0), bit1(S1), bit6(S6), bit7(S7) */

#define CORNER_DIAG_CONFIRM_CYCLES  2U
#define CORNER_DIAG_REARM_CYCLES   10U

#define GRAY_CORRECTION_POLARITY  (1.0f)

/* 临时机械误差补偿 (新底盘到位后关闭)
 * correction < 0 → 左转 → 乘以 LEFT_TURN_GAIN
 * correction > 0 → 右转 → 不补偿
 * correction = 0 → 直行 → 不补偿
 */
#define GRAY_TEMP_MECH_COMP_ENABLE  1
#define GRAY_LEFT_TURN_GAIN         1.03f
#define GRAY_RIGHT_TURN_GAIN        1.00f

static const int8_t gray_weights[8] = {-7, -5, -3, -1, 1, 3, 5, 7};

/*==========================================================================
 * 内部辅助
 *==========================================================================*/
static void gray_clear_outputs(void)
{
    MotorA.Target_Encoder      = 0.0f;
    MotorB.Target_Encoder      = 0.0f;
    gray_track_correction      = 0.0f;
    gray_track_left_cmd        = 0.0f;
    gray_track_right_cmd       = 0.0f;
    gray_left_target           = 0.0f;
    gray_right_target          = 0.0f;
    gray_turn_correction       = 0.0f;
    gray_line_error            = 0;
    gray_track_error           = 0;
    gray_track_error_x10       = 0;
    gray_dynamic_base_speed    = 0.0f;
    gray_correction_gain_scale = 0.0f;
    gray_raw_left_cmd          = 0.0f;
    gray_raw_right_cmd         = 0.0f;
    gray_cmd_slew_active       = 0;
    gray_sharp_stage           = 0;
    gray_edge_persist_cycles   = 0;
    gray_edge_release_cycles   = 0;
    prev_left_cmd              = 0.0f;
    prev_right_cmd             = 0.0f;
}

static uint8_t gray_sat_inc_u8(uint8_t value)
{
    return (value < 0xFFU) ? (uint8_t)(value + 1U) : value;
}

static void gray_corner_diag_update(uint8_t sensor_mask, int32_t active_count)
{
    uint8_t candidate = ((((sensor_mask & 0x0FU) == 0x0FU) &&
                          ((sensor_mask & 0xE0U) == 0U)) ? 1U : 0U);
    uint8_t normal_narrow = (((active_count >= 1) && (active_count <= 3) &&
                              ((sensor_mask & 0xC3U) == 0U) &&
                              ((sensor_mask & 0x18U) != 0U)) ? 1U : 0U);

    gray_corner_diag_candidate = candidate;

    if (gray_corner_diag_latched == 0U) {
        gray_corner_diag_rearm_cycles = 0U;
        if (candidate != 0U) {
            gray_corner_diag_persist_cycles =
                gray_sat_inc_u8(gray_corner_diag_persist_cycles);
            if (gray_corner_diag_persist_cycles >= CORNER_DIAG_CONFIRM_CYCLES) {
                gray_corner_diag_latched = 1U;
                gray_corner_diag_event_count++;
                gray_corner_diag_last_event_mask = sensor_mask;
            }
        } else {
            if (gray_corner_diag_persist_cycles == 1U) {
                gray_corner_diag_cancel_count++;
            }
            gray_corner_diag_persist_cycles = 0U;
        }
        return;
    }

    if (candidate != 0U) {
        gray_corner_diag_persist_cycles =
            gray_sat_inc_u8(gray_corner_diag_persist_cycles);
    }

    if (normal_narrow != 0U) {
        gray_corner_diag_rearm_cycles =
            gray_sat_inc_u8(gray_corner_diag_rearm_cycles);
        if (gray_corner_diag_rearm_cycles >= CORNER_DIAG_REARM_CYCLES) {
            gray_corner_diag_latched = 0U;
            gray_corner_diag_persist_cycles = 0U;
            gray_corner_diag_rearm_cycles = 0U;
        }
    } else {
        gray_corner_diag_rearm_cycles = 0U;
    }
}

/*==========================================================================
 * CD4051 底层
 *==========================================================================*/
static void Gray8_SelectChannel(uint8_t channel)
{
    if (channel & 0x01) DL_GPIO_setPins(GRAY_AD0_PORT, GRAY_AD0_PIN_AD0_PIN);
    else                DL_GPIO_clearPins(GRAY_AD0_PORT, GRAY_AD0_PIN_AD0_PIN);
    if (channel & 0x02) DL_GPIO_setPins(GRAY_AD1_PORT, GRAY_AD1_PIN_AD1_PIN);
    else                DL_GPIO_clearPins(GRAY_AD1_PORT, GRAY_AD1_PIN_AD1_PIN);
    if (channel & 0x04) DL_GPIO_setPins(GRAY_AD2_PORT, GRAY_AD2_PIN_AD2_PIN);
    else                DL_GPIO_clearPins(GRAY_AD2_PORT, GRAY_AD2_PIN_AD2_PIN);
}

static uint8_t Gray8_ReadOUT(void)
{
    return (DL_GPIO_readPins(GRAY_OUT_PORT, GRAY_OUT_PIN_OUT_PIN) != 0) ? 1 : 0;
}

/*==========================================================================
 * 公共接口
 *==========================================================================*/
void Gray8_Init(void)
{
    DL_GPIO_clearPins(GRAY_AD0_PORT, GRAY_AD0_PIN_AD0_PIN);
    DL_GPIO_clearPins(GRAY_AD1_PORT, GRAY_AD1_PIN_AD1_PIN);
    DL_GPIO_clearPins(GRAY_AD2_PORT, GRAY_AD2_PIN_AD2_PIN);
    gray_curve_state = 0;
    prev_flag_stop   = 1;
    prev_left_cmd    = 0.0f;
    prev_right_cmd   = 0.0f;
    gray_corner_diag_candidate       = 0U;
    gray_corner_diag_persist_cycles  = 0U;
    gray_corner_diag_latched         = 0U;
    gray_corner_diag_rearm_cycles    = 0U;
    gray_corner_diag_event_count     = 0U;
    gray_corner_diag_cancel_count    = 0U;
    gray_corner_diag_last_event_mask = 0U;
}

void Gray8_EnterReacquire(void)
{
    gray_reacquire_cycles  = 0;
    curve_downgrade_cnt    = 0;
    gray_clear_outputs();
    gray_curve_state = 1;
}

void Gray8_ReadAll(uint8_t result[8])
{
    uint8_t ch;
    for (ch = 0; ch < 8; ch++) {
        Gray8_SelectChannel(ch);
        delay_us(50);
        result[ch] = Gray8_ReadOUT();
    }
    for (ch = 0; ch < 8; ch++) {
        gray_raw[ch]  = result[ch];
        gray_line[ch] = result[ch];
    }
}

/*==========================================================================
 * 斜坡限制: 平滑目标速度变化
 * 所有正常循迹状态最终都经过此函数输出
 *==========================================================================*/
static void gray_slew_limit(float raw_l, float raw_r, uint8_t is_sharp)
{
    float slew_down = is_sharp ? SLEW_DOWN_SHARP : SLEW_DOWN_NORMAL;
    float slew_up   = is_sharp ? SLEW_UP_SHARP   : SLEW_UP_NORMAL;
    float diff_l = raw_l - prev_left_cmd;
    float diff_r = raw_r - prev_right_cmd;
    float out_l, out_r;
    uint8_t active = 0;

    if (diff_l > slew_up)    { diff_l = slew_up;    active = 1; }
    if (diff_l < -slew_down) { diff_l = -slew_down; active = 1; }
    out_l = prev_left_cmd + diff_l;

    if (diff_r > slew_up)    { diff_r = slew_up;    active = 1; }
    if (diff_r < -slew_down) { diff_r = -slew_down; active = 1; }
    out_r = prev_right_cmd + diff_r;

    gray_cmd_slew_active = active;
    gray_track_left_cmd  = out_l;
    gray_track_right_cmd = out_r;
    prev_left_cmd        = out_l;
    prev_right_cmd       = out_r;
}

/*==========================================================================
 * 急弯分级状态机
 *==========================================================================*/
static void gray_update_sharp_stage(uint8_t edge_active, int16_t abs_error)
{
    if (!edge_active) {
        gray_edge_persist_cycles = 0;
        gray_edge_release_cycles++;
        if (gray_sharp_stage == 2 && gray_edge_release_cycles >= SHARP_DEEP_RELEASE_CYC) {
            gray_sharp_stage = 1;  /* SHARP_DEEP → SHARP_ENTRY */
            gray_edge_release_cycles = 0;
        }
        if (gray_sharp_stage == 1 && gray_edge_release_cycles >= CURVE_DOWNGRADE_CYC) {
            gray_sharp_stage = 0;  /* SHARP_ENTRY → NOT_SHARP */
            gray_edge_release_cycles = 0;
        }
    } else {
        gray_edge_release_cycles = 0;
        gray_edge_persist_cycles++;
        if (gray_sharp_stage == 0) {
            gray_sharp_stage = 1;  /* 进入 SHARP_ENTRY */
        }
        if (gray_sharp_stage == 1) {
            if (gray_edge_persist_cycles >= SHARP_ENTRY_PERSIST_CYC ||
                abs_error >= SHARP_DEEP_ERROR_THRESH) {
                gray_sharp_stage = 2;  /* SHARP_ENTRY → SHARP_DEEP */
                gray_edge_persist_cycles = 0;
            }
        }
        /* SHARP_DEEP 持续: 保持 stage=2 */
    }
}

/*==========================================================================
 * 八路循迹控制 (5ms定时器周期调用)
 *==========================================================================*/
void Gray8_LineTrack(void)
{
    int32_t weighted_sum = 0;
    int32_t active_count = 0;
    int16_t error_x10    = 0;
    int16_t abs_error    = 0;
    float   correction   = 0.0f;
    float   left_speed, right_speed;
    float   dyn_base, gain_scale, max_correct;
    float   inner_min;
    uint8_t buf[8];
    uint8_t sensor_mask = 0;
    uint8_t first_active = 0xFF;
    uint8_t last_active  = 0;
    uint8_t edge_active  = 0;
    uint8_t target_curve;
    uint8_t subzone;
    uint8_t is_sharp_slew = 0;
    uint8_t i;

    /*--- 检测 Flag_Stop 启动边沿 ---*/
    if (prev_flag_stop && !Flag_Stop) {
        Gray8_EnterReacquire();
    }
    prev_flag_stop = Flag_Stop;

    /*--- 读取灰度 ---*/
    Gray8_ReadAll(buf);
    (void)buf;

    /*--- 计算加权位置 ---*/
    for (i = 0; i < 8; i++) {
        if (gray_line[i]) {
            weighted_sum += gray_weights[i];
            active_count++;
            sensor_mask |= (1U << i);
            if (first_active == 0xFF) first_active = i;
            last_active = i;
        }
    }

    gray_active_count       = active_count;
    gray_weighted_sum       = weighted_sum;
    gray_track_sensor_mask  = sensor_mask;
    gray_track_first_active = first_active;
    gray_track_last_active  = last_active;
    gray_track_active_span  = (first_active == 0xFF) ? 0 : (uint8_t)(last_active - first_active + 1);

    gray_corner_diag_update(sensor_mask, active_count);

    edge_active = ((sensor_mask & EDGE_SENSOR_MASK) != 0U) ? 1U : 0U;
    gray_edge_sensor_active = edge_active;

    /*=== STOP ===*/
    if (Flag_Stop) {
        gray_clear_outputs();
        gray_curve_state      = 0;
        gray_curve_subzone    = 0;
        gray_line_lost        = 0;
        gray_reacquire_cycles = 0;
        curve_downgrade_cnt   = 0;
        return;
    }

    /*=== 全黑 ===*/
    if (active_count == 8) {
        gray_clear_outputs();
        gray_curve_state      = 6;
        gray_curve_subzone    = 0;
        gray_line_lost        = 2;
        gray_reacquire_cycles = 0;
        curve_downgrade_cnt   = 0;
        return;
    }

    /*=== 丢线 ===*/
    if (active_count == 0) {
        gray_clear_outputs();
        gray_curve_state      = 5;
        gray_curve_subzone    = 0;
        gray_line_lost        = 1;
        gray_reacquire_cycles = 0;
        curve_downgrade_cnt   = 0;
        return;
    }

    /*=== 检测到黑线 ===*/
    gray_line_lost = 0;

    /*--- REACQUIRE ---*/
    if (gray_curve_state == 1 || gray_curve_state == 5) {
        gray_reacquire_cycles++;
        if (gray_reacquire_cycles < REACQUIRE_MIN_CYCLES) {
            gray_dynamic_base_speed    = SPEED_REACQUIRE;
            gray_correction_gain_scale = 0.0f;
            gray_track_correction      = 0.0f;
            gray_turn_correction       = 0.0f;
            gray_curve_subzone         = 0;
            gray_sharp_stage           = 0;
            gray_raw_left_cmd          = SPEED_REACQUIRE;
            gray_raw_right_cmd         = SPEED_REACQUIRE;
            gray_slew_limit(SPEED_REACQUIRE, SPEED_REACQUIRE, 0);
            MotorA.Target_Encoder      = gray_track_left_cmd  * 0.001f;
            MotorB.Target_Encoder      = gray_track_right_cmd * 0.001f;
            gray_left_target           = gray_track_left_cmd;
            gray_right_target          = gray_track_right_cmd;
            gray_curve_state           = 1;
            return;
        }
        gray_reacquire_cycles = 0;
    }

    /*=== 计算误差 ===*/
    error_x10 = (int16_t)(weighted_sum * 10 / active_count);
    abs_error = (error_x10 >= 0) ? error_x10 : -error_x10;

    gray_line_error      = (int32_t)(weighted_sum / active_count);
    gray_track_error     = (int16_t)(weighted_sum / active_count);
    gray_track_error_x10 = error_x10;

    /*--- 更新急弯分级 ---*/
    gray_update_sharp_stage(edge_active, abs_error);

    /*--- 子区域分类 ---*/
    if (abs_error >= SUBZONE_MEDIUM_THRESH || edge_active) {
        subzone = 3;  /* SHARP */
    } else if (abs_error >= SUBZONE_NEAR_THRESH) {
        subzone = 2;  /* MEDIUM */
    } else if (abs_error >= SUBZONE_CENTER_THRESH) {
        subzone = 1;  /* NEAR_CENTER */
    } else {
        subzone = 0;  /* CENTER */
    }
    gray_curve_subzone = subzone;

    /*--- 曲线状态分类 ---*/
    if (abs_error >= CURVE_SHARP_THRESH || edge_active) {
        target_curve = 4;
    } else if (abs_error >= CURVE_MEDIUM_THRESH) {
        target_curve = 3;
    } else {
        target_curve = 2;
    }
    gray_target_curve_state = target_curve;

    /*--- 滞回降级 ---*/
    if (target_curve < gray_curve_state) {
        if (abs_error < CURVE_MEDIUM_THRESH && !edge_active) {
            curve_downgrade_cnt++;
            if (curve_downgrade_cnt >= CURVE_DOWNGRADE_CYC) {
                gray_curve_state = target_curve;
                curve_downgrade_cnt = 0;
            }
        } else {
            curve_downgrade_cnt = 0;
        }
    } else {
        gray_curve_state = target_curve;
        curve_downgrade_cnt = 0;
    }

    /*--- 根据子区域+急弯分级选择参数 ---*/
    switch (subzone) {
        case 3:  /* SHARP */
            if (gray_sharp_stage >= 2) {
                /* SHARP_DEEP */
                dyn_base    = SPEED_SHARP_DEEP;
                gain_scale  = GAIN_SHARP_DEEP;
                max_correct = MAX_CORRECT_SHARP_DEEP;
                inner_min   = CURVE_INNER_MIN_DEEP;
            } else {
                /* SHARP_ENTRY */
                dyn_base    = SPEED_SHARP_ENTRY;
                gain_scale  = GAIN_SHARP_ENTRY;
                max_correct = MAX_CORRECT_SHARP_ENTRY;
                inner_min   = CURVE_INNER_MIN_ENTRY;
            }
            is_sharp_slew = 1;
            break;
        case 2:  /* MEDIUM */
            dyn_base    = SPEED_MEDIUM;
            gain_scale  = GAIN_MEDIUM;
            max_correct = MAX_CORRECT_MEDIUM;
            inner_min   = CURVE_INNER_MIN_NORMAL;
            break;
        case 1:  /* NEAR_CENTER */
            dyn_base    = SPEED_NEAR_CENTER;
            gain_scale  = GAIN_NEAR_CENTER;
            max_correct = MAX_CORRECT_NEAR_CENTER;
            inner_min   = CURVE_INNER_MIN_NORMAL;
            break;
        default: /* CENTER */
            dyn_base    = SPEED_CENTER;
            gain_scale  = GAIN_CENTER;
#if GRAY_TRACK_SAFE_TEST
            max_correct = GRAY_SAFE_MAX_CORRECT;
#else
            max_correct = MAX_CORRECT_CENTER;
#endif
            inner_min   = CURVE_INNER_MIN_NORMAL;
            break;
    }

    gray_dynamic_base_speed    = dyn_base;
    gray_correction_gain_scale = gain_scale;

    /*--- P控制 ---*/
    correction = GRAY_CORRECTION_POLARITY * gain_scale * GRAY_KP * (float)error_x10 / 10.0f;
    if (correction >  max_correct) correction =  max_correct;
    if (correction < -max_correct) correction = -max_correct;

    /*--- 临时机械误差补偿 (仅左转增强) ---*/
    gray_correction_before_trim = correction;
    if (correction < -0.5f) {
        /* correction < 0 → 左转 (X3,X4方向, left_cmd < right_cmd) */
        gray_turn_direction = -1;
#if GRAY_TEMP_MECH_COMP_ENABLE
        correction *= GRAY_LEFT_TURN_GAIN;
        gray_turn_gain = GRAY_LEFT_TURN_GAIN;
        gray_temp_mech_comp_active = 1;
#else
        gray_turn_gain = GRAY_RIGHT_TURN_GAIN;
        gray_temp_mech_comp_active = 0;
#endif
        /* 补偿后重新限幅 */
        if (correction < -max_correct) correction = -max_correct;
    } else if (correction > 0.5f) {
        /* correction > 0 → 右转 */
        gray_turn_direction = 1;
        gray_turn_gain = GRAY_RIGHT_TURN_GAIN;
        gray_temp_mech_comp_active = 0;
    } else {
        /* 直行 */
        gray_turn_direction = 0;
        gray_turn_gain = GRAY_RIGHT_TURN_GAIN;
        gray_temp_mech_comp_active = 0;
    }
    gray_correction_after_trim = correction;

    gray_turn_correction  = correction;
    gray_track_correction = correction;

    /*--- 左右轮目标 (斜坡前) ---*/
    if (correction >= 0.0f) {
        left_speed  = dyn_base;
        right_speed = dyn_base - correction;
    } else {
        left_speed  = dyn_base + correction;
        right_speed = dyn_base;
    }

    if (left_speed  < inner_min) left_speed  = inner_min;
    if (right_speed < inner_min) right_speed = inner_min;
    if (left_speed  > dyn_base) left_speed  = dyn_base;
    if (right_speed > dyn_base) right_speed = dyn_base;

    gray_raw_left_cmd  = left_speed;
    gray_raw_right_cmd = right_speed;

    /*--- 斜坡限制 (所有正常循迹状态统一经过) ---*/
    gray_slew_limit(left_speed, right_speed, is_sharp_slew);

    /*--- 输出 ---*/
    MotorA.Target_Encoder = gray_track_left_cmd  * 0.001f;
    MotorB.Target_Encoder = gray_track_right_cmd * 0.001f;
    gray_left_target      = gray_track_left_cmd;
    gray_right_target     = gray_track_right_cmd;
}
