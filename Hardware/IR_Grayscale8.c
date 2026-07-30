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
#include <math.h>

/*==========================================================================
 * 全局数据
 *==========================================================================*/
uint8_t gray_raw[8];
uint8_t gray_line[8];

/* 传感器抽象帧: 每完整扫描后更新, 旧控制路径继续使用原有变量 */
volatile TrackSensorFrame sensor_frame;
static uint32_t sample_seq_counter = 0U;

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
volatile int8_t   gray_corner_diag_last_event_direction = 0;
volatile uint8_t  gray_corner_diag_armed = 0U;
volatile uint8_t  corner_candidate_score_left = 0U;
volatile uint8_t  corner_candidate_score_right = 0U;
volatile uint8_t  gray_mask_raw = 0U;
volatile uint8_t  gray_mask_normalized = 0U;
volatile uint8_t  corner_candidate_left = 0U;
volatile uint8_t  corner_candidate_right = 0U;
volatile uint8_t  corner_candidate_history_left = 0U;
volatile uint8_t  corner_candidate_history_right = 0U;
volatile uint8_t  corner_candidate_hits_left = 0U;
volatile uint8_t  corner_candidate_hits_right = 0U;
volatile uint8_t  corner_candidate_age = 0xFFU;
volatile uint8_t  corner_latched = 0U;
volatile uint8_t  corner_latch_reason = CORNER_LATCH_REASON_NONE;
volatile uint32_t corner_normal_latch_count = 0U;
volatile uint32_t corner_white_bridge_latch_count = 0U;
volatile uint32_t corner_candidate_reject_count = 0U;
volatile uint32_t line_lost_count = 0U;

volatile uint8_t  gray_corner_diag_sequence_active       = 0;
volatile uint16_t gray_corner_diag_cycles_since_event    = 0U;
volatile uint8_t  gray_corner_diag_last_nonwhite_mask    = 0;
volatile uint8_t  gray_corner_diag_white_streak          = 0;
volatile uint8_t  gray_corner_diag_white_captured        = 0;
volatile uint16_t gray_corner_diag_first_white_cycles    = 0U;
volatile uint16_t gray_corner_diag_white_confirm_cycles  = 0U;
volatile uint8_t  gray_corner_diag_pre_white_mask        = 0;
volatile uint32_t gray_corner_diag_white_capture_count   = 0U;
volatile uint32_t gray_corner_diag_sequence_timeout_count = 0U;

/* 稳定直线巡航诊断变量 (CCS Watch, 不参与控制) */
volatile uint8_t  gray_straight_cruise_active = 0U;
volatile uint8_t  gray_straight_cruise_stable_cycles = 0U;
volatile uint32_t gray_straight_cruise_entry_count = 0U;
volatile uint32_t gray_straight_cruise_exit_count = 0U;

/* MEDIUM退出恢复诊断 */
volatile uint8_t  gray_medium_recovery_active = 0U;
volatile uint8_t  gray_medium_recovery_cycles = 0U;
volatile uint32_t gray_medium_recovery_entry_count = 0U;
volatile uint32_t gray_medium_recovery_cancel_count = 0U;

static uint8_t  prev_flag_stop      = 1;
static uint8_t  curve_downgrade_cnt = 0;
static int8_t   corner_candidate_direction = 0;
static uint8_t  corner_candidate_last_mask_left = 0U;
static uint8_t  corner_candidate_last_mask_right = 0U;
static float    prev_left_cmd       = 0.0f;
static float    prev_right_cmd      = 0.0f;

/*==========================================================================
 * 循迹参数
 *==========================================================================*/
#define GRAY_KP               19.0f   /* ALIGN纠偏Kp, 已验证稳定 */
#define GRAY_KP_TRACK         14.0f   /* 普通TRACK巡线Kp */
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
#define SPEED_CENTER              238.0f  /* 232→238, ~2.6% */
#define SPEED_NEAR_CENTER         190.0f  /* 211→190, NEAR→MED梯度实验 */
#define SPEED_MEDIUM              140.0f  /* 130→140, NEAR→MED→SHARP梯度实验 */

/* 稳定直线巡航: 仅CENTER持续稳定时提速, 不改变底速 */
#define STRAIGHT_CRUISE_ENABLE              1
#define SPEED_STRAIGHT_CRUISE          258.0f  /* 252→258, ~2.4% */
#define STRAIGHT_CRUISE_CONFIRM_CYCLES     12U
#define STRAIGHT_CRUISE_MAX_ERROR_X10       5
#define SPEED_REACQUIRE           70.0f

/* 急弯分级速度 */
#define SPEED_SHARP_ENTRY         86.0f   /* 外侧单传感器(X2/X7单路) */
#define SPEED_SHARP_DEEP          88.0f   /* 外侧单传感器持续 */
#define SPEED_SHARP_ENTRY_DUAL    110.0f  /* 94→110, 提高慢轮下限 */
#define SPEED_SHARP_DEEP_DUAL     110.0f  /* 96→110, 消除ENTRY→DEEP降速 */

/* 急弯分级增益 */
#define GAIN_CENTER               1.0f
#define GAIN_NEAR_CENTER          1.0f
#define GAIN_MEDIUM               1.25f
#define GAIN_SHARP_ENTRY          1.4f
#define GAIN_SHARP_DEEP           1.5f

/* 急弯分级最大修正量 */
#define MAX_CORRECT_CENTER        25.0f
#define MAX_CORRECT_NEAR_CENTER   18.0f
#define MAX_CORRECT_MEDIUM        38.0f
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

/* MEDIUM退出恢复: 短暂提高加速斜率, 快速回到NEAR/CENTER速度 */
#define SLEW_UP_MEDIUM_RECOVERY          6.0f
#define MEDIUM_RECOVERY_BOOST_CYCLES       4U

#define REACQUIRE_MIN_CYCLES      4

#define EDGE_SENSOR_MASK          0xC3U   /* bit0(S0), bit1(S1), bit6(S6), bit7(S7) */

#define CORNER_DIAG_CONFIRM_CYCLES  3U
#define CORNER_DIAG_WINDOW_CYCLES   5U
#define CORNER_DIAG_WINDOW_MASK \
    ((uint8_t)((1U << CORNER_DIAG_WINDOW_CYCLES) - 1U))
#define CORNER_DIAG_BRIDGE_WINDOW_MASK 0x0FU
#define CORNER_DIAG_BRIDGE_MIN_HITS    2U
#define CORNER_DIAG_BRIDGE_MAX_AGE     1U
#define CORNER_DIAG_REARM_CYCLES   10U
#define CORNER_DIAG_WHITE_CONFIRM_CYCLES  3U
#define GRAY_CORNER_DIAG_SEQUENCE_TIMEOUT_CYCLES  2000U

/* CENTER后处理与SLEW历史同步: 置1使下周期SLEW从真实输出起点开始 */
#define GRAY_CENTER_SLEW_HISTORY_SYNC_ENABLE  0

/* MEDIUM退出同侧NEAR局部限幅: 限制回中阶段纠偏≤12, 减少越线动量 */
#define GRAY_MEDIUM_EXIT_NEAR_DAMP_ENABLE       1
#define MEDIUM_EXIT_NEAR_CORRECTION_MAX      12.0f

/* CENTER短时偏航制动: MEDIUM恢复链首次进入CENTER时反向微纠4周期 */
#define GRAY_MEDIUM_EXIT_CENTER_BRAKE_ENABLE       1
#define MEDIUM_EXIT_CENTER_BRAKE_CYCLES            4U
#define MEDIUM_EXIT_CENTER_BRAKE_CORRECTION        6.0f

/* 严重分区减轻时统一共同速度上升包络: SHARP/MEDIUM→轻区每周期最多+2mm/s */
#define GRAY_SEVERE_RECOVERY_SLEW_ENABLE       1
#define SEVERE_RECOVERY_COMMON_RISE_STEP      2.0f

/* 普通NEAR→CENTER轻阻尼: 反向3mm/s×2周期, 抑制小幅度过冲 */
#define GRAY_NORMAL_NEAR_CENTER_DAMP_ENABLE        1
#define NORMAL_NEAR_CENTER_DAMP_CORRECTION       3.0f
#define NORMAL_NEAR_CENTER_DAMP_CYCLES               2U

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

static uint16_t gray_sat_inc_u16(uint16_t value)
{
    return (value < 0xFFFFU) ? (uint16_t)(value + 1U) : value;
}

static uint8_t gray_popcount_u8(uint8_t value)
{
    uint8_t count = 0U;

    while (value != 0U) {
        count = (uint8_t)(count + (value & 1U));
        value >>= 1U;
    }
    return count;
}

static int8_t gray_corner_candidate_direction(uint8_t sensor_mask)
{
    uint8_t width;
    uint8_t expected_mask;

    if ((sensor_mask == 0x00U) || (sensor_mask == 0xFFU)) {
        return 0;
    }

    if (((sensor_mask & 0x01U) != 0U) && ((sensor_mask & 0x80U) == 0U)) {
        width = 0U;
        while ((width < 8U) && ((sensor_mask & (uint8_t)(1U << width)) != 0U)) {
            width++;
        }
        expected_mask = (uint8_t)((1U << width) - 1U);
        if ((width >= 4U) && (sensor_mask == expected_mask)) {
            return 1;
        }
    }

    if (((sensor_mask & 0x80U) != 0U) && ((sensor_mask & 0x01U) == 0U)) {
        width = 0U;
        while ((width < 8U) &&
               ((sensor_mask & (uint8_t)(0x80U >> width)) != 0U)) {
            width++;
        }
        expected_mask = (uint8_t)(0xFFU << (8U - width));
        if ((width >= 4U) && (sensor_mask == expected_mask)) {
            return -1;
        }
    }

    return 0;
}

static uint8_t gray_corner_latch(int8_t direction,
                                 uint8_t event_mask,
                                 uint8_t latch_reason)
{
    gray_corner_diag_latched = 1U;
    corner_latched = 1U;
    gray_corner_diag_event_count++;
    gray_corner_diag_last_event_mask = event_mask;
    gray_corner_diag_last_event_direction = direction;
    gray_corner_diag_armed = 0U;
    corner_candidate_direction = direction;
    corner_latch_reason = latch_reason;
    if (latch_reason == CORNER_LATCH_REASON_NORMAL_3_OF_5) {
        corner_normal_latch_count++;
    } else if (latch_reason == CORNER_LATCH_REASON_WHITE_BRIDGE) {
        corner_white_bridge_latch_count++;
    }
    return 1U;
}

static uint8_t gray_corner_diag_update(uint8_t sensor_mask, int32_t active_count)
{
    int8_t candidate_direction = gray_corner_candidate_direction(sensor_mask);
    uint8_t candidate;
    uint8_t previous_score_left = corner_candidate_score_left;
    uint8_t previous_score_right = corner_candidate_score_right;
    uint8_t bridge_hits_left;
    uint8_t bridge_hits_right;
    uint8_t normal_narrow = (((active_count >= 1) && (active_count <= 3) &&
                              ((sensor_mask & 0xC3U) == 0U) &&
                              ((sensor_mask & 0x18U) != 0U)) ? 1U : 0U);

    candidate = (candidate_direction != 0) ? 1U : 0U;

    gray_corner_diag_candidate = candidate;
    corner_candidate_left = (candidate_direction > 0) ? 1U : 0U;
    corner_candidate_right = (candidate_direction < 0) ? 1U : 0U;

    if (gray_corner_diag_latched == 0U) {
        if (gray_corner_diag_armed == 0U) {
            if (normal_narrow != 0U) {
                gray_corner_diag_rearm_cycles =
                    gray_sat_inc_u8(gray_corner_diag_rearm_cycles);
                if (gray_corner_diag_rearm_cycles >= CORNER_DIAG_REARM_CYCLES) {
                    gray_corner_diag_armed = 1U;
                    gray_corner_diag_rearm_cycles = 0U;
                }
            } else {
                gray_corner_diag_rearm_cycles = 0U;
            }
            gray_corner_diag_persist_cycles = 0U;
            corner_candidate_history_left = 0U;
            corner_candidate_history_right = 0U;
            corner_candidate_score_left = 0U;
            corner_candidate_score_right = 0U;
            corner_candidate_hits_left = 0U;
            corner_candidate_hits_right = 0U;
            corner_candidate_age = 0xFFU;
            corner_candidate_last_mask_left = 0U;
            corner_candidate_last_mask_right = 0U;
            corner_candidate_direction = 0;
            return 0U;
        }

        gray_corner_diag_rearm_cycles = 0U;
        if (candidate_direction > 0) {
            corner_candidate_last_mask_left = sensor_mask;
            corner_candidate_age = 0U;
        } else if (candidate_direction < 0) {
            corner_candidate_last_mask_right = sensor_mask;
            corner_candidate_age = 0U;
        } else if ((previous_score_left != 0U) || (previous_score_right != 0U)) {
            corner_candidate_age = gray_sat_inc_u8(corner_candidate_age);
        } else {
            corner_candidate_age = 0xFFU;
        }

        corner_candidate_history_left = (uint8_t)(
            ((corner_candidate_history_left << 1U) |
             ((candidate_direction > 0) ? 1U : 0U)) & CORNER_DIAG_WINDOW_MASK);
        corner_candidate_history_right = (uint8_t)(
            ((corner_candidate_history_right << 1U) |
             ((candidate_direction < 0) ? 1U : 0U)) & CORNER_DIAG_WINDOW_MASK);
        corner_candidate_score_left = gray_popcount_u8(corner_candidate_history_left);
        corner_candidate_score_right = gray_popcount_u8(corner_candidate_history_right);
        corner_candidate_hits_left = corner_candidate_score_left;
        corner_candidate_hits_right = corner_candidate_score_right;

        if ((corner_candidate_score_left >= CORNER_DIAG_CONFIRM_CYCLES) &&
            (corner_candidate_score_right == 0U)) {
            corner_candidate_direction = 1;
        } else if ((corner_candidate_score_right >= CORNER_DIAG_CONFIRM_CYCLES) &&
                   (corner_candidate_score_left == 0U)) {
            corner_candidate_direction = -1;
        } else {
            corner_candidate_direction = 0;
        }
        gray_corner_diag_persist_cycles =
            (corner_candidate_score_left > corner_candidate_score_right) ?
            corner_candidate_score_left : corner_candidate_score_right;

        if (corner_candidate_direction != 0) {
            return gray_corner_latch(corner_candidate_direction,
                                     sensor_mask,
                                     CORNER_LATCH_REASON_NORMAL_3_OF_5);
        }

        bridge_hits_left = gray_popcount_u8(
            (uint8_t)(corner_candidate_history_left & CORNER_DIAG_BRIDGE_WINDOW_MASK));
        bridge_hits_right = gray_popcount_u8(
            (uint8_t)(corner_candidate_history_right & CORNER_DIAG_BRIDGE_WINDOW_MASK));
        if ((sensor_mask == 0x00U) && (Flag_Stop == 0U) &&
            (corner_candidate_age <= CORNER_DIAG_BRIDGE_MAX_AGE)) {
            if ((bridge_hits_left >= CORNER_DIAG_BRIDGE_MIN_HITS) &&
                (bridge_hits_right == 0U)) {
                return gray_corner_latch(1,
                                         corner_candidate_last_mask_left,
                                         CORNER_LATCH_REASON_WHITE_BRIDGE);
            }
            if ((bridge_hits_right >= CORNER_DIAG_BRIDGE_MIN_HITS) &&
                (bridge_hits_left == 0U)) {
                return gray_corner_latch(-1,
                                         corner_candidate_last_mask_right,
                                         CORNER_LATCH_REASON_WHITE_BRIDGE);
            }
            if ((bridge_hits_left != 0U) || (bridge_hits_right != 0U)) {
                corner_candidate_reject_count++;
            }
        }

        if ((candidate == 0U) &&
            ((previous_score_left != 0U) || (previous_score_right != 0U)) &&
            (corner_candidate_score_left == 0U) &&
            (corner_candidate_score_right == 0U)) {
            gray_corner_diag_cancel_count++;
        }
        return 0U;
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
            corner_latched = 0U;
            corner_latch_reason = CORNER_LATCH_REASON_NONE;
            gray_corner_diag_persist_cycles = 0U;
            gray_corner_diag_rearm_cycles = 0U;
            corner_candidate_direction = 0;
            gray_corner_diag_armed = 1U;
            corner_candidate_history_left = 0U;
            corner_candidate_history_right = 0U;
            corner_candidate_score_left = 0U;
            corner_candidate_score_right = 0U;
            corner_candidate_hits_left = 0U;
            corner_candidate_hits_right = 0U;
            corner_candidate_age = 0xFFU;
            corner_candidate_last_mask_left = 0U;
            corner_candidate_last_mask_right = 0U;
        }
    } else {
        gray_corner_diag_rearm_cycles = 0U;
    }
    return 0U;
}

static void gray_corner_sequence_diag_update(uint8_t sensor_mask, uint8_t event_started)
{
    if (event_started != 0U) {
        gray_corner_diag_sequence_active      = 1U;
        gray_corner_diag_cycles_since_event   = 0U;
        gray_corner_diag_last_nonwhite_mask   = sensor_mask;
        gray_corner_diag_white_streak         = 0U;
        gray_corner_diag_white_captured       = 0U;
        gray_corner_diag_first_white_cycles   = 0U;
        gray_corner_diag_white_confirm_cycles = 0U;
        gray_corner_diag_pre_white_mask       = 0U;
        return;
    }

    if (gray_corner_diag_sequence_active == 0U) {
        return;
    }

    gray_corner_diag_cycles_since_event =
        gray_sat_inc_u16(gray_corner_diag_cycles_since_event);

    if ((sensor_mask != 0x00U) && (sensor_mask != 0xFFU)) {
        gray_corner_diag_last_nonwhite_mask = sensor_mask;
    }

    if (sensor_mask == 0x00U) {
        if (gray_corner_diag_white_streak == 0U) {
            gray_corner_diag_first_white_cycles =
                gray_corner_diag_cycles_since_event;
            gray_corner_diag_pre_white_mask =
                gray_corner_diag_last_nonwhite_mask;
        }
        gray_corner_diag_white_streak =
            gray_sat_inc_u8(gray_corner_diag_white_streak);
        if (gray_corner_diag_white_streak >= CORNER_DIAG_WHITE_CONFIRM_CYCLES) {
            gray_corner_diag_white_captured = 1U;
            gray_corner_diag_white_confirm_cycles =
                gray_corner_diag_cycles_since_event;
            gray_corner_diag_white_capture_count++;
            gray_corner_diag_sequence_active = 0U;
        }
    } else {
        gray_corner_diag_white_streak = 0U;
    }

    if ((gray_corner_diag_sequence_active != 0U) &&
        (gray_corner_diag_cycles_since_event > GRAY_CORNER_DIAG_SEQUENCE_TIMEOUT_CYCLES)) {
        gray_corner_diag_sequence_active = 0U;
        gray_corner_diag_sequence_timeout_count++;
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
    corner_candidate_direction = 0;
    prev_left_cmd    = 0.0f;
    prev_right_cmd   = 0.0f;
    gray_corner_diag_candidate       = 0U;
    gray_corner_diag_persist_cycles  = 0U;
    gray_corner_diag_latched         = 0U;
    gray_corner_diag_rearm_cycles    = 0U;
    gray_corner_diag_event_count     = 0U;
    gray_corner_diag_cancel_count    = 0U;
    gray_corner_diag_last_event_mask = 0U;
    gray_corner_diag_last_event_direction = 0;
    gray_corner_diag_armed = 0U;
    corner_candidate_history_left = 0U;
    corner_candidate_history_right = 0U;
    corner_candidate_score_left = 0U;
    corner_candidate_score_right = 0U;
    corner_candidate_hits_left = 0U;
    corner_candidate_hits_right = 0U;
    corner_candidate_age = 0xFFU;
    corner_candidate_last_mask_left = 0U;
    corner_candidate_last_mask_right = 0U;
    gray_mask_raw = 0U;
    gray_mask_normalized = 0U;
    corner_candidate_left = 0U;
    corner_candidate_right = 0U;
    corner_latched = 0U;
    corner_latch_reason = CORNER_LATCH_REASON_NONE;
    corner_normal_latch_count = 0U;
    corner_white_bridge_latch_count = 0U;
    corner_candidate_reject_count = 0U;
    line_lost_count = 0U;
    gray_corner_diag_sequence_active        = 0U;
    gray_corner_diag_cycles_since_event     = 0U;
    gray_corner_diag_last_nonwhite_mask     = 0U;
    gray_corner_diag_white_streak           = 0U;
    gray_corner_diag_white_captured         = 0U;
    gray_corner_diag_first_white_cycles     = 0U;
    gray_corner_diag_white_confirm_cycles   = 0U;
    gray_corner_diag_pre_white_mask         = 0U;
    gray_corner_diag_white_capture_count    = 0U;
    gray_corner_diag_sequence_timeout_count = 0U;
}

static uint8_t post_turn_recovery = 0U;
static uint8_t post_turn_center_cnt = 0U;
static uint16_t post_turn_recovery_cycles = 0U;

void Gray8_EnterReacquire(void)
{
    gray_reacquire_cycles  = 0;
    curve_downgrade_cnt    = 0;
    gray_clear_outputs();
    gray_curve_state = 1;
    /* 弯后回中稳定窗口: REACQUIRE后限制CENTER速度, 防止刚压线就全速冲过中心 */
    post_turn_recovery = 1U;
    post_turn_center_cnt = 0U;
    post_turn_recovery_cycles = 0U;
}

void Gray8_CornerResetAfterTurn(void)
{
    gray_corner_diag_candidate = 0U;
    gray_corner_diag_persist_cycles = 0U;
    gray_corner_diag_latched = 0U;
    gray_corner_diag_rearm_cycles = 0U;
    gray_corner_diag_armed = 0U;
    corner_candidate_history_left = 0U;
    corner_candidate_history_right = 0U;
    corner_candidate_score_left = 0U;
    corner_candidate_score_right = 0U;
    corner_candidate_hits_left = 0U;
    corner_candidate_hits_right = 0U;
    corner_candidate_age = 0xFFU;
    corner_candidate_last_mask_left = 0U;
    corner_candidate_last_mask_right = 0U;
    corner_candidate_left = 0U;
    corner_candidate_right = 0U;
    corner_latched = 0U;
    corner_latch_reason = CORNER_LATCH_REASON_NONE;
    gray_corner_diag_sequence_active = 0U;
    gray_corner_diag_white_streak = 0U;
    gray_corner_diag_white_captured = 0U;
    corner_candidate_direction = 0;
}

uint8_t Gray8_PostTurnIsCentered(void)
{
    return (((gray_active_count >= 1) && (gray_active_count <= 3) &&
             ((gray_track_sensor_mask & 0xC3U) == 0U) &&
             ((gray_track_sensor_mask & 0x18U) != 0U)) ? 1U : 0U);
}

void Gray8_GetPostTurnAlignCommands(float base_speed,
                                    float *left_cmd,
                                    float *right_cmd)
{
    float correction;
    float max_correction = GRAY_SAFE_MAX_CORRECT;
    int16_t error_x10;

    if ((left_cmd == 0) || (right_cmd == 0) || (gray_active_count <= 0)) {
        return;
    }

    error_x10 = (int16_t)(gray_weighted_sum * 10 / gray_active_count);
    correction = GRAY_CORRECTION_POLARITY * GRAY_KP * (float)error_x10 / 10.0f;
    if (correction > max_correction) correction = max_correction;
    if (correction < -max_correction) correction = -max_correction;
#if GRAY_TEMP_MECH_COMP_ENABLE
    if (correction < -0.5f) {
        correction *= GRAY_LEFT_TURN_GAIN;
        if (correction < -max_correction) correction = -max_correction;
    }
#endif

    /* 实车映射: *left_cmd→MotorB→右轮, *right_cmd→MotorA→左轮。
     * correction>0(X8侧): 右轮减速/左轮快速 → 车头右转靠线;
     * correction<0(X1侧): 左轮减速/右轮快速 → 车头左转靠线。 */
    if (correction >= 0.0f) {
        *right_cmd = base_speed;
        *left_cmd  = base_speed - correction;
    } else {
        *right_cmd = base_speed + correction;
        *left_cmd  = base_speed;
    }
    if (*left_cmd < 0.0f) *left_cmd = 0.0f;
    if (*right_cmd < 0.0f) *right_cmd = 0.0f;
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
static uint8_t  med_recovery_active = 0U;
static uint8_t  med_recovery_remaining = 0U;

#if GRAY_MEDIUM_EXIT_NEAR_DAMP_ENABLE
static uint8_t med_exit_damp_active = 0U;
static int8_t  med_exit_side = 0;
#endif

#if GRAY_MEDIUM_EXIT_CENTER_BRAKE_ENABLE
static uint8_t  center_brake_active = 0U;
static uint8_t  center_brake_cycle = 0U;
static int8_t   center_brake_side = 0;
static float    center_brake_entry_common = 0.0f;
#endif

#if GRAY_SEVERE_RECOVERY_SLEW_ENABLE
static uint8_t  near_ramp_active = 0U;
static float    near_ramp_common = 0.0f;
#endif

#if GRAY_NORMAL_NEAR_CENTER_DAMP_ENABLE
static uint8_t  ord_damp_active = 0U;
static uint8_t  ord_damp_cycle = 0U;
static int8_t   ord_damp_side = 0;
static float    ord_damp_entry_common = 0.0f;
static uint8_t  ord_damp_need_requalify = 0U;  /* 需经NEAR才能重触发 */
#endif

static void gray_slew_limit(float raw_l, float raw_r, uint8_t is_sharp)
{
    float slew_down = is_sharp ? SLEW_DOWN_SHARP : SLEW_DOWN_NORMAL;
    float slew_up   = is_sharp ? SLEW_UP_SHARP   : SLEW_UP_NORMAL;
    /* MEDIUM退出恢复: 临时提高加速斜率, 快速回到NEAR/CENTER速度 */
    if (med_recovery_active != 0U && is_sharp == 0U) {
        slew_up = SLEW_UP_MEDIUM_RECOVERY;
    }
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
    uint8_t raw_mask = 0;
    uint8_t first_active = 0xFF;
    uint8_t last_active  = 0;
    uint8_t edge_active  = 0;
    uint8_t target_curve;
    uint8_t subzone;
    uint8_t is_sharp_slew = 0;
    uint8_t i;
    uint8_t corner_event_started;

    /*--- 检测 Flag_Stop 启动边沿 ---*/
    if (prev_flag_stop && !Flag_Stop) {
        Gray8_EnterReacquire();
    }
    prev_flag_stop = Flag_Stop;

    /*--- 读取灰度 ---*/
    Gray8_ReadAll(buf);

    /*--- 计算加权位置 ---*/
    for (i = 0; i < 8; i++) {
        if (buf[i] != 0U) {
            raw_mask |= (uint8_t)(1U << i);
        }
        if (gray_line[i]) {
            weighted_sum += gray_weights[i];
            active_count++;
            sensor_mask |= (1U << i);
            if (first_active == 0xFF) first_active = i;
            last_active = i;
        }
    }

    gray_active_count       = active_count;
    gray_mask_raw           = raw_mask;
    gray_mask_normalized    = sensor_mask;
    gray_weighted_sum       = weighted_sum;
    gray_track_sensor_mask  = sensor_mask;
    gray_track_first_active = first_active;
    gray_track_last_active  = last_active;
    gray_track_active_span  = (first_active == 0xFF) ? 0 : (uint8_t)(last_active - first_active + 1);

    corner_event_started = gray_corner_diag_update(sensor_mask, active_count);
    gray_corner_sequence_diag_update(sensor_mask, corner_event_started);

    /* 角点锁存后立即结束本周期灰度循迹, 交由ISR层原子锁存方向和ADVANCE命令。
     * 禁止普通循迹以角点mask运行纠偏, 也禁止LINE_LOST覆盖。 */
    if (corner_event_started != 0U) {
        gray_clear_outputs();
        gray_curve_state = 1U;
        gray_line_lost = 0U;
        return;
    }

    /* 主动角点窗口只保留灰度采样/诊断，不运行普通误差、SHARP、补偿和斜坡。 */
    if ((corner_state == CORNER_STATE_ADVANCE) ||
        (corner_state == CORNER_STATE_TURN_FAST) ||
        (corner_state == CORNER_STATE_TURN_SLOW) ||
        (corner_state == CORNER_STATE_POST_REACQUIRE) ||
        (corner_state == CORNER_STATE_REACQUIRE_FAILED) ||
        (corner_state == CORNER_STATE_ABORT_STOP)) {
        gray_clear_outputs();
        if (Flag_Stop != 0U) {
            gray_curve_state = 0U;
            gray_line_lost = 0U;
        } else if (active_count == 8) {
            gray_curve_state = 6U;
            gray_line_lost = 2U;
        } else if (active_count == 0) {
            gray_curve_state = 5U;
            /* Active corner white is expected and is not normal LINE_LOST. */
            gray_line_lost = 0U;
        } else {
            gray_line_lost = 0U;
        }
        return;
    }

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
        line_lost_count++;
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

    /* 传感器抽象帧: 每完整8路扫描后更新, 旧控制路径不变 */
    {
        uint8_t ch;
        for (ch = 0; ch < 8; ch++) {
            sensor_frame.raw[ch] = gray_line[ch];
        }
        sensor_frame.channel_count = 8U;
        sensor_frame.active_count  = (uint8_t)active_count;
        sensor_frame.valid         = (active_count > 0) ? 1U : 0U;
        sensor_frame.error_x10     = error_x10;
        sensor_frame.legacy_error  = gray_line_error;
        sensor_frame.sample_seq    = ++sample_seq_counter;
    }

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

    /* CENTER退出迟滞: 连续NEAR不足5采样(25ms)时保持CENTER */
    {
        static uint8_t center_exit_cnt = 0U;
        if (subzone == 0U) {
            center_exit_cnt = 0U;
        } else if (subzone == 1U) {
            if (center_exit_cnt < 5U) {
                center_exit_cnt++;
                subzone = 0U;  /* 保持CENTER, 延迟切换到NEAR */
            }
            /* cnt>=5: subzone保持1(NEAR), 正常退出 */
        } else {
            /* MEDIUM/SHARP: 立即响应 */
            center_exit_cnt = 0U;
        }
    }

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
            {
                uint8_t is_dual = (gray_active_count == 2 &&
                                   gray_track_active_span == 2) ? 1U : 0U;
                if (gray_sharp_stage >= 2) {
                    /* SHARP_DEEP */
                    dyn_base    = is_dual ? SPEED_SHARP_DEEP_DUAL : SPEED_SHARP_DEEP;
                    gain_scale  = GAIN_SHARP_DEEP;
                    max_correct = MAX_CORRECT_SHARP_DEEP;
                    inner_min   = CURVE_INNER_MIN_DEEP;
                } else {
                    /* SHARP_ENTRY */
                    dyn_base    = is_dual ? SPEED_SHARP_ENTRY_DUAL : SPEED_SHARP_ENTRY;
                    gain_scale  = GAIN_SHARP_ENTRY;
                    max_correct = MAX_CORRECT_SHARP_ENTRY;
                    inner_min   = CURVE_INNER_MIN_ENTRY;
                }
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

#if GRAY_MEDIUM_EXIT_CENTER_BRAKE_ENABLE
    /* CENTER制动: 限制共同速度不高于进入CENTER前的水平 */
    if (center_brake_active != 0U && subzone == 0U) {
        if (dyn_base > center_brake_entry_common)
            dyn_base = center_brake_entry_common;
    }
#endif

#if GRAY_NORMAL_NEAR_CENTER_DAMP_ENABLE
    /* 普通NEAR→CENTER轻阻尼: 保持进入速度, 最多2周期 */
    {
        static uint8_t prev_subzone_ord = 0U;
        int8_t cur_side_ord = (error_x10 > 0) ? 1 : ((error_x10 < 0) ? -1 : 0);
        /* 重触发资格: 必须经过NEAR */
        if (subzone == 1U) ord_damp_need_requalify = 0U;
        /* 触发: 普通NEAR→CENTER, 非MEDIUM恢复链 */
        if (prev_subzone_ord == 1U && subzone == 0U &&
            ord_damp_need_requalify == 0U &&
            med_exit_damp_active == 0U && center_brake_active == 0U &&
            ord_damp_active == 0U && cur_side_ord != 0) {
            ord_damp_active = 1U;
            ord_damp_cycle = 0U;
            ord_damp_side = cur_side_ord;
            ord_damp_entry_common = 0.5f * (gray_track_left_cmd + gray_track_right_cmd);
            ord_damp_need_requalify = 1U;
        }
        /* 激活期间限速 */
        if (ord_damp_active != 0U && subzone == 0U) {
            if (dyn_base > ord_damp_entry_common)
                dyn_base = ord_damp_entry_common;
        }
        prev_subzone_ord = subzone;
    }
#endif

#if GRAY_SEVERE_RECOVERY_SLEW_ENABLE
    /* 严重分区减轻时统一共同速度上升包络: SHARP/MEDIUM→轻区每周期最多+2 */
    {
        static uint8_t prev_subzone_ramp = 0U;
        float entry_common = 0.5f * (gray_track_left_cmd + gray_track_right_cmd);
        /* 激活: 分区严重程度下降(SHARP→MEDIUM, SHARP→NEAR, MEDIUM→NEAR) */
        if (subzone < prev_subzone_ramp && subzone > 0U &&
            near_ramp_active == 0U && corner_state == CORNER_STATE_IDLE) {
            near_ramp_active = 1U;
            near_ramp_common = entry_common;
            /* 初值不低于当前分区基础速度, 防止从极低速起步 */
            if (subzone == 1U && near_ramp_common < (float)SPEED_MEDIUM)
                near_ramp_common = (float)SPEED_MEDIUM;
            else if (subzone == 2U && near_ramp_common < (float)SPEED_SHARP_ENTRY)
                near_ramp_common = (float)SPEED_SHARP_ENTRY;
        }
        /* 更新或清除 */
        if (near_ramp_active != 0U) {
            if (subzone > 0U && corner_state == CORNER_STATE_IDLE &&
                edge_active == 0U && gray_line_lost == 0U &&
                !(gray_corner_diag_candidate || corner_candidate_left || corner_candidate_right) &&
                post_turn_recovery == 0U) {
                float desired = (float)((subzone == 1U) ? SPEED_NEAR_CENTER :
                                       (subzone == 2U) ? SPEED_MEDIUM : SPEED_SHARP_ENTRY);
                /* 只限制上升, 下降立即生效 */
                if (near_ramp_common < desired)
                    near_ramp_common += SEVERE_RECOVERY_COMMON_RISE_STEP;
                else
                    near_ramp_common = desired;
                if (dyn_base > near_ramp_common)
                    dyn_base = near_ramp_common;
            } else {
                near_ramp_active = 0U;
            }
        }
        prev_subzone_ramp = subzone;
    }
#endif

    /* 弯后回中稳定窗口: CENTER限速至NEAR级别, 防刚压线全速冲过中心 */
    if (post_turn_recovery != 0U && corner_state == CORNER_STATE_IDLE) {
        post_turn_recovery_cycles++;
        if (subzone == 0) {
            post_turn_center_cnt++;
            if (post_turn_center_cnt >= 4U) {
                post_turn_recovery = 0U;
            } else {
                dyn_base = SPEED_NEAR_CENTER;  /* 限速 */
            }
        } else {
            post_turn_center_cnt = 0U;
        }
        if (post_turn_recovery_cycles >= 40U) {  /* 200ms超时 */
            post_turn_recovery = 0U;
        }
    }

#if STRAIGHT_CRUISE_ENABLE
    /* 稳定直线巡航: CENTER连续稳定12周期后提速至220mm/s */
    {
        static uint8_t cruise_stable = 0U;
        uint8_t cruise_ok = (subzone == 0U) &&                         /* CENTER */
            (edge_active == 0U) &&                                      /* 无边沿 */
            (abs_error <= STRAIGHT_CRUISE_MAX_ERROR_X10) &&             /* 误差小 */
            (active_count >= 1U) && (active_count <= 4U) &&             /* 有效窄线 */
            (corner_state == CORNER_STATE_IDLE) &&                      /* 非角点 */
            (gray_line_lost == 0U) &&                                   /* 未丢线 */
            (gray_corner_diag_candidate == 0U) &&                       /* 无角点候选 */
            (corner_candidate_left == 0U) &&
            (corner_candidate_right == 0U) &&
            (post_turn_recovery == 0U) ? 1U : 0U;                      /* 非弯后恢复 */
        if (cruise_ok != 0U) {
            cruise_stable++;
            if (cruise_stable >= STRAIGHT_CRUISE_CONFIRM_CYCLES) {
                dyn_base = SPEED_STRAIGHT_CRUISE;
                if (gray_straight_cruise_active == 0U) {
                    gray_straight_cruise_active = 1U;
                    gray_straight_cruise_entry_count++;
                }
                gray_straight_cruise_stable_cycles = cruise_stable;
            }
        } else {
            if (gray_straight_cruise_active != 0U) {
                gray_straight_cruise_active = 0U;
                gray_straight_cruise_exit_count++;
            }
            cruise_stable = 0U;
            gray_straight_cruise_stable_cycles = 0U;
        }
    }
#endif

    gray_dynamic_base_speed    = dyn_base;
    gray_correction_gain_scale = gain_scale;

    /* 抗毛刺: 对连续误差做轻度指数滤波(75%当前+25%历史, ~5ms延迟) */
    {
        static int16_t filtered_error_x10 = 0;
        static uint8_t filter_inited = 0U;
        if (filter_inited == 0U || corner_state != CORNER_STATE_IDLE) {
            filtered_error_x10 = error_x10;
            filter_inited = 1U;
        } else {
            filtered_error_x10 = (int16_t)((3 * (int32_t)error_x10 +
                                            1 * (int32_t)filtered_error_x10 + 2) / 4);
        }
        error_x10 = filtered_error_x10;
    }

    /*--- PD控制: P项 + D项阻尼 ---*/
    correction = GRAY_CORRECTION_POLARITY * gain_scale * GRAY_KP_TRACK * (float)error_x10 / 10.0f;
    {
        static float prev_line_error = 0.0f;
        static uint8_t dterm_inited = 0U;
        float line_error_now = (float)error_x10 / 10.0f;
        float error_delta;
        float d_term;
#define GRAY_KD_TRACK  3.5f  /* 3.0→3.3, KD单变量实验 */
#define GRAY_KD_MAX    10.0f
        if (dterm_inited == 0U || corner_state != CORNER_STATE_IDLE) {
            prev_line_error = line_error_now;
            dterm_inited = 1U;
        } else {
            error_delta = line_error_now - prev_line_error;
            if (error_delta > 5.0f) error_delta = 5.0f;
            if (error_delta < -5.0f) error_delta = -5.0f;
            d_term = GRAY_KD_TRACK * error_delta;
            if (d_term > GRAY_KD_MAX) d_term = GRAY_KD_MAX;
            if (d_term < -GRAY_KD_MAX) d_term = -GRAY_KD_MAX;
            /* CENTER时P已归零, 抑制D尖峰避免短暂延续旧方向 */
            if (subzone != 0U) {
                correction += d_term;
            }
            prev_line_error = line_error_now;
        }
    }
    if (correction >  max_correct) correction =  max_correct;
    if (correction < -max_correct) correction = -max_correct;

#if GRAY_MEDIUM_EXIT_CENTER_BRAKE_ENABLE
    /* CENTER制动: 反向微纠偏, 与原MEDIUM方向相反 */
    if (center_brake_active != 0U && subzone == 0U) {
        correction = (float)(-(int32_t)center_brake_side) *
                     MEDIUM_EXIT_CENTER_BRAKE_CORRECTION;
        center_brake_cycle++;
        if (center_brake_cycle >= MEDIUM_EXIT_CENTER_BRAKE_CYCLES ||
            corner_state != CORNER_STATE_IDLE || edge_active != 0U ||
            gray_line_lost != 0U ||
            (gray_corner_diag_candidate || corner_candidate_left || corner_candidate_right)) {
            center_brake_active = 0U;
        }
    }
#endif

#if GRAY_NORMAL_NEAR_CENTER_DAMP_ENABLE
    /* 普通NEAR→CENTER轻阻尼: 反向3mm/s×2周期 */
    if (ord_damp_active != 0U && subzone == 0U) {
        correction = (float)(-(int32_t)ord_damp_side) *
                     NORMAL_NEAR_CENTER_DAMP_CORRECTION;
        ord_damp_cycle++;
        if (ord_damp_cycle >= NORMAL_NEAR_CENTER_DAMP_CYCLES ||
            corner_state != CORNER_STATE_IDLE || edge_active != 0U ||
            gray_line_lost != 0U ||
            (gray_corner_diag_candidate || corner_candidate_left || corner_candidate_right)) {
            ord_damp_active = 0U;
        }
    }
    /* 复位: 离开CENTER、STOP、丢线、REACQUIRE */
    if (ord_damp_active != 0U && (subzone != 0U || corner_state != CORNER_STATE_IDLE ||
        gray_line_lost != 0U || post_turn_recovery != 0U)) {
        ord_damp_active = 0U;
    }
#endif

    /* 回中趋势阻尼: abs(error)非增大3周期→纠偏×80%(2周期软化进入) */
    {
        static float prev_abs_err_damp = 0.0f;
        static uint8_t damp_active = 0U;
        static uint8_t damp_confirm_cnt = 0U;
        static uint8_t damp_ramp = 0U;
        float line_err = (float)error_x10 / 10.0f;
        float abs_err = (line_err >= 0.0f) ? line_err : -line_err;
        uint8_t not_worsening = (abs_err <= prev_abs_err_damp) ? 1U : 0U;
        if (not_worsening && abs_err >= 3.0f) {
            damp_confirm_cnt++;
            if (damp_confirm_cnt >= 3U && damp_active == 0U) {
                damp_active = 1U;
                damp_ramp = 1U;  /* 首周期90%, 次周期起80% */
            }
        } else if (abs_err > prev_abs_err_damp) {
            /* 偏差重新扩大: 立即退出阻尼, 恢复100% */
            damp_active = 0U;
            damp_confirm_cnt = 0U;
            damp_ramp = 0U;
        }
        if (damp_active != 0U && abs_err >= 3.0f) {
            uint8_t ratio = (damp_ramp == 1U) ? 90U : 80U;
            if (damp_ramp == 1U) damp_ramp = 0U;
            correction = (float)((int32_t)(correction * (float)ratio + 0.5f)) / 100.0f;
        }
        prev_abs_err_damp = abs_err;
    }

#if GRAY_MEDIUM_EXIT_NEAR_DAMP_ENABLE
    /* MEDIUM退出同侧NEAR局部限幅: 限制回中阶段的持续转向, 减少越线动量 */
    {
        static uint8_t prev_subzone_med = 0U;
        int8_t cur_side = (error_x10 > 0) ? 1 : ((error_x10 < 0) ? -1 : 0);
        /* 进入: MEDIUM→同侧NEAR */
        if (prev_subzone_med == 2U && subzone == 1U && cur_side != 0 &&
            med_exit_damp_active == 0U) {
            med_exit_damp_active = 1U;
            med_exit_side = cur_side;
        }
        /* 退出: CENTER, 换侧, MEDIUM/SHARP, 角点, 丢线, 边沿, REACQUIRE */
        if (subzone == 0U || cur_side != med_exit_side ||
            subzone >= 2U || edge_active != 0U ||
            corner_state != CORNER_STATE_IDLE || gray_line_lost != 0U ||
            (gray_corner_diag_candidate || corner_candidate_left || corner_candidate_right) ||
            post_turn_recovery != 0U) {
#if GRAY_MEDIUM_EXIT_CENTER_BRAKE_ENABLE
            /* 从MEDIUM恢复链首次进入CENTER: 启动反向微纠制动 */
            if (subzone == 0U && med_exit_damp_active != 0U && center_brake_active == 0U) {
                center_brake_active = 1U;
                center_brake_cycle = 0U;
                center_brake_side = med_exit_side;
                center_brake_entry_common = 0.5f * (gray_track_left_cmd + gray_track_right_cmd);
            }
#endif
            med_exit_damp_active = 0U;
        }
        if (med_exit_damp_active != 0U) {
            if (correction > MEDIUM_EXIT_NEAR_CORRECTION_MAX)
                correction = MEDIUM_EXIT_NEAR_CORRECTION_MAX;
            else if (correction < -MEDIUM_EXIT_NEAR_CORRECTION_MAX)
                correction = -MEDIUM_EXIT_NEAR_CORRECTION_MAX;
        }
        prev_subzone_med = subzone;
    }
#endif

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

#if SUB20_PROFILE
    /* TRACK统一110%缩放: 等比例放大左右轮目标, 保持原转弯曲率 */
    left_speed  = (float)((int32_t)(left_speed  * 110.0f + 0.5f)) / 100.0f;
    right_speed = (float)((int32_t)(right_speed * 110.0f + 0.5f)) / 100.0f;
#endif

#if SUB20_PROFILE
#define TRACK_STRAIGHT_CRUISE_ENABLE 0
#if TRACK_STRAIGHT_CRUISE_ENABLE
static uint8_t cruise_active = 0U;
static int8_t  cruise_near_dir = 0;
static uint8_t cruise_near_count = 0U;
#endif
#define TRACK_RETURN_DAMP_ENABLE 0
#if TRACK_RETURN_DAMP_ENABLE
static uint8_t return_damp_active = 0U;
static int8_t  return_origin_side = 0;
static uint8_t return_damp_prev_subzone = 0xFFU;
static int8_t  return_damp_prev_side = 0;
#endif
    /* SUB20 CENTER_BOOST: 连续8周期精确CENTER后提升至~251mm/s */
    {
        static uint8_t center_stable = 0U;
        uint8_t was_boosted = (center_stable >= 8U) ? 1U : 0U;

        if (subzone == 0) {
            if (center_stable < 8U) center_stable++;
            if (center_stable >= 8U) {
                float boosted_l = (float)((int32_t)(left_speed  * 225 + 100)) / 200.0f;
                float boosted_r = (float)((int32_t)(right_speed * 225 + 100)) / 200.0f;
#if TRACK_STRAIGHT_CRUISE_ENABLE
                cruise_active = 1U;
                cruise_near_dir = 0;
                cruise_near_count = 0U;
#endif
                left_speed  = boosted_l;
                right_speed = boosted_r;
            }
        } else {
            center_stable = 0U;
        }

#if TRACK_STRAIGHT_CRUISE_ENABLE
        /* 巡航状态下短暂NEAR: 外轮保持BOOST基速, 内轮最多降16 */
        if (cruise_active != 0U) {
            if (subzone >= 2 || edge_active || active_count == 0 ||
                (corner_candidate_left || corner_candidate_right ||
                 gray_corner_diag_candidate) || corner_state != CORNER_STATE_IDLE) {
                cruise_active = 0U;
            } else if (subzone == 1 && was_boosted == 0U) {
                /* NEAR: 使用BOOST基速+微差速 */
                float cruise_outer, cruise_inner, cruise_delta, raw_delta;
                int8_t dir;
                if (left_speed > right_speed) {
                    cruise_outer = left_speed; cruise_inner = right_speed; dir = 1;
                } else {
                    cruise_outer = right_speed; cruise_inner = left_speed; dir = -1;
                }
                raw_delta = cruise_outer - cruise_inner;
                cruise_delta = (raw_delta > 16.0f) ? 16.0f : raw_delta;
                /* 外轮提升至BOOST水平(~251) */
                cruise_outer = (float)((int32_t)(cruise_outer * 225 + 100)) / 200.0f;
                cruise_inner = cruise_outer - cruise_delta;
                if (left_speed > right_speed) {
                    left_speed = cruise_outer; right_speed = cruise_inner;
                } else {
                    left_speed = cruise_inner; right_speed = cruise_outer;
                }
                /* NEAR同方向计数 */
                if (dir == cruise_near_dir) {
                    cruise_near_count++;
                } else {
                    cruise_near_dir = dir;
                    cruise_near_count = 1U;
                }
                if (cruise_near_count >= 20U) {
                    cruise_active = 0U;
                }
            } else if (subzone == 0) {
                cruise_near_count = 0U;
            }
        }
#endif
    }
#endif

#if SUB20_PROFILE
    /* SUB20 MEDIUM阻尼: 差速×75%, 外轮不变, 内轮抬高 (巡航时跳过) */
    if (subzone == 2) {
        float outer, inner, delta;
        if (left_speed > right_speed) {
            outer = left_speed; inner = right_speed;
        } else {
            outer = right_speed; inner = left_speed;
        }
        delta = outer - inner;
        delta = (float)((int32_t)(delta * 75.0f + 0.5f)) / 100.0f;
        inner = outer - delta;
        if (left_speed > right_speed) {
            left_speed = outer; right_speed = inner;
        } else {
            left_speed = inner; right_speed = outer;
        }
    }
    /* SUB20 NEAR阻尼: 差速×85%, 外轮不变, 内轮抬高 */
    if (subzone == 1) {
        float outer, inner, delta;
        if (left_speed > right_speed) {
            outer = left_speed; inner = right_speed;
        } else {
            outer = right_speed; inner = left_speed;
        }
        delta = outer - inner;
        delta = (float)((int32_t)(delta * 85.0f + 0.5f)) / 100.0f;
        inner = outer - delta;
        if (left_speed > right_speed) {
            left_speed = outer; right_speed = inner;
        } else {
            left_speed = inner; right_speed = outer;
        }
    }
#endif

#if SUB20_PROFILE && TRACK_RETURN_DAMP_ENABLE
    /* E4回中阻尼: MEDIUM→同侧NEAR时激活, 差速上限12, 制动横摆 */
    {
        static uint8_t rda_center_cnt = 0U;
        int8_t cur_side;
        if (error_x10 > 0) cur_side = 1;
        else if (error_x10 < 0) cur_side = -1;
        else cur_side = 0;

        /* 非TRACK或紧急状态立即退出 */
        if (subzone >= 2 || active_count == 0 || edge_active ||
            (corner_candidate_left || corner_candidate_right ||
             gray_corner_diag_candidate) || corner_state != CORNER_STATE_IDLE) {
            return_damp_active = 0U;
            rda_center_cnt = 0U;
        }
        /* 进入: 上一周期MEDIUM → 当前NEAR, 同侧 */
        else if (return_damp_active == 0U &&
                 return_damp_prev_subzone == 2U && subzone == 1U &&
                 cur_side == return_damp_prev_side && cur_side != 0) {
            return_damp_active = 1U;
            return_origin_side = cur_side;
            rda_center_cnt = 0U;
        }
        /* 跨中心到相反侧NEAR: 退出阻尼, 恢复正确方向+巡航上限28制动 */
        else if (return_damp_active != 0U && subzone == 1U &&
                 cur_side != 0 && cur_side != return_origin_side) {
            return_damp_active = 0U;
            rda_center_cnt = 0U;
        }
        /* CENTER×8清除 */
        else if (return_damp_active != 0U && subzone == 0U) {
            rda_center_cnt++;
            if (rda_center_cnt >= 8U) {
                return_damp_active = 0U;
                rda_center_cnt = 0U;
            }
        }

        /* 回中阻尼生效: 同侧NEAR状态下限制差速≤12(仅同侧) */
        if (return_damp_active != 0U && subzone == 1U && cur_side == return_origin_side) {
            float outer, inner, delta;
            if (left_speed > right_speed) {
                outer = left_speed; inner = right_speed;
            } else {
                outer = right_speed; inner = left_speed;
            }
            delta = outer - inner;
            if (delta > 12.0f) delta = 12.0f;
            inner = outer - delta;
            if (left_speed > right_speed) {
                left_speed = outer; right_speed = inner;
            } else {
                left_speed = inner; right_speed = outer;
            }
        }

        /* 更新历史 */
        return_damp_prev_subzone = subzone;
        return_damp_prev_side = cur_side;
    }
#endif

    /* MEDIUM退出恢复窗口: MEDIUM→NEAR/CENTER时短暂提高加速斜率 */
    {
        static uint8_t prev_subzone_mr = 0U;
        uint8_t mr_ok = (subzone <= 1U) &&                           /* NEAR或CENTER */
            (prev_subzone_mr == 2U) &&                                /* 刚离开MEDIUM */
            (edge_active == 0U) &&                                    /* 无边沿 */
            (corner_state == CORNER_STATE_IDLE) &&                    /* 非角点 */
            (gray_line_lost == 0U) &&                                 /* 未丢线 */
            (gray_corner_diag_candidate == 0U) &&                     /* 无候选 */
            (post_turn_recovery == 0U) ? 1U : 0U;                    /* 非弯后 */
        if (mr_ok != 0U && med_recovery_active == 0U) {
            med_recovery_active = 1U;
            med_recovery_remaining = MEDIUM_RECOVERY_BOOST_CYCLES;
            gray_medium_recovery_entry_count++;
        }
        if (med_recovery_active != 0U) {
            if (med_recovery_remaining > 0U) {
                med_recovery_remaining--;
                gray_medium_recovery_cycles =
                    (uint8_t)(MEDIUM_RECOVERY_BOOST_CYCLES - med_recovery_remaining);
            } else {
                med_recovery_active = 0U;
                gray_medium_recovery_cycles = 0U;
            }
            /* 退出条件: 回到MEDIUM/SHARP/边沿/角点/丢线 */
            if (subzone >= 2U || edge_active != 0U ||
                corner_state != CORNER_STATE_IDLE || gray_line_lost != 0U ||
                gray_corner_diag_candidate != 0U || post_turn_recovery != 0U) {
                med_recovery_active = 0U;
                med_recovery_remaining = 0U;
                gray_medium_recovery_cycles = 0U;
                gray_medium_recovery_cancel_count++;
            }
        }
        gray_medium_recovery_active = med_recovery_active;
        prev_subzone_mr = subzone;
    }

    /*--- 斜坡限制 (所有正常循迹状态统一经过) ---*/
    gray_slew_limit(left_speed, right_speed, is_sharp_slew);

    /* CENTER: 进入首周期强制消除旧差速, 持续CENTER正常catchup */
    {
        static uint8_t prev_subzone_cu = 0xFFU;
#if GRAY_MEDIUM_EXIT_CENTER_BRAKE_ENABLE
        if (center_brake_active != 0U) goto skip_center_catchup;
#endif
#if GRAY_NORMAL_NEAR_CENTER_DAMP_ENABLE
        if (ord_damp_active != 0U) goto skip_center_catchup;
#endif
        if (subzone == 0) {
            float delta = gray_track_right_cmd - gray_track_left_cmd;
            float common = 0.5f * (gray_track_left_cmd + gray_track_right_cmd);
            if (prev_subzone_cu != 0U) {
                /* 刚从非CENTER进入: 立即归零 */
                gray_track_left_cmd  = common;
                gray_track_right_cmd = common;
            } else {
                /* 持续CENTER: 正常catchup */
                float max_step = 10.0f;
                if (delta > max_step) {
                    gray_track_left_cmd  = common - 0.5f * max_step;
                    gray_track_right_cmd = common + 0.5f * max_step;
                } else if (delta < -max_step) {
                    gray_track_left_cmd  = common + 0.5f * max_step;
                    gray_track_right_cmd = common - 0.5f * max_step;
                } else {
                    gray_track_left_cmd  = common;
                    gray_track_right_cmd = common;
                }
            }
        }
        prev_subzone_cu = subzone;
    }
#if GRAY_MEDIUM_EXIT_CENTER_BRAKE_ENABLE
skip_center_catchup: ;
#endif

#if GRAY_CENTER_SLEW_HISTORY_SYNC_ENABLE
    /* CENTER后处理已修改gray_track_left/right_cmd, 同步SLEW历史防止下周期从旧差速起步 */
    if (subzone == 0) {
        prev_left_cmd  = gray_track_left_cmd;
        prev_right_cmd = gray_track_right_cmd;
    }
#endif

    /*--- 输出 ---*/
    MotorA.Target_Encoder = gray_track_left_cmd  * 0.001f;
    MotorB.Target_Encoder = gray_track_right_cmd * 0.001f;
    gray_left_target      = gray_track_left_cmd;
    gray_right_target     = gray_track_right_cmd;
}

/*==========================================================================
 * H题椭圆连续PD循迹 (Run_Mode==2)
 * 使用sensor_frame连续误差, 无CENTER/NEAR/MEDIUM/SHARP, 无直角状态机
 *==========================================================================*/
#define OVAL_KP             6.0f    /* 回退至稳定基线 */
#define OVAL_KD             0.3f    /* 回退至稳定基线 */
#define OVAL_MAX_CORRECTION 80.0f   /* 最大纠偏 mm/s */

#define OVAL_LOST_SPEED     70.0f   /* 丢线低速 mm/s */
#define OVAL_LOST_CYCLES    40U     /* 丢线200ms后停车 */
#define OVAL_RAMP_UP        3.0f    /* 加速 mm/s/周期 */
#define OVAL_RAMP_DOWN      6.0f    /* 减速 mm/s/周期 */
#define OVAL_BAND_UPGRADE_SAMPLES  6U  /* 30ms/5ms, 逐级升档确认 */
#define OVAL_EXTREME_OUTER_BOOST  12.0f /* 单X1/X8外轮增强 */

/*==========================================================================
 * Q2 自动停车: 第二问单圈计时自动完成
 *==========================================================================*/
#define OVAL_Q2_AUTO_STOP_ENABLE  0U   /* 0=关闭, 用于OVL调参 */

/*==========================================================================
 * Curve Bias: 持续同向弯道偏置
 * 只在连续同向大误差确认后生效, 方向翻转或丢线立即清零
 *==========================================================================*/
#define OVAL_CURVE_BIAS_ENABLE           0U   /* 暂时关闭, error时序修复后重新评估 */
#define OVAL_CURVE_BIAS_ENTER_X10        35    /* 进入门槛 |error_x10| */
#define OVAL_CURVE_BIAS_RELEASE_X10      20    /* 释放门槛 |error_x10| */
#define OVAL_CURVE_BIAS_CONFIRM_SAMPLES  8U    /* 连续同向扫描确认数 */
#define OVAL_CURVE_BIAS_MAX              8.0f  /* 最大偏置 mm/s */
#define OVAL_CURVE_BIAS_RAMP_UP          2.0f  /* 每扫描增加 mm/s */
#define OVAL_CURVE_BIAS_RAMP_DOWN        4.0f  /* 每扫描减少 mm/s */

/*==========================================================================
 * Straight Trim: 直线段微小右转前馈, 抵消实车持续左偏
 *==========================================================================*/
#define OVAL_STRAIGHT_TRIM_ENABLE            0U   /* 暂时关闭, error时序修复后重新评估 */
#define OVAL_STRAIGHT_TRIM_ENTER_X10         10    /* 进入门槛 |error_x10| */
#define OVAL_STRAIGHT_TRIM_EXIT_X10          18    /* 退出门槛 |error_x10| */
#define OVAL_STRAIGHT_TRIM_CONFIRM_SAMPLES   10U   /* 连续同向扫描确认数 */
#define OVAL_STRAIGHT_TRIM_CORRECTION         3.0f  /* 最大前馈 mm/s */
#define OVAL_STRAIGHT_TRIM_RAMP_UP            0.5f  /* 每扫描增加 mm/s */
#define OVAL_STRAIGHT_TRIM_RAMP_DOWN          1.0f  /* 每扫描减少 mm/s */

/* 速度误差低通 + slew 平滑 */
#define OVAL_SPEED_ERROR_FILTER_ALPHA  0.20f
#define OVAL_BASE_SLEW_UP              2.0f   /* 升速 mm/s/样本 */
#define OVAL_BASE_SLEW_DOWN            6.0f   /* 降速 mm/s/样本 */
#define OVAL_CORRECTION_SLEW_STEP      4.0f   /* correction输出 slew mm/s/样本 */

/* OVL逐扫描序号 (始终可用, 不受Q2宏控制) */
static uint32_t oval_v2_scan_seq   = 0U;    /* 每次完整Gray8_ReadAll递增 */
static uint32_t d_prev_sample_seq  = 0U;    /* D项独立门控 */
volatile uint32_t oval_v2_diag_scan_seq = 0U; /* OLED/Watch诊断 */

/* Curve Bias 状态变量 */
static int8_t   oval_bias_sign         = 0;    /* 当前偏置方向 +1/-1/0 */
static uint8_t  oval_bias_confirm_cnt  = 0U;   /* 同向确认计数 */
static uint8_t  oval_bias_active       = 0U;   /* 偏置已激活 */
static float    oval_bias_magnitude    = 0.0f; /* 偏置绝对值 mm/s */

/* Curve Bias 诊断变量 */
volatile float    oval_curve_bias              = 0.0f;  /* 当前偏置值(带符号) */
volatile uint8_t  oval_curve_bias_active       = 0U;
volatile uint8_t  oval_curve_bias_confirm_cnt  = 0U;
volatile uint16_t oval_curve_bias_entry_count  = 0U;

/* Straight Trim 状态变量 */
static uint8_t  oval_st_confirm_cnt  = 0U;
static uint8_t  oval_st_active       = 0U;
static float    oval_st_value        = 0.0f;

/* Straight Trim 诊断变量 */
volatile float    oval_straight_trim_diag          = 0.0f;
volatile uint8_t  oval_straight_trim_active_diag   = 0U;
volatile uint16_t oval_straight_trim_entry_count   = 0U;

/* 速度误差滤波 + correction slew 状态 */
static float    oval_speed_error_filtered = 0.0f;
static float    oval_correction_cmd      = 0.0f;
volatile float  oval_speed_error_filtered_diag = 0.0f;
volatile float  oval_correction_raw_diag  = 0.0f;
volatile float  oval_correction_out_diag  = 0.0f;

/* 编码器累计IRQ计数 (定义在encoder.c, 用于距离计算) */
extern volatile uint32_t encoder_diag_irq_left;
extern volatile uint32_t encoder_diag_irq_right;

#if OVAL_Q2_AUTO_STOP_ENABLE

/* 起点屏蔽: 启动时压在横向线上, 先确认离开 */
#define OVAL_Q2_START_CLEAR_SAMPLES   5U     /* 连续N个新sample_seq不满足终点图案 */
#define OVAL_Q2_START_CLEAR_MIN_MM  100.0f   /* 最小行驶距离(mm) */

/* 终点使能: 运行时间和距离门槛, 防止起点误触发 */
#define OVAL_Q2_FINISH_ARM_MIN_MS   8000U    /* 最小运行时间(ms) */
#define OVAL_Q2_FINISH_ARM_MIN_MM  3000.0f   /* 最小累计距离(mm) */

/* 终点图案: 横向启停线覆盖大部分传感器 */
#define OVAL_Q2_FINISH_CONFIRM_SAMPLES  3U   /* 连续N个新sample_seq确认 */
#define OVAL_Q2_FINISH_MIN_ACTIVE       6U   /* 至少N个有效传感器 */
/* 左右区域各至少1个有效(左右各4个探头) */
#define OVAL_Q2_FINISH_LEFT_MASK    0x0FU    /* gray_line[0..3] */
#define OVAL_Q2_FINISH_RIGHT_MASK   0xF0U    /* gray_line[4..7] */

/* 停车过程 */
#define OVAL_Q2_APPROACH_SPEED_MM_S  60.0f   /* 接近停车线时基速 */
#define OVAL_Q2_STOP_AFTER_LINE_MM   40.0f   /* 过线后行驶距离(mm), 可校准 */
#define OVAL_Q2_STOP_SPEED_THRESHOLD  5.0f   /* 实际速度低于此值=已停(mm/s) */
#define OVAL_Q2_STOP_STABLE_SAMPLES   6U     /* 连续N个周期速度低于阈值 */
#define OVAL_Q2_STOP_TIMEOUT_MS    3000U     /* 停车超时兜底(ms) */

/* 距离换算: encoder_diag_irq每中断≈0.28mm (Perimeter/(2*13*28)*1000) */
#define OVAL_Q2_MM_PER_IRQ  ((0.2042f / (2.0f * 13.0f * 28.0f)) * 1000.0f)

/* 状态机枚举 */
typedef enum {
    Q2_STATE_WAIT_START_CLEAR = 0,
    Q2_STATE_RUNNING,
    Q2_STATE_FINISH_ARMED,
    Q2_STATE_APPROACH_STOP,
    Q2_STATE_STOPPING,
    Q2_STATE_FINISHED
} oval_q2_state_t;

/* Q2 诊断变量 (volatile, CCS Watch可用) */
volatile uint8_t  oval_q2_state              = 0U;
volatile uint8_t  oval_q2_finish_pattern     = 0U;
volatile uint8_t  oval_q2_finish_confirm_cnt = 0U;
volatile uint8_t  oval_q2_start_clear_cnt    = 0U;
volatile uint32_t oval_q2_irq_start          = 0U;   /* 起始编码器IRQ快照 */
volatile uint32_t oval_q2_irq_finish_detect  = 0U;   /* 终点检测时IRQ快照 */
volatile uint32_t oval_q2_irq_stop_command   = 0U;   /* 发出停车命令时IRQ快照 */
volatile uint32_t oval_q2_irq_stop_actual    = 0U;   /* 实际停止时IRQ快照 */
volatile float    oval_q2_distance_mm        = 0.0f;  /* 当前累计距离 */
volatile uint32_t oval_q2_run_ms             = 0U;    /* 运行时间(复用oval_v2_run_ms) */
volatile uint32_t oval_q2_finish_time_ms     = 0U;    /* 冻结的本圈时间 */
volatile uint8_t  oval_q2_completed          = 0U;    /* 完成标志 */
volatile uint8_t  oval_q2_stop_stable_cnt    = 0U;    /* 停止稳定计数 */
volatile uint8_t  oval_q2_stop_timeout       = 0U;    /* 超时兜底标志 */
volatile uint32_t oval_q2_stop_enter_ms      = 0U;    /* 进入STOPPING时的run_ms快照 */
volatile uint8_t  oval_q2_prev_flag_stop     = 1U;    /* Flag_Stop边沿检测 */
static  uint32_t  q2_prev_sample_seq         = 0U;    /* Q2独立门控 */

/* Q2现场诊断量 */
volatile uint8_t  oval_q2_diag_current_mask  = 0U;    /* 当前8路bitmask */
volatile uint8_t  oval_q2_diag_peak_active   = 0U;    /* 门槛后观察到的最大active */
volatile uint8_t  oval_q2_diag_peak_span     = 0U;    /* 对应span */
volatile uint8_t  oval_q2_diag_peak_mask     = 0U;    /* 对应mask */
volatile uint16_t oval_q2_diag_pattern_hits  = 0U;    /* 终点图案成立累计 */
volatile uint8_t  oval_q2_latched_active     = 0U;    /* 终点触发时active */
volatile uint8_t  oval_q2_latched_span       = 0U;    /* 终点触发时span */
volatile uint8_t  oval_q2_latched_mask       = 0U;    /* 终点触发时mask */
volatile uint32_t oval_q2_latched_time_ms    = 0U;    /* 终点触发时run_ms */
volatile uint16_t oval_q2_latched_distance   = 0U;    /* 终点触发时distance */

#endif /* OVAL_Q2_AUTO_STOP_ENABLE */

void Gray8_OvalTrack(void)
{
    uint8_t buf[8];
    int32_t weighted_sum = 0;
    int32_t active_count = 0;
    int16_t error_x10 = 0;
    float   correction, d_term;
    float   left_target, right_target;
    static float  prev_error  = 0.0f;
    static float  current_speed = 0.0f;
    static uint8_t dterm_inited = 0U;
    static uint32_t prev_sample_seq = 0U;
    static uint16_t lost_cycles = 0U;
    static uint8_t  active_band       = 0U;  /* 0=CEN 1=NEAR 2=MED 3=OUTER */
    static uint8_t  band_upgrade_cnt  = 0U;
    uint8_t i;

    /* 读取传感器 */
    Gray8_ReadAll(buf);

    /* 计算加权误差 */
    for (i = 0; i < 8; i++) {
        if (buf[i] != 0U) {
            gray_line[i] = buf[i];
            weighted_sum += gray_weights[i];
            active_count++;
        } else {
            gray_line[i] = 0U;
        }
    }
    gray_active_count = active_count;

    /* 丢线处理 */
    if (active_count == 0U) {
        lost_cycles++;
        if (lost_cycles > OVAL_LOST_CYCLES) {
            /* 超时停车 */
            current_speed = 0.0f;
            MotorA.Target_Encoder = 0.0f;
            MotorB.Target_Encoder = 0.0f;
            prev_error = 0.0f;
            dterm_inited = 0U;
            active_band      = 0U;
            band_upgrade_cnt = 0U;
            return;
        }
        /* 短时丢线: 降速, 保持最后方向 */
        error_x10 = prev_error > 0 ? 70 : -70;
    } else {
        lost_cycles = 0U;
        error_x10 = (int16_t)(weighted_sum * 10 / active_count);
        prev_error = (float)error_x10;
    }

    /* 仅在新样本到达时计算D项 */
    d_term = 0.0f;
    if (sensor_frame.sample_seq != prev_sample_seq && active_count > 0U) {
        float line_error_now = (float)error_x10 / 10.0f;
        if (dterm_inited == 0U) {
            dterm_inited = 1U;
        } else {
            float error_delta = line_error_now - (prev_error / 10.0f);
            if (error_delta > 5.0f)  error_delta = 5.0f;
            if (error_delta < -5.0f) error_delta = -5.0f;
            d_term = OVAL_KD * error_delta;
            if (d_term > 30.0f)  d_term = 30.0f;
            if (d_term < -30.0f) d_term = -30.0f;
        }
        prev_sample_seq = sensor_frame.sample_seq;
    }

    /* PD */
    correction = OVAL_KP * (float)error_x10 / 10.0f + d_term;
    if (correction >  OVAL_MAX_CORRECTION) correction =  OVAL_MAX_CORRECTION;
    if (correction < -OVAL_MAX_CORRECTION) correction = -OVAL_MAX_CORRECTION;

    /* 速度斜坡: 统一四档状态, 降档立即/升档逐级确认防抖 */
    {
        float target;
        if (active_count == 0U) {
            target = OVAL_LOST_SPEED;
            active_band      = 0U;
            band_upgrade_cnt = 0U;
        } else {
            int16_t abs_error = (error_x10 >= 0) ? error_x10 : (int16_t)(-error_x10);
            uint8_t target_band;

            if (abs_error <= 10)          target_band = 0U;  /* CENTER */
            else if (abs_error <= 30)     target_band = 1U;  /* NEAR   */
            else if (abs_error <= 50)     target_band = 2U;  /* MEDIUM */
            else                          target_band = 3U;  /* OUTER  */

            if (target_band > active_band) {
                /* 需要降档: 立即执行 */
                active_band      = target_band;
                band_upgrade_cnt = 0U;
            } else if (target_band < active_band) {
                /* 可升档: 逐级确认 */
                band_upgrade_cnt++;
                if (band_upgrade_cnt >= OVAL_BAND_UPGRADE_SAMPLES) {
                    active_band--;
                    band_upgrade_cnt = 0U;
                }
            } else {
                /* 同档保持 */
                band_upgrade_cnt = 0U;
            }

            switch (active_band) {
                case 0U: target = 220.0f; break;
                case 1U: target = 200.0f; break;
                case 2U: target = 165.0f; break;
                default: target = 130.0f; break;
            }
        }
        if (current_speed < target) {
            current_speed += OVAL_RAMP_UP;
            if (current_speed > target) current_speed = target;
        } else if (current_speed > target) {
            current_speed -= OVAL_RAMP_DOWN;
            if (current_speed < target) current_speed = target;
        }
    }

    /* 左右轮目标 (与TRACK模式一致: MotorA=左轮, MotorB=右轮) */
    left_target  = current_speed + correction;
    right_target = current_speed - correction;
    if (left_target  < 0.0f) left_target  = 0.0f;
    if (right_target < 0.0f) right_target = 0.0f;

    /* 极限单边外轮增强: 仅单X1或单X8有效, 物理外轮+12 */
    if (active_count == 1U) {
        if (gray_line[7] != 0U) {
            /* 单X8: 右弯, 物理左轮(MotorA)是外轮 */
            left_target += OVAL_EXTREME_OUTER_BOOST;
        } else if (gray_line[0] != 0U) {
            /* 单X1: 左弯, 物理右轮(MotorB)是外轮 */
            right_target += OVAL_EXTREME_OUTER_BOOST;
        }
    }

    MotorA.Target_Encoder = left_target  * 0.001f;
    MotorB.Target_Encoder = right_target * 0.001f;
    gray_track_left_cmd   = left_target;
    gray_track_right_cmd  = right_target;
    gray_track_correction = correction;
    gray_dynamic_base_speed = current_speed;
    gray_line_lost = (active_count == 0U) ? 1U : 0U;
    gray_curve_subzone = 0;
}

/*==========================================================================
 * V2: OLED遥测全局变量
 *==========================================================================*/
volatile uint32_t oval_v2_run_ms     = 0U;
volatile uint8_t  oval_v2_running    = 0U;
volatile int16_t  oval_v2_disp_rms   = 0;
volatile int16_t  oval_v2_disp_max   = 0;
volatile uint16_t oval_v2_disp_flips = 0U;
volatile uint16_t oval_v2_disp_x1x8  = 0U;
volatile uint16_t oval_v2_disp_lost  = 0U;
volatile uint16_t oval_v2_disp_clip  = 0U;

/*==========================================================================
 * V2: 连续插值基速 + 非对称slew + 圈内统计
 * 锚点: |error|=0→225, 20→200, 40→168, ≥60→130
 * slew: 降速≤15/样本, 升速≤5/样本
 *==========================================================================*/
static float oval_v2_sqrtf(float x)
{
    float y = x;
    if (x <= 0.0f) return 0.0f;
    y = (y + x / y) * 0.5f;
    y = (y + x / y) * 0.5f;
    y = (y + x / y) * 0.5f;
    return y;
}

void Gray8_OvalTrack_V2(void)
{
    uint8_t buf[8];
    int32_t weighted_sum = 0;
    int32_t active_count = 0;
    int16_t error_x10 = 0;
    float   correction, d_term;
    float   left_target, right_target;
    static float  prev_error  = 0.0f;
    static float  base_cmd    = 0.0f;
    static float  d_filtered    = 0.0f;
    static uint8_t d_state_valid = 0U;
    static uint8_t dterm_inited = 0U;
    static uint32_t prev_sample_seq = 0U;
    static uint16_t lost_cycles = 0U;
    static uint8_t  v2_was_stopped = 1U;
    static uint32_t v2_call_cnt    = 0U;
    static uint8_t  prev_flag_stop_v2 = 1U;
    static uint8_t  oval_v2_timed_out = 0U;
    uint8_t i;

    /*--- 圈内统计 (停车后一次性输出, OLED低频刷新) ---*/
    static float    stat_sq_sum    = 0.0f;   /* Σ(error²)   */
    static uint32_t stat_samples   = 0U;
    static float    stat_max_err   = 0.0f;
    static int8_t   stat_prev_sign = 0;
    static uint32_t stat_flips     = 0U;
    static uint32_t stat_x1x8      = 0U;
    static uint32_t stat_lost      = 0U;
    static uint32_t stat_clip      = 0U;

    /* Flag_Stop边沿: 启停遥测生命周期 */
    if (Flag_Stop == 0U && prev_flag_stop_v2 != 0U) {
        v2_was_stopped = 1U;  /* 1→0: 开始运行, 触发下方复位 */
    }
    if (Flag_Stop != 0U && prev_flag_stop_v2 == 0U) {
        /* 0→1: 停车, 一次性冻结快照 */
        if (stat_samples > 0U) {
            oval_v2_disp_rms   = (int16_t)(oval_v2_sqrtf(stat_sq_sum / (float)stat_samples) * 10.0f);
            oval_v2_disp_max   = (int16_t)(stat_max_err * 10.0f);
            oval_v2_disp_flips = (uint16_t)stat_flips;
            oval_v2_disp_x1x8  = (uint16_t)stat_x1x8;
            oval_v2_disp_lost  = (uint16_t)stat_lost;
            oval_v2_disp_clip  = (uint16_t)stat_clip;
        }
        oval_v2_running = 0U;
    }
    prev_flag_stop_v2 = Flag_Stop;

    /* 重新初始化 (首次调用 / 超时停车后) */
    if (v2_was_stopped != 0U) {
        v2_was_stopped  = 0U;
        base_cmd        = 0.0f;
        prev_error      = 0.0f;
        dterm_inited    = 0U;
        d_filtered      = 0.0f;
        d_state_valid   = 0U;
        prev_sample_seq = 0U;
        lost_cycles     = 0U;
        stat_sq_sum     = 0.0f;
        stat_samples    = 0U;
        stat_max_err    = 0.0f;
        stat_prev_sign  = 0;
        stat_flips      = 0U;
        stat_x1x8       = 0U;
        stat_lost       = 0U;
        stat_clip       = 0U;
        v2_call_cnt     = 0U;
        oval_v2_run_ms  = 0U;
        oval_v2_running = 1U;
        oval_v2_timed_out = 0U;
        oval_v2_disp_rms   = 0;
        oval_v2_disp_max   = 0;
        oval_v2_disp_flips = 0U;
        oval_v2_disp_x1x8  = 0U;
        oval_v2_disp_lost  = 0U;
        oval_v2_disp_clip  = 0U;
        oval_v2_scan_seq   = 0U;
        d_prev_sample_seq  = 0U;
        oval_bias_sign         = 0;
        oval_bias_confirm_cnt  = 0U;
        oval_bias_active       = 0U;
        oval_bias_magnitude    = 0.0f;
        oval_curve_bias        = 0.0f;
        oval_curve_bias_active = 0U;
        oval_curve_bias_confirm_cnt = 0U;
        oval_curve_bias_entry_count = 0U;
        oval_st_confirm_cnt         = 0U;
        oval_st_active              = 0U;
        oval_st_value               = 0.0f;
        oval_straight_trim_diag     = 0.0f;
        oval_straight_trim_active_diag = 0U;
        oval_straight_trim_entry_count = 0U;
        oval_speed_error_filtered = 0.0f;
        oval_speed_error_filtered_diag = 0.0f;
        oval_correction_cmd      = 0.0f;
        oval_correction_raw_diag = 0.0f;
        oval_correction_out_diag = 0.0f;
#if OVAL_Q2_AUTO_STOP_ENABLE
        oval_q2_state              = Q2_STATE_WAIT_START_CLEAR;
        oval_q2_finish_pattern     = 0U;
        oval_q2_finish_confirm_cnt = 0U;
        oval_q2_start_clear_cnt    = 0U;
        oval_q2_irq_start          = encoder_diag_irq_left + encoder_diag_irq_right;
        oval_q2_irq_finish_detect  = 0U;
        oval_q2_irq_stop_command   = 0U;
        oval_q2_irq_stop_actual    = 0U;
        oval_q2_distance_mm        = 0.0f;
        oval_q2_finish_time_ms     = 0U;
        oval_q2_completed          = 0U;
        oval_q2_stop_stable_cnt    = 0U;
        oval_q2_stop_timeout       = 0U;
        oval_q2_stop_enter_ms      = 0U;
        q2_prev_sample_seq         = 0U;
        oval_v2_diag_scan_seq      = 0U;
        oval_q2_diag_current_mask  = 0U;
        oval_q2_diag_peak_active   = 0U;
        oval_q2_diag_peak_span     = 0U;
        oval_q2_diag_peak_mask     = 0U;
        oval_q2_diag_pattern_hits  = 0U;
        oval_q2_latched_active     = 0U;
        oval_q2_latched_span       = 0U;
        oval_q2_latched_mask       = 0U;
        oval_q2_latched_time_ms    = 0U;
        oval_q2_latched_distance   = 0U;
#endif
    }

    /* 运行计时: 仅Flag_Stop=0时累加 */
    if (Flag_Stop == 0U && oval_v2_running != 0U) {
        oval_v2_run_ms += 5U;
    }
    v2_call_cnt++;

#if OVAL_Q2_AUTO_STOP_ENABLE
    /* Q2 距离更新和启动边沿检测 */
    {
        uint32_t irq_now = encoder_diag_irq_left + encoder_diag_irq_right;
        oval_q2_distance_mm = 0.5f * (float)(irq_now - oval_q2_irq_start) * OVAL_Q2_MM_PER_IRQ;

        /* Flag_Stop 下降沿: 停车→运行, 初始化Q2 */
        if (Flag_Stop == 0U && oval_q2_prev_flag_stop != 0U) {
            oval_q2_state              = Q2_STATE_WAIT_START_CLEAR;
            oval_q2_finish_pattern     = 0U;
            oval_q2_finish_confirm_cnt = 0U;
            oval_q2_start_clear_cnt    = 0U;
            oval_q2_irq_start          = irq_now;
            oval_q2_distance_mm        = 0.0f;
            oval_q2_finish_time_ms     = 0U;
            oval_q2_completed          = 0U;
            oval_q2_stop_stable_cnt    = 0U;
            oval_q2_stop_timeout       = 0U;
            oval_q2_stop_enter_ms      = 0U;
            oval_q2_irq_finish_detect  = 0U;
            oval_q2_irq_stop_command   = 0U;
            oval_q2_irq_stop_actual    = 0U;
            q2_prev_sample_seq         = 0U;
            oval_v2_diag_scan_seq      = 0U;
            oval_q2_diag_current_mask  = 0U;
            oval_q2_diag_peak_active   = 0U;
            oval_q2_diag_peak_span     = 0U;
            oval_q2_diag_peak_mask     = 0U;
            oval_q2_diag_pattern_hits  = 0U;
            oval_q2_latched_active     = 0U;
            oval_q2_latched_span       = 0U;
            oval_q2_latched_mask       = 0U;
            oval_q2_latched_time_ms    = 0U;
            oval_q2_latched_distance   = 0U;
        }
        oval_q2_prev_flag_stop = Flag_Stop;
    }
#endif /* OVAL_Q2_AUTO_STOP_ENABLE - 距离更新和启动边沿 */


    /* Flag_Stop停车: 冻结遥测, 跳过循迹, 电机=0 */
    if (Flag_Stop != 0U) {
        base_cmd = 0.0f;
        MotorA.Target_Encoder = 0.0f;
        MotorB.Target_Encoder = 0.0f;
        gray_track_left_cmd   = 0.0f;
        gray_track_right_cmd  = 0.0f;
        gray_track_correction = 0.0f;
        gray_dynamic_base_speed = 0.0f;
        gray_line_lost = 1U;
        return;
    }

    /* 读取传感器 */
    Gray8_ReadAll(buf);

    /* 计算加权误差 */
    for (i = 0; i < 8; i++) {
        if (buf[i] != 0U) {
            gray_line[i] = buf[i];
            weighted_sum += gray_weights[i];
            active_count++;
        } else {
            gray_line[i] = 0U;
        }
    }
    gray_active_count = active_count;

    /* OVL逐扫描序号递增 (Gray8_ReadAll完成后) */
    oval_v2_scan_seq++;
    oval_v2_diag_scan_seq = oval_v2_scan_seq;

    /* 立即计算本扫描真实error_x10 (所有后续功能使用) */
    if (active_count > 0U) {
        error_x10 = (int16_t)(weighted_sum * 10 / active_count);
    } else {
        /* 丢线搜索方向保持 */
        error_x10 = (prev_error > 0.0f) ? 70 : -70;
    }

#if OVAL_Q2_AUTO_STOP_ENABLE
    /* Q2 终点图案检测 (使用独立scan_seq门控) */
    if (oval_v2_scan_seq != q2_prev_sample_seq) {
        q2_prev_sample_seq = oval_v2_scan_seq;

        /* 更新终点图案: 需要足够有效传感器 + 左右各至少1个 */
        if (active_count >= (int32_t)OVAL_Q2_FINISH_MIN_ACTIVE) {
            uint8_t left_ok  = (gray_line[0]||gray_line[1]||gray_line[2]||gray_line[3]) ? 1U : 0U;
            uint8_t right_ok = (gray_line[4]||gray_line[5]||gray_line[6]||gray_line[7]) ? 1U : 0U;
            oval_q2_finish_pattern = (left_ok && right_ok) ? 1U : 0U;
        } else {
            oval_q2_finish_pattern = 0U;
        }

        /* 诊断: 当前mask和peak锁存 */
        {
            uint8_t mask = 0U;
            uint8_t span = 0U;
            uint8_t first = 0xFF, last = 0;
            for (i = 0; i < 8; i++) {
                if (gray_line[i] != 0U) {
                    mask |= (uint8_t)(1U << i);
                    if (first == 0xFF) first = i;
                    last = i;
                }
            }
            oval_q2_diag_current_mask = mask;
            if (first != 0xFF) span = (uint8_t)(last - first + 1U);
            /* 门槛后peak锁存 */
            if (oval_v2_run_ms >= OVAL_Q2_FINISH_ARM_MIN_MS &&
                oval_q2_distance_mm >= OVAL_Q2_FINISH_ARM_MIN_MM) {
                if ((uint8_t)active_count > oval_q2_diag_peak_active ||
                    ((uint8_t)active_count == oval_q2_diag_peak_active && span > oval_q2_diag_peak_span)) {
                    oval_q2_diag_peak_active = (uint8_t)active_count;
                    oval_q2_diag_peak_mask   = mask;
                    oval_q2_diag_peak_span   = span;
                }
                if (oval_q2_finish_pattern) oval_q2_diag_pattern_hits++;
            }
        }

        switch (oval_q2_state) {
        case Q2_STATE_WAIT_START_CLEAR:
            if (!oval_q2_finish_pattern) {
                oval_q2_start_clear_cnt++;
                if (oval_q2_start_clear_cnt >= OVAL_Q2_START_CLEAR_SAMPLES &&
                    oval_q2_distance_mm >= OVAL_Q2_START_CLEAR_MIN_MM) {
                    oval_q2_state = Q2_STATE_RUNNING;
                }
            } else {
                oval_q2_start_clear_cnt = 0U;
            }
            break;

        case Q2_STATE_RUNNING:
            if (oval_v2_run_ms >= OVAL_Q2_FINISH_ARM_MIN_MS &&
                oval_q2_distance_mm >= OVAL_Q2_FINISH_ARM_MIN_MM) {
                oval_q2_state = Q2_STATE_FINISH_ARMED;
                oval_q2_finish_confirm_cnt = 0U;
            }
            break;

        case Q2_STATE_FINISH_ARMED:
            if (oval_q2_finish_pattern != 0U) {
                /* 单次命中即锁存终点事件 */
                oval_q2_finish_confirm_cnt = 1U;
                oval_q2_state = Q2_STATE_APPROACH_STOP;
                oval_q2_irq_finish_detect = encoder_diag_irq_left + encoder_diag_irq_right;
                /* 锁存诊断 */
                oval_q2_latched_active   = (uint8_t)active_count;
                oval_q2_latched_mask     = oval_q2_diag_current_mask;
                oval_q2_latched_time_ms  = oval_v2_run_ms;
                oval_q2_latched_distance = (uint16_t)(oval_q2_distance_mm > 65535.0f ? 65535 : oval_q2_distance_mm);
                /* 计算span: 第一个到最后一个有效探头的距离 */
                {
                    uint8_t first_idx = 0xFF, last_idx = 0, m;
                    for (m = 0; m < 8; m++) {
                        if (gray_line[m] != 0U) {
                            if (first_idx == 0xFF) first_idx = m;
                            last_idx = m;
                        }
                    }
                    oval_q2_latched_span = (first_idx != 0xFF) ? (uint8_t)(last_idx - first_idx + 1U) : 0U;
                }
            }
            break;

        default:
            break;
        }
    }
#endif /* OVAL_Q2_AUTO_STOP_ENABLE */

#if OVAL_CURVE_BIAS_ENABLE
    /* Curve Bias: 持续同向弯道偏置 (新OVL扫描时更新) */
    if (oval_v2_scan_seq != d_prev_sample_seq) {
        /* 仅在D项也会更新的同一扫描中执行, 保证每扫描只处理一次 */
        if (active_count == 0U) {
            /* 丢线: 立即清零 */
            oval_bias_sign = 0;
            oval_bias_confirm_cnt = 0U;
            oval_bias_active = 0U;
            oval_bias_magnitude = 0.0f;
            oval_curve_bias = 0.0f;
            oval_curve_bias_active = 0U;
            oval_curve_bias_confirm_cnt = 0U;
        } else {
            int16_t abs_err_x10 = (error_x10 >= 0) ? error_x10 : (int16_t)(-error_x10);
            int8_t cur_sign = (error_x10 > 0) ? 1 : ((error_x10 < 0) ? -1 : 0);

            if (!oval_bias_active) {
                /* 未激活: 等待连续同向确认 */
                if (cur_sign != 0 && abs_err_x10 >= OVAL_CURVE_BIAS_ENTER_X10 &&
                    (oval_bias_sign == 0 || cur_sign == oval_bias_sign)) {
                    oval_bias_sign = cur_sign;
                    oval_bias_confirm_cnt++;
                    if (oval_bias_confirm_cnt >= OVAL_CURVE_BIAS_CONFIRM_SAMPLES) {
                        oval_bias_active = 1U;
                        oval_bias_magnitude = 0.0f;
                        oval_curve_bias_entry_count++;
                    }
                } else {
                    /* 方向改变或误差不足: 清零确认 */
                    oval_bias_sign = cur_sign;
                    oval_bias_confirm_cnt = 0U;
                }
            } else {
                /* 已激活 */
                if (cur_sign != oval_bias_sign) {
                    /* 方向翻转: 立即清零 */
                    oval_bias_sign = 0;
                    oval_bias_confirm_cnt = 0U;
                    oval_bias_active = 0U;
                    oval_bias_magnitude = 0.0f;
                } else if (abs_err_x10 >= OVAL_CURVE_BIAS_RELEASE_X10) {
                    /* 同向且超过释放门槛: 继续增加 */
                    oval_bias_magnitude += OVAL_CURVE_BIAS_RAMP_UP;
                    if (oval_bias_magnitude > OVAL_CURVE_BIAS_MAX)
                        oval_bias_magnitude = OVAL_CURVE_BIAS_MAX;
                } else {
                    /* 同向但低于释放门槛: 快速释放 */
                    oval_bias_magnitude -= OVAL_CURVE_BIAS_RAMP_DOWN;
                    if (oval_bias_magnitude <= 0.0f) {
                        oval_bias_magnitude = 0.0f;
                        oval_bias_active = 0U;
                        oval_bias_sign = 0;
                        oval_bias_confirm_cnt = 0U;
                    }
                }
            }
            oval_curve_bias = (float)oval_bias_sign * oval_bias_magnitude;
            oval_curve_bias_active = oval_bias_active;
            oval_curve_bias_confirm_cnt = oval_bias_confirm_cnt;
        }
    }
#endif /* OVAL_CURVE_BIAS_ENABLE */

#if OVAL_STRAIGHT_TRIM_ENABLE
    /* Straight Trim: 直线段微小正向前馈 (+3mm/s → 右转补偿左偏) */
    if (oval_v2_scan_seq != d_prev_sample_seq) {
        /* 与D项同一扫描门控, 每扫描只处理一次 */
        if (active_count == 0U || oval_curve_bias_active != 0U) {
            /* 丢线或弯道偏置激活: 立即清零 */
            oval_st_confirm_cnt = 0U;
            oval_st_active = 0U;
            oval_st_value = 0.0f;
        } else {
            int16_t abs_e = (error_x10 >= 0) ? error_x10 : (int16_t)(-error_x10);
            if (!oval_st_active) {
                if (abs_e <= OVAL_STRAIGHT_TRIM_ENTER_X10) {
                    oval_st_confirm_cnt++;
                    if (oval_st_confirm_cnt >= OVAL_STRAIGHT_TRIM_CONFIRM_SAMPLES) {
                        oval_st_active = 1U;
                        oval_st_value = 0.0f;
                        oval_straight_trim_entry_count++;
                    }
                } else {
                    oval_st_confirm_cnt = 0U;
                }
            } else {
                if (abs_e >= OVAL_STRAIGHT_TRIM_EXIT_X10 || oval_curve_bias_active != 0U) {
                    /* 退出: 快速衰减 */
                    oval_st_value -= OVAL_STRAIGHT_TRIM_RAMP_DOWN;
                    if (oval_st_value <= 0.0f) {
                        oval_st_value = 0.0f;
                        oval_st_active = 0U;
                        oval_st_confirm_cnt = 0U;
                    }
                } else {
                    /* 持续直线: 缓慢增加 */
                    oval_st_value += OVAL_STRAIGHT_TRIM_RAMP_UP;
                    if (oval_st_value > OVAL_STRAIGHT_TRIM_CORRECTION)
                        oval_st_value = OVAL_STRAIGHT_TRIM_CORRECTION;
                }
            }
        }
        oval_straight_trim_diag = oval_st_value;
        oval_straight_trim_active_diag = oval_st_active;
    }
#endif /* OVAL_STRAIGHT_TRIM_ENABLE */

    /* 丢线处理 */
    if (active_count == 0U) {
        lost_cycles++;
        if (lost_cycles == 1U) {
            stat_lost++;  /* 边沿: 仅首次全白周期加1 */
        }
        if (lost_cycles > OVAL_LOST_CYCLES) {
            /* 超时停车: 输出圈内统计 */
            if (stat_samples > 0U) {
                float rms = oval_v2_sqrtf(stat_sq_sum / (float)stat_samples);
                printf("{S%d:%d:%d:%d:%d:%d}$\r\n",
                    (int)(rms * 10.0f),
                    (int)(stat_max_err * 10.0f),
                    (int)stat_flips,
                    (int)stat_x1x8,
                    (int)stat_lost,
                    (int)stat_clip);
            }
            /* 首次超时: 冻结OLED快照 */
            if (oval_v2_running != 0U) {
                oval_v2_disp_rms   = (stat_samples > 0U)
                    ? (int16_t)(oval_v2_sqrtf(stat_sq_sum / (float)stat_samples) * 10.0f) : 0;
                oval_v2_disp_max   = (int16_t)(stat_max_err * 10.0f);
                oval_v2_disp_flips = (uint16_t)stat_flips;
                oval_v2_disp_x1x8  = (uint16_t)stat_x1x8;
                oval_v2_disp_lost  = (uint16_t)stat_lost;
                oval_v2_disp_clip  = (uint16_t)stat_clip;
                oval_v2_running    = 0U;
                oval_v2_timed_out  = 1U;
            }
            base_cmd = 0.0f;
            MotorA.Target_Encoder = 0.0f;
            MotorB.Target_Encoder = 0.0f;
            gray_track_left_cmd   = 0.0f;
            gray_track_right_cmd  = 0.0f;
            gray_track_correction = 0.0f;
            gray_dynamic_base_speed = 0.0f;
            gray_line_lost = 1U;
            gray_curve_subzone = 0;
            return;
        }
        /* 短时丢线: 顺时针固定右转回搜 (error_x10已在上方赋值) */
        d_state_valid = 0U;
    } else {
        lost_cycles = 0U;
        if (oval_v2_timed_out != 0U) {
            oval_v2_timed_out = 0U;
            oval_v2_running   = 1U;  /* 恢复计时, 不复位 */
        }
        /* error_x10已在上方赋值 */
    }

    /* 仅在新扫描到达时计算D项(一阶低通滤波, 使用OVL独立scan_seq) */
    if (oval_v2_scan_seq != d_prev_sample_seq && active_count > 0U) {
        float line_error_now = (float)error_x10 / 10.0f;
        if (d_state_valid == 0U) {
            /* 首个有效样本: 建立基准, 不产生D突跳 */
            d_state_valid = 1U;
            d_filtered    = 0.0f;
        } else {
            float error_delta = line_error_now - (prev_error / 10.0f);
            float d_raw;
            int16_t abs_x10_d = (error_x10 >= 0) ? error_x10 : (int16_t)(-error_x10);
            float kd_eff;
            if (abs_x10_d <= 20) {
                kd_eff = 0.35f;
            } else if (abs_x10_d < 50) {
                kd_eff = 0.35f - ((float)abs_x10_d - 20.0f) * (0.05f / 30.0f);
            } else {
                kd_eff = 0.30f;
            }
            if (error_delta > 5.0f)  error_delta = 5.0f;
            if (error_delta < -5.0f) error_delta = -5.0f;
            d_raw = kd_eff * error_delta;
            if (d_raw > 30.0f)  d_raw = 30.0f;
            if (d_raw < -30.0f) d_raw = -30.0f;
            d_filtered += 0.25f * (d_raw - d_filtered);
        }
        prev_error = (float)error_x10;
        d_prev_sample_seq = oval_v2_scan_seq;
    }

    /* 连续分区P: 近中心降低, 大误差保持6.0 */
    {
        float abs_x10_f = (float)((error_x10 >= 0) ? error_x10 : -error_x10);
        float kp_eff;
        if (abs_x10_f <= 20.0f) {
            kp_eff = 4.37f;
        } else if (abs_x10_f < 50.0f) {
            kp_eff = 4.37f + (abs_x10_f - 20.0f) * (1.63f / 30.0f);
        } else {
            kp_eff = 6.0f;
        }
        float correction_raw = kp_eff * ((float)error_x10 / 10.0f) + d_filtered
                   + oval_curve_bias    /* 持续弯道偏置 */
                   + oval_st_value;     /* 直线右转前馈 */
        if (correction_raw >  OVAL_MAX_CORRECTION) { stat_clip++; correction_raw =  OVAL_MAX_CORRECTION; }
        if (correction_raw < -OVAL_MAX_CORRECTION) { stat_clip++; correction_raw = -OVAL_MAX_CORRECTION; }
        oval_correction_raw_diag = correction_raw;

        /* correction输出slew: 每扫描最多变化±4mm/s */
        {
            float cdelta = correction_raw - oval_correction_cmd;
            if (cdelta >  OVAL_CORRECTION_SLEW_STEP) cdelta =  OVAL_CORRECTION_SLEW_STEP;
            if (cdelta < -OVAL_CORRECTION_SLEW_STEP) cdelta = -OVAL_CORRECTION_SLEW_STEP;
            oval_correction_cmd += cdelta;
        }
        correction = oval_correction_cmd;
        oval_correction_out_diag = correction;
    }

    /*--- 圈内统计 (仅有效样本) ---*/
    if (active_count > 0U) {
        float line_err = (float)error_x10 / 10.0f;
        float abs_err = (line_err >= 0.0f) ? line_err : -line_err;
        stat_sq_sum  += line_err * line_err;
        stat_samples++;
        if (abs_err > stat_max_err) stat_max_err = abs_err;

        /* 误差符号翻转检测 */
        int8_t cur_sign;
        if (error_x10 > 0)       cur_sign = 1;
        else if (error_x10 < 0)  cur_sign = -1;
        else                     cur_sign = 0;
        if (stat_prev_sign != 0 && cur_sign != 0 &&
            cur_sign != stat_prev_sign) {
            stat_flips++;
        }
        if (cur_sign != 0) stat_prev_sign = cur_sign;

        /* 单X1/X8计数 */
        if (active_count == 1U) {
            if (gray_line[0] != 0U || gray_line[7] != 0U) {
                stat_x1x8++;
            }
        }
    }

    /* OLED低频刷新: 每40样本(~200ms), 仅Flag_Stop=0时更新 */
    if (Flag_Stop == 0U && (v2_call_cnt & 0x3FU) == 0U && stat_samples > 0U) {
        oval_v2_disp_rms   = (int16_t)(oval_v2_sqrtf(stat_sq_sum / (float)stat_samples) * 10.0f);
        oval_v2_disp_max   = (int16_t)(stat_max_err * 10.0f);
        oval_v2_disp_flips = (uint16_t)stat_flips;
        oval_v2_disp_x1x8  = (uint16_t)stat_x1x8;
        oval_v2_disp_lost  = (uint16_t)stat_lost;
        oval_v2_disp_clip  = (uint16_t)stat_clip;
    }

    /*--- 连续插值基速 ---*/
    {
        float base_desired;
        if (active_count == 0U) {
            base_desired = OVAL_LOST_SPEED;
            base_cmd     = 0.0f;
        } else {
            int16_t abs_x10 = (error_x10 >= 0) ? error_x10 : (int16_t)(-error_x10);
            float abs_err = (float)abs_x10 / 10.0f;

            /* 速度误差低通滤波 */
            {
                float abs_err_now = (float)abs_x10 / 10.0f;
                oval_speed_error_filtered +=
                    OVAL_SPEED_ERROR_FILTER_ALPHA *
                    (abs_err_now - oval_speed_error_filtered);
                if (oval_speed_error_filtered < 0.0f) oval_speed_error_filtered = 0.0f;
                if (oval_speed_error_filtered > 7.0f) oval_speed_error_filtered = 7.0f;
            }
            oval_speed_error_filtered_diag = oval_speed_error_filtered;

            /* 四锚点线性插值: 0→225, 2→200, 4→168, ≥6→130 (使用滤波误差) */
            {
                float fe = oval_speed_error_filtered;
                if (fe >= 6.0f) {
                    base_desired = 130.0f;
                } else if (fe >= 4.0f) {
                    base_desired = 168.0f + (130.0f - 168.0f) * (fe - 4.0f) / 2.0f;
                } else if (fe >= 2.0f) {
                    base_desired = 200.0f + (168.0f - 200.0f) * (fe - 2.0f) / 2.0f;
                } else {
                    base_desired = 225.0f + (200.0f - 225.0f) * fe / 2.0f;
                }
            }

            /* 非对称slew: 降速≤6/样本, 升速≤2/样本 */
            if (base_desired < base_cmd) {
                float delta = base_cmd - base_desired;
                if (delta > OVAL_BASE_SLEW_DOWN) delta = OVAL_BASE_SLEW_DOWN;
                base_cmd -= delta;
            } else {
                float delta = base_desired - base_cmd;
                if (delta > OVAL_BASE_SLEW_UP) delta = OVAL_BASE_SLEW_UP;
                base_cmd += delta;
            }
        }
    }

    /*--- 左右轮目标 ---*/
    left_target  = base_cmd + correction;
    right_target = base_cmd - correction;
    if (left_target  < 0.0f) left_target  = 0.0f;
    if (right_target < 0.0f) right_target = 0.0f;

    /* 极限单边外轮增强 */
    if (active_count == 1U) {
        if (gray_line[7] != 0U) {
            left_target += OVAL_EXTREME_OUTER_BOOST;
        } else if (gray_line[0] != 0U) {
            right_target += OVAL_EXTREME_OUTER_BOOST;
        }
    }

#if OVAL_Q2_AUTO_STOP_ENABLE
    /* Q2 停车/完成状态机 (在电机赋值前, 可覆盖目标) */
    {
        float left_mm  = MotorA.Current_Encoder * 1000.0f;  /* 物理左轮 mm/s */
        float right_mm = MotorB.Current_Encoder * 1000.0f;  /* 物理右轮 mm/s */
        float avg_speed = 0.5f * (left_mm >= 0.0f ? left_mm : -left_mm)
                        + 0.5f * (right_mm >= 0.0f ? right_mm : -right_mm);

        switch (oval_q2_state) {
        case Q2_STATE_APPROACH_STOP: {
            uint32_t irq_now = encoder_diag_irq_left + encoder_diag_irq_right;
            float dist_since_finish = 0.5f * (float)(irq_now - oval_q2_irq_finish_detect)
                                      * OVAL_Q2_MM_PER_IRQ;
            /* 低速循线接近停车线 */
            if (base_cmd > OVAL_Q2_APPROACH_SPEED_MM_S) {
                base_cmd = OVAL_Q2_APPROACH_SPEED_MM_S;
            }
            left_target  = base_cmd + correction;
            right_target = base_cmd - correction;
            if (left_target  < 0.0f) left_target  = 0.0f;
            if (right_target < 0.0f) right_target = 0.0f;

            if (dist_since_finish >= OVAL_Q2_STOP_AFTER_LINE_MM) {
                oval_q2_state = Q2_STATE_STOPPING;
                oval_q2_irq_stop_command = irq_now;
                oval_q2_stop_stable_cnt = 0U;
                oval_q2_stop_enter_ms = oval_v2_run_ms;
            }
            break;
        }
        case Q2_STATE_STOPPING: {
            left_target  = 0.0f;
            right_target = 0.0f;
            base_cmd     = 0.0f;
            if (avg_speed < OVAL_Q2_STOP_SPEED_THRESHOLD) {
                oval_q2_stop_stable_cnt++;
            } else {
                oval_q2_stop_stable_cnt = 0U;
            }
            if (oval_q2_stop_stable_cnt >= OVAL_Q2_STOP_STABLE_SAMPLES) {
                oval_q2_state = Q2_STATE_FINISHED;
                oval_q2_irq_stop_actual = encoder_diag_irq_left + encoder_diag_irq_right;
                oval_q2_finish_time_ms = oval_v2_run_ms;
                oval_q2_completed = 1U;
                oval_v2_running = 0U;  /* 冻结OLED时间显示 */
            }
            /* 超时兜底 */
            if (oval_q2_stop_timeout == 0U &&
                (oval_v2_run_ms - oval_q2_stop_enter_ms) > OVAL_Q2_STOP_TIMEOUT_MS) {
                oval_q2_state = Q2_STATE_FINISHED;
                oval_q2_irq_stop_actual = encoder_diag_irq_left + encoder_diag_irq_right;
                oval_q2_finish_time_ms = oval_v2_run_ms;
                oval_q2_completed = 1U;
                oval_v2_running = 0U;  /* 冻结OLED时间显示 */
                oval_q2_stop_timeout = 1U;
            }
            break;
        }
        case Q2_STATE_FINISHED: {
            left_target  = 0.0f;
            right_target = 0.0f;
            base_cmd     = 0.0f;
            break;
        }
        default:
            break;
        }
    }
#endif /* OVAL_Q2_AUTO_STOP_ENABLE */

    /* 电机赋值 */
    MotorA.Target_Encoder = left_target  * 0.001f;
    MotorB.Target_Encoder = right_target * 0.001f;
    gray_track_left_cmd   = left_target;
    gray_track_right_cmd  = right_target;
    gray_track_correction = correction;
    gray_dynamic_base_speed = base_cmd;
    gray_line_lost = (active_count == 0U) ? 1U : 0U;
    gray_curve_subzone = 0;
}
