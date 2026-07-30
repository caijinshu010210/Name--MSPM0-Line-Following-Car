/*
 * 八路灰度巡线模块驱动 (CD4051多路复用器)
 * 硬件: 8路数字灰度模块, 内部CD4051选择通道
 * 接线:
 *   OUT = PA14 (GPIO输入, 上拉)  ← CD4051 COM 输出
 *   AD0 = PB19 (GPIO输出)        ← 通道选择 A (最低位)
 *   AD1 = PA7  (GPIO输出)        ← 通道选择 B
 *   AD2 = PB24 (GPIO输出)        ← 通道选择 C (最高位)
 * 极性 (实测确认):
 *   GPIO高=1 → 黑线, GPIO低=0 → 白底
 *   gray_raw[i] = gray_line[i] = 1 → 黑线有效
 */
#ifndef _IR_GRAYSCALE8_H_
#define _IR_GRAYSCALE8_H_

#include "ti_msp_dl_config.h"

/* 8路原始值: 1=黑线, 0=白底 (GPIO实际读数) */
extern uint8_t gray_raw[8];
/* 8路循迹值: 1=检测到黑线, 0=白底 */
extern uint8_t gray_line[8];

/* 低速安全测试模式: 1=启用保守循迹参数, 0=使用正常参数 */
#define GRAY_TRACK_SAFE_TEST 1

/* 调试变量 (CCS Watch可观测) */
extern volatile int32_t gray_active_count;
extern volatile int32_t gray_weighted_sum;
extern volatile int32_t gray_line_error;
extern volatile float   gray_turn_correction;
extern volatile float   gray_left_target;
extern volatile float   gray_right_target;
extern volatile uint8_t gray_line_lost;

/* 循迹诊断变量
 * gray_curve_state: 0=STOP 1=REACQUIRE 2=STRAIGHT 3=MEDIUM 4=SHARP 5=LOST 6=ALL_BLACK
 * gray_curve_subzone: 0=CENTER 1=NEAR_CENTER 2=MEDIUM 3=SHARP
 * gray_sharp_stage: 0=NOT_SHARP 1=SHARP_ENTRY 2=SHARP_DEEP
 */
extern volatile int16_t gray_track_error;
extern volatile int16_t gray_track_error_x10;
extern volatile float   gray_track_correction;
extern volatile float   gray_track_left_cmd;
extern volatile float   gray_track_right_cmd;
extern volatile uint8_t gray_track_sensor_mask;
extern volatile uint8_t gray_curve_state;
extern volatile uint8_t gray_curve_subzone;
extern volatile uint8_t gray_track_first_active;
extern volatile uint8_t gray_track_last_active;
extern volatile uint8_t gray_track_active_span;
extern volatile float   gray_dynamic_base_speed;
extern volatile float   gray_correction_gain_scale;
extern volatile uint8_t gray_edge_sensor_active;

/* 重捕获诊断变量 */
extern volatile uint8_t gray_reacquire_cycles;
extern volatile uint8_t gray_target_curve_state;

/* 斜坡限制诊断变量 */
extern volatile float   gray_raw_left_cmd;
extern volatile float   gray_raw_right_cmd;
extern volatile uint8_t gray_cmd_slew_active;

/* 急弯分级诊断变量 */
extern volatile uint8_t gray_sharp_stage;         /* 0=NOT_SHARP 1=SHARP_ENTRY 2=SHARP_DEEP */
extern volatile uint8_t gray_edge_persist_cycles;  /* 边缘传感器持续有效周期数 */
extern volatile uint8_t gray_edge_release_cycles;  /* 边缘传感器持续无效周期数 */

/* 机械误差补偿诊断变量 */
extern volatile int8_t  gray_turn_direction;        /* -1=左转 0=直行 +1=右转 */
extern volatile float   gray_turn_gain;             /* 本周期方向增益 */
extern volatile float   gray_correction_before_trim; /* 补偿前correction */
extern volatile float   gray_correction_after_trim;  /* 补偿后correction(限幅后) */
extern volatile uint8_t gray_temp_mech_comp_active;  /* 补偿是否激活 */

/* 左右90度直角弯入口被动诊断变量 */
extern volatile uint8_t  gray_corner_diag_candidate;
extern volatile uint8_t  gray_corner_diag_persist_cycles;
extern volatile uint8_t  gray_corner_diag_latched;
extern volatile uint8_t  gray_corner_diag_rearm_cycles;
extern volatile uint32_t gray_corner_diag_event_count;
extern volatile uint32_t gray_corner_diag_cancel_count;
extern volatile uint8_t  gray_corner_diag_last_event_mask;
extern volatile int8_t   gray_corner_diag_last_event_direction; /* +1=左转, -1=右转 */
extern volatile uint8_t  gray_corner_diag_armed; /* 中心窄线稳定后允许新角点 */
extern volatile uint8_t  corner_candidate_score_left;
extern volatile uint8_t  corner_candidate_score_right;
extern volatile uint8_t  gray_mask_raw;
extern volatile uint8_t  gray_mask_normalized;
extern volatile uint8_t  corner_candidate_left;
extern volatile uint8_t  corner_candidate_right;
extern volatile uint8_t  corner_candidate_history_left;
extern volatile uint8_t  corner_candidate_history_right;
extern volatile uint8_t  corner_candidate_hits_left;
extern volatile uint8_t  corner_candidate_hits_right;
extern volatile uint8_t  corner_candidate_age;
extern volatile uint8_t  corner_latched;
extern volatile uint8_t  corner_latch_reason;
extern volatile uint32_t corner_normal_latch_count;
extern volatile uint32_t corner_white_bridge_latch_count;
extern volatile uint32_t corner_candidate_reject_count;
extern volatile uint32_t line_lost_count;

#define CORNER_LATCH_REASON_NONE         0U
#define CORNER_LATCH_REASON_NORMAL_3_OF_5 1U
#define CORNER_LATCH_REASON_WHITE_BRIDGE  2U

/* 角点事件至首次全白的被动时序诊断变量 */
extern volatile uint8_t  gray_corner_diag_sequence_active;
extern volatile uint16_t gray_corner_diag_cycles_since_event;
extern volatile uint8_t  gray_corner_diag_last_nonwhite_mask;
extern volatile uint8_t  gray_corner_diag_white_streak;
extern volatile uint8_t  gray_corner_diag_white_captured;
extern volatile uint16_t gray_corner_diag_first_white_cycles;
extern volatile uint16_t gray_corner_diag_white_confirm_cycles;
extern volatile uint8_t  gray_corner_diag_pre_white_mask;
extern volatile uint32_t gray_corner_diag_white_capture_count;
extern volatile uint32_t gray_corner_diag_sequence_timeout_count;

/* 稳定直线巡航诊断 */
extern volatile uint8_t  gray_straight_cruise_active;
extern volatile uint8_t  gray_straight_cruise_stable_cycles;
extern volatile uint32_t gray_straight_cruise_entry_count;
extern volatile uint32_t gray_straight_cruise_exit_count;

/* MEDIUM退出恢复诊断 */
extern volatile uint8_t  gray_medium_recovery_active;
extern volatile uint8_t  gray_medium_recovery_cycles;
extern volatile uint32_t gray_medium_recovery_entry_count;
extern volatile uint32_t gray_medium_recovery_cancel_count;

/* 传感器抽象帧: 每完成一次完整8路扫描后更新, 旧控制路径继续使用原有变量 */
typedef struct {
    uint8_t  raw[8];           /* gray_line[8] 快照, 1=黑线 */
    uint8_t  channel_count;    /* 固定8 */
    uint8_t  active_count;     /* 黑线探头数量 */
    uint8_t  valid;            /* active_count>0 */
    int16_t  error_x10;        /* weighted_sum*10/active_count */
    int32_t  legacy_error;     /* gray_line_error 原值 */
    uint32_t sample_seq;       /* 完整扫描递增 */
} TrackSensorFrame;

extern volatile TrackSensorFrame sensor_frame;

void Gray8_Init(void);
void Gray8_ReadAll(uint8_t result[8]);
void Gray8_LineTrack(void);
void Gray8_OvalTrack(void);   /* H题椭圆连续PD循迹 (V1四档状态机) */
void Gray8_OvalTrack_V2(void); /* H题椭圆连续PD循迹 (V2连续插值) */

/* V2 OLED遥测 */
extern volatile uint32_t oval_v2_run_ms;
extern volatile uint8_t  oval_v2_running;
extern volatile int16_t  oval_v2_disp_rms;
extern volatile int16_t  oval_v2_disp_max;
extern volatile uint16_t oval_v2_disp_flips;
extern volatile uint16_t oval_v2_disp_x1x8;
extern volatile uint16_t oval_v2_disp_lost;
extern volatile uint16_t oval_v2_disp_clip;

/* Q2自动停车诊断 */
extern volatile uint32_t oval_v2_diag_scan_seq;
extern volatile uint8_t  oval_q2_diag_current_mask;
extern volatile uint8_t  oval_q2_diag_peak_active;
extern volatile uint8_t  oval_q2_diag_peak_span;
extern volatile uint8_t  oval_q2_diag_peak_mask;
extern volatile uint16_t oval_q2_diag_pattern_hits;
extern volatile uint8_t  oval_q2_state;
extern volatile uint8_t  oval_q2_finish_pattern;
extern volatile uint8_t  oval_q2_start_clear_cnt;
extern volatile uint8_t  oval_q2_finish_confirm_cnt;
extern volatile float    oval_q2_distance_mm;
extern volatile uint32_t oval_q2_finish_time_ms;
extern volatile uint8_t  oval_q2_completed;
extern volatile uint8_t  oval_q2_latched_active;
extern volatile uint8_t  oval_q2_latched_span;
extern volatile uint8_t  oval_q2_latched_mask;
extern volatile uint32_t oval_q2_latched_time_ms;
extern volatile uint16_t oval_q2_latched_distance;
extern volatile float    oval_curve_bias;
extern volatile uint8_t  oval_curve_bias_active;
extern volatile uint8_t  oval_curve_bias_confirm_cnt;
extern volatile uint16_t oval_curve_bias_entry_count;
extern volatile float    oval_straight_trim_diag;
extern volatile uint8_t  oval_straight_trim_active_diag;
extern volatile uint16_t oval_straight_trim_entry_count;
extern volatile float    oval_speed_error_filtered_diag;
void Gray8_EnterReacquire(void);
void Gray8_CornerResetAfterTurn(void);
uint8_t Gray8_PostTurnIsCentered(void);
void Gray8_GetPostTurnAlignCommands(float base_speed,
                                    float *left_cmd,
                                    float *right_cmd);

#endif
