/*
 * 电机控制核心模块头文件
 */
#ifndef __CONTROL_H
#define __CONTROL_H
#include "board.h"

extern int Sensor_Left, Sensor_Middle, Sensor_Right, Sensor;

/* 编码器参数 */
#define EncoderMultiples    2           // 编码器倍频数
#define CONTROL_FREQUENCY   200         // 控制频率 (Hz)
#define Black_WheelDiameter 0.065f      // 轮子直径 (m)
#define Perimeter           0.204203519 // 轮子周长 (m)
#define MOTOR_GEAR_RATIO    28.0f       // 电机减速比
#define ENCODER_RESOLUTION  13.0f       // 编码器线数
#define Wheelspacing        0.1610f     // 轮距 (m)
#define PI                  3.1415926

/*
 * 电机参数结构体
 * Current_Encoder: 当前实际速度 (m/s)
 * Motor_Pwm:      当前PWM值
 * Target_Encoder:  目标速度 (m/s)
 */
typedef struct {
    float Current_Encoder;
    float Motor_Pwm;
    float Target_Encoder;
    float Velocity;
} Motor_parameter;

/* 编码器数据结构体 */
typedef struct {
    int A;
    int B;
} Encoder;

/* 全局变量声明 */
extern float Move_X, Move_Z;
extern Encoder OriginalEncoder;
extern Motor_parameter MotorA, MotorB;
extern float Voltage_Count, Voltage_All, Voltage;
extern float Velocity_KP, Velocity_KI;
extern volatile int Run_Mode;

/* 主动90度直角转弯状态 */
#define CORNER_STATE_IDLE        0U
#define CORNER_STATE_WAIT_WHITE  1U
#define CORNER_STATE_ADVANCE     2U
#define CORNER_STATE_TURN_FAST   3U
#define CORNER_STATE_TURN_SLOW   4U
#define CORNER_STATE_POST_TURN_STOP  5U
#define CORNER_STATE_POST_TURN_ALIGN 6U
#define CORNER_STATE_POST_REACQUIRE  CORNER_STATE_POST_TURN_ALIGN
#define CORNER_STATE_REACQUIRE_FAILED 7U
#define CORNER_STATE_ABORT_STOP      8U
#define CORNER_STATE_ALIGN CORNER_STATE_POST_REACQUIRE

#define CORNER_EXIT_NONE             0U
#define CORNER_EXIT_ANGLE_REACHED    1U
#define CORNER_EXIT_LINE_REACQUIRED  2U
#define CORNER_EXIT_TIMEOUT          3U
#define CORNER_EXIT_MPU_ERROR        4U
#define CORNER_EXIT_FLAG_STOP        5U
#define CORNER_EXIT_ALL_BLACK        6U
#define CORNER_EXIT_ADVANCE_TIMEOUT  7U
#define CORNER_EXIT_REACQUIRE_TIMEOUT 8U

/* Final motor-command owner diagnostics. */
#define CONTROL_OWNER_NONE             0U
#define CONTROL_OWNER_NORMAL_TRACK     1U
#define CONTROL_OWNER_NORMAL_LINE_LOST 2U
#define CONTROL_OWNER_CORNER_ADVANCE   3U
#define CONTROL_OWNER_CORNER_TURN      4U
#define CONTROL_OWNER_POST_TURN_ALIGN  5U
#define CONTROL_OWNER_SAFETY_STOP      6U

/* Stop reason diagnostics; normal line loss never owns Flag_Stop. */
#define STOP_REASON_NONE                     0U
#define STOP_REASON_NORMAL_LINE_LOST         1U
#define STOP_REASON_POST_TURN_SEARCH_TIMEOUT 2U
#define STOP_REASON_USER_STOP                3U
#define STOP_REASON_SENSOR_FAULT             4U
#define STOP_REASON_SAFETY_STOP              5U

#define CORNER_TRANSITION_NONE          0U
#define CORNER_TRANSITION_LATCHED       1U
#define CORNER_TRANSITION_ADVANCE_DONE  2U
#define CORNER_TRANSITION_ANGLE_DONE    3U
#define CORNER_TRANSITION_LINE_CENTERED 4U
#define CORNER_TRANSITION_RECOVER_LINE  5U
#define CORNER_TRANSITION_TIMEOUT       6U
#define CORNER_TRANSITION_SAFETY        7U

/* SUB20攻速版开关: 置1启用全部SUB20参数, 置0恢复原稳定基线 */
#define SUB20_PROFILE 0

/* 左右轮等PWM机械校准模式: 1=启用校准, 0=正式循迹 */
#define MOTOR_EQUAL_PWM_CAL_ENABLE 1

/* 角点确认后的直行前移参数；距离按5 mm步进调整。 */
#define CORNER_ADVANCE_DISTANCE_MM 256.0f  /* 大底盘+100mm */
#define CORNER_ADVANCE_SPEED_MM_S  150.0f
#define CORNER_ADVANCE_TIMEOUT_MS  2400U
#define CORNER_REACQUIRE_SPEED_MM_S 77.0f
#define CORNER_REACQUIRE_MAX_DISTANCE_MM 120.0f
#define CORNER_REACQUIRE_TIMEOUT_MS 2000U

/* 保留原有Watch名称和兼容宏 */
#define RIGHT_ANGLE_STATE_IDLE          CORNER_STATE_IDLE
#define RIGHT_ANGLE_STATE_TURNING       CORNER_STATE_TURN_FAST
#define RIGHT_ANGLE_STATE_COMPLETE_STOP CORNER_STATE_ALIGN
#define RIGHT_ANGLE_STATE_ABORT_STOP    CORNER_STATE_ABORT_STOP

#define RIGHT_ANGLE_ABORT_NONE      CORNER_EXIT_NONE
#define RIGHT_ANGLE_ABORT_FLAG_STOP CORNER_EXIT_FLAG_STOP
#define RIGHT_ANGLE_ABORT_MPU_ERROR CORNER_EXIT_MPU_ERROR
#define RIGHT_ANGLE_ABORT_TIMEOUT   CORNER_EXIT_TIMEOUT
#define RIGHT_ANGLE_ABORT_ALL_BLACK CORNER_EXIT_ALL_BLACK

#define RIGHT_ANGLE_DIRECTION_NONE   0
#define RIGHT_ANGLE_DIRECTION_LEFT   1
#define RIGHT_ANGLE_DIRECTION_RIGHT (-1)

extern volatile uint8_t  right_angle_state;
extern volatile float    right_angle_start_yaw;
extern volatile float    right_angle_delta_yaw;
extern volatile float    right_angle_target_left;
extern volatile float    right_angle_target_right;
extern volatile uint32_t right_angle_complete_count;
extern volatile uint32_t right_angle_timeout_count;
extern volatile uint8_t  right_angle_abort_reason;
extern volatile int8_t   right_angle_direction;
extern volatile uint32_t right_angle_left_complete_count;
extern volatile uint32_t right_angle_right_complete_count;
extern volatile uint32_t right_angle_left_timeout_count;
extern volatile uint32_t right_angle_right_timeout_count;

/* 主动角点状态机诊断变量 */
extern volatile uint8_t  corner_state;
extern volatile int8_t   corner_direction;
extern volatile uint8_t  corner_entry_mask;
extern volatile float    corner_yaw_start;
extern volatile float    corner_yaw_delta;
extern volatile float    corner_progress_deg;
extern volatile uint16_t corner_elapsed_cycles;
extern volatile uint8_t  corner_exit_reason;
extern volatile float    corner_left_cmd;
extern volatile float    corner_right_cmd;
extern volatile uint32_t corner_event_count;
extern volatile float    corner_advance_target_mm;
extern volatile float    corner_advance_actual_mm;
extern volatile uint32_t corner_advance_left_pulses;
extern volatile uint32_t corner_advance_right_pulses;
extern volatile uint32_t corner_advance_elapsed_ms;
extern volatile uint8_t  corner_advance_done;
extern volatile uint8_t  corner_advance_timeout;
extern volatile uint32_t corner_advance_timeout_count;
extern volatile uint8_t  corner_candidate_mask;
extern volatile float    corner_yaw_start_deg;
extern volatile float    corner_yaw_delta_deg;
extern volatile uint8_t  corner_reacquire_cycles;
extern volatile uint32_t corner_reacquire_success_count;
extern volatile uint32_t corner_reacquire_timeout_count;
extern volatile float    corner_reacquire_actual_mm;
extern volatile uint32_t corner_reacquire_elapsed_ms;
extern volatile uint8_t  corner_abort_reason;
extern volatile uint8_t  corner_turn_complete_mask;
extern volatile uint8_t  corner_event_consumed;
extern volatile float    corner_advance_left_mm;
extern volatile float    corner_advance_right_mm;
extern volatile float    corner_yaw_progress;
extern volatile uint8_t  post_turn_mask;
extern volatile uint8_t  post_turn_center_stable_count;
extern volatile uint32_t post_turn_edge_recovery_count;
extern volatile uint8_t  corner_previous_state;
extern volatile uint8_t  corner_sequence_active;
extern volatile uint8_t  stop_reason;
extern volatile uint8_t  control_command_owner;
extern volatile int32_t  control_last_pwm_left;
extern volatile int32_t  control_last_pwm_right;
extern volatile uint32_t post_turn_search_count;
extern volatile uint32_t post_turn_timeout_count;
extern volatile uint32_t normal_line_lost_count;
extern volatile uint32_t corner_transition_error_count;
extern volatile uint8_t  corner_last_transition_reason;
extern volatile uint32_t corner_invalid_transition_count;
extern volatile uint32_t control_multi_owner_conflict_count;
extern volatile float    requested_left_speed;
extern volatile float    requested_right_speed;
extern volatile int32_t  applied_left_pwm;
extern volatile int32_t  applied_right_pwm;

/* 16项循环事件记录 (不打印, CCS Watch可观测) */
#define CORNER_EVENT_LOG_SIZE 16U
typedef struct {
    uint16_t cycle;          /* timer0_isr_count低16位 */
    uint8_t  raw_mask;       /* gray_mask_raw */
    uint8_t  norm_mask;      /* gray_mask_normalized */
    int8_t   cand_dir;       /* candidate_direction (gray_corner_diag_update) */
    uint8_t  cand_score_l;   /* corner_candidate_score_left */
    uint8_t  cand_score_r;   /* corner_candidate_score_right */
    int8_t   corner_dir;     /* corner_direction */
    uint8_t  prev_state;     /* corner_previous_state */
    uint8_t  new_state;      /* corner_state */
    uint8_t  stop_reason;    /* stop_reason快照 */
    uint8_t  cmd_owner;      /* control_command_owner */
    int16_t  left_target;    /* requested_left_speed (mm/s, 钳位±32767) */
    int16_t  right_target;   /* requested_right_speed (mm/s, 钳位±32767) */
} corner_event_log_entry_t;

extern volatile corner_event_log_entry_t corner_event_log[CORNER_EVENT_LOG_SIZE];
extern volatile uint8_t corner_event_log_index;
extern volatile uint8_t corner_event_log_full;

/* 单圈分项快照 (CCS Watch: cycles×5=ms) */
typedef struct {
    uint32_t total;
    uint32_t track_center;
    uint32_t track_near;
    uint32_t track_medium;
    uint32_t track_sharp;
    uint32_t candidate;
    uint32_t advance;
    uint32_t turn_fast;
    uint32_t turn_slow;
    uint32_t align;
    uint32_t unclassified;
    uint32_t error_cycles;  /* |total - sum| */
} timing_lap_snapshot_t;

/* 统一状态耗时统计 (基于timer0_isr_count, 200Hz)
 * 启动→首个角点跳过(建参考)→此后每4边=1圈。
 * Flag_Stop 1→0: 清零重计; 0→1: 暂停。 */
extern volatile uint8_t  timing_active;
extern volatile uint8_t  timing_pending_ref;    /* 等待首个角点建参考点 */
extern volatile uint32_t timing_state_enter_count;
/* 全程累计 */
extern volatile uint32_t timing_total_cycles;
extern volatile uint32_t timing_track_center_cycles;
extern volatile uint32_t timing_track_near_cycles;
extern volatile uint32_t timing_track_medium_cycles;
extern volatile uint32_t timing_track_sharp_cycles;
extern volatile uint32_t timing_candidate_cycles;
extern volatile uint32_t timing_advance_cycles;
extern volatile uint32_t timing_turn_fast_cycles;
extern volatile uint32_t timing_turn_slow_cycles;
extern volatile uint32_t timing_align_cycles;
extern volatile uint32_t timing_unclassified_cycles;
/* 按边/圈 */
extern volatile uint32_t timing_edge_cycles[40];
extern volatile uint8_t  timing_edge_index;
extern volatile uint32_t timing_edge_start_count;
extern volatile uint8_t  timing_edge_in_lap;     /* 当前圈内已完成的边数(0..3) */
extern volatile timing_lap_snapshot_t timing_lap[10];
extern volatile uint8_t  timing_lap_count;

/* 函数声明 */
void Get_Velocity_From_Encoder(int Encoder1, int Encoder2);
void Get_Target_Encoder(float Vx, float Vz);
int Incremental_PI_Left(float Encoder, float Target);
int Incremental_PI_Right(float Encoder, float Target);
int Turn_Off(void);
int myabs(int a);
void Get_RC(void);
void Key(void);
void TIMER0_PollService(void);

#endif
