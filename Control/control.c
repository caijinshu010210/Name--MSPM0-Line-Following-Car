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

volatile uint8_t  right_angle_state          = RIGHT_ANGLE_STATE_IDLE;
volatile float    right_angle_start_yaw      = 0.0f;
volatile float    right_angle_delta_yaw      = 0.0f;
volatile float    right_angle_target_left    = 0.0f;
volatile float    right_angle_target_right   = 0.0f;
volatile uint32_t right_angle_complete_count = 0U;
volatile uint32_t right_angle_timeout_count  = 0U;
volatile uint8_t  right_angle_abort_reason   = RIGHT_ANGLE_ABORT_NONE;
volatile int8_t   right_angle_direction      = RIGHT_ANGLE_DIRECTION_NONE;
volatile uint32_t right_angle_left_complete_count  = 0U;
volatile uint32_t right_angle_right_complete_count = 0U;
volatile uint32_t right_angle_left_timeout_count   = 0U;
volatile uint32_t right_angle_right_timeout_count  = 0U;

volatile uint8_t  corner_state          = CORNER_STATE_IDLE;
volatile int8_t   corner_direction      = RIGHT_ANGLE_DIRECTION_NONE;
volatile uint8_t  corner_entry_mask     = 0U;
volatile float    corner_yaw_start      = 0.0f;
volatile float    corner_yaw_delta      = 0.0f;
volatile float    corner_progress_deg   = 0.0f;
volatile uint16_t corner_elapsed_cycles = 0U;
volatile uint8_t  corner_exit_reason    = CORNER_EXIT_NONE;
volatile float    corner_left_cmd       = 0.0f;
volatile float    corner_right_cmd      = 0.0f;
volatile uint32_t corner_event_count    = 0U;
volatile float    corner_advance_target_mm = CORNER_ADVANCE_DISTANCE_MM;
volatile float    corner_advance_actual_mm = 0.0f;
volatile uint32_t corner_advance_left_pulses = 0U;
volatile uint32_t corner_advance_right_pulses = 0U;
volatile uint32_t corner_advance_elapsed_ms = 0U;
volatile uint8_t  corner_advance_done = 0U;
volatile uint8_t  corner_advance_timeout = 0U;
volatile uint32_t corner_advance_timeout_count = 0U;
volatile uint8_t  corner_candidate_mask = 0U;
volatile float    corner_yaw_start_deg = 0.0f;
volatile float    corner_yaw_delta_deg = 0.0f;
volatile uint8_t  corner_reacquire_cycles = 0U;
volatile uint32_t corner_reacquire_success_count = 0U;
volatile uint32_t corner_reacquire_timeout_count = 0U;
volatile float    corner_reacquire_actual_mm = 0.0f;
volatile uint32_t corner_reacquire_elapsed_ms = 0U;
volatile uint8_t  corner_abort_reason = CORNER_EXIT_NONE;
volatile uint8_t  corner_turn_complete_mask = 0U;
volatile uint8_t  corner_event_consumed = 0U;
volatile float    corner_advance_left_mm = 0.0f;
volatile float    corner_advance_right_mm = 0.0f;
volatile float    corner_yaw_progress = 0.0f;
volatile uint8_t  post_turn_mask = 0U;
volatile uint8_t  post_turn_center_stable_count = 0U;
volatile uint32_t post_turn_edge_recovery_count = 0U;
volatile uint8_t  corner_previous_state = CORNER_STATE_IDLE;
volatile uint8_t  corner_sequence_active = 0U;
volatile uint8_t  stop_reason = STOP_REASON_NONE;
volatile uint8_t  control_command_owner = CONTROL_OWNER_NONE;
volatile int32_t  control_last_pwm_left = 0;
volatile int32_t  control_last_pwm_right = 0;
volatile uint32_t post_turn_search_count = 0U;
volatile uint32_t post_turn_timeout_count = 0U;
volatile uint32_t normal_line_lost_count = 0U;
volatile uint32_t corner_transition_error_count = 0U;
volatile uint8_t  corner_last_transition_reason = CORNER_TRANSITION_NONE;
volatile uint32_t corner_invalid_transition_count = 0U;
volatile uint32_t control_multi_owner_conflict_count = 0U;
volatile float    requested_left_speed = 0.0f;
volatile float    requested_right_speed = 0.0f;
volatile int32_t  applied_left_pwm = 0;
volatile int32_t  applied_right_pwm = 0;

/* 16项循环事件记录 (CCS Watch可观测, 无printf) */
volatile corner_event_log_entry_t corner_event_log[CORNER_EVENT_LOG_SIZE];
volatile uint8_t corner_event_log_index = 0U;
volatile uint8_t corner_event_log_full  = 0U;

static void corner_event_log_append(void)
{
    uint8_t idx = corner_event_log_index;
    float ls, rs;

    corner_event_log[idx].cycle       = (uint16_t)(timer0_isr_count & 0xFFFFU);
    corner_event_log[idx].raw_mask    = gray_mask_raw;
    corner_event_log[idx].norm_mask   = gray_mask_normalized;
    corner_event_log[idx].cand_dir    = corner_candidate_left ? (int8_t)1 :
                                        corner_candidate_right ? (int8_t)-1 : (int8_t)0;
    corner_event_log[idx].cand_score_l = corner_candidate_score_left;
    corner_event_log[idx].cand_score_r = corner_candidate_score_right;
    corner_event_log[idx].corner_dir  = corner_direction;
    corner_event_log[idx].prev_state  = corner_previous_state;
    corner_event_log[idx].new_state   = corner_state;
    corner_event_log[idx].stop_reason = stop_reason;
    corner_event_log[idx].cmd_owner   = control_command_owner;

    ls = requested_left_speed;
    rs = requested_right_speed;
    if (ls > 32767.0f) ls = 32767.0f;
    if (ls < -32768.0f) ls = -32768.0f;
    if (rs > 32767.0f) rs = 32767.0f;
    if (rs < -32768.0f) rs = -32768.0f;
    corner_event_log[idx].left_target  = (int16_t)ls;
    corner_event_log[idx].right_target = (int16_t)rs;

    corner_event_log_index = (idx + 1U) % CORNER_EVENT_LOG_SIZE;
    if (corner_event_log_index == 0U) {
        corner_event_log_full = 1U;
    }
}

/* 统一状态耗时统计 (基于timer0_isr_count, 200Hz) */
volatile uint8_t  timing_active             = 0U;
volatile uint8_t  timing_pending_ref        = 0U;
volatile uint32_t timing_state_enter_count  = 0U;
volatile uint32_t timing_total_cycles        = 0U;
volatile uint32_t timing_track_center_cycles = 0U;
volatile uint32_t timing_track_near_cycles   = 0U;
volatile uint32_t timing_track_medium_cycles = 0U;
volatile uint32_t timing_track_sharp_cycles  = 0U;
volatile uint32_t timing_candidate_cycles    = 0U;
volatile uint32_t timing_advance_cycles      = 0U;
volatile uint32_t timing_turn_fast_cycles    = 0U;
volatile uint32_t timing_turn_slow_cycles    = 0U;
volatile uint32_t timing_align_cycles        = 0U;
volatile uint32_t timing_unclassified_cycles = 0U;
volatile uint32_t timing_edge_cycles[40];
volatile uint8_t  timing_edge_index          = 0U;
volatile uint32_t timing_edge_start_count    = 0U;
volatile uint8_t  timing_edge_in_lap         = 0U;
volatile timing_lap_snapshot_t timing_lap[10];
volatile uint8_t  timing_lap_count           = 0U;

/* 等PWM机械校准模式结果存储 (file-scope, OLED可读) */
#if MOTOR_EQUAL_PWM_CAL_ENABLE
volatile uint16_t cal_pwm_percent[4]    = {15, 20, 25, 30};
volatile int32_t  cal_diff_permille[4]  = {0, 0, 0, 0};  /* D_permille: (R-L)*2000/(R+L), 正=右轮快 */
volatile uint8_t  cal_result_valid[4]   = {0, 0, 0, 0};
volatile uint8_t  vs_cal_state      = 0U;
volatile uint8_t  vs_cal_step       = 0U;
volatile uint32_t vs_cal_elapsed_ms = 0U;
volatile uint16_t vs_cal_pwm_raw    = 0U;
volatile int16_t  vs_cal_left_spd   = 0;
volatile int16_t  vs_cal_right_spd  = 0;
volatile int32_t  vs_cal_left_cnt   = 0;
volatile int32_t  vs_cal_right_cnt  = 0;
volatile int16_t  vs_cal_diff       = 0;
volatile uint16_t vs_cal_completed  = 0U;
volatile int32_t  cal_left_delta_r[4]  = {0, 0, 0, 0};
volatile int32_t  cal_right_delta_r[4] = {0, 0, 0, 0};
#endif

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

#if SUB20_PROFILE
#define CORNER_FAST_OUTER_TARGET_MM_S 210.0f
#define CORNER_SLOW_OUTER_TARGET_MM_S  72.0f   /* 旧值, 被SUB20拆分替代 */
#define CORNER_GYRO_SLOW_MM_S         104.0f   /* SUB20: 陀螺仪慢转段(73-80°) */
#define CORNER_DIRECT_SPEED_MM_S       88.0f   /* SUB20: DIRECT搜索新边 */
#define CORNER_DIRECT_FWD_MM_S        100.0f   /* SUB20: 居中后对称前进确认 */
#else
#define CORNER_FAST_OUTER_TARGET_MM_S 150.0f
#define CORNER_SLOW_OUTER_TARGET_MM_S  72.0f
#endif
#define CORNER_FAST_END_DEG             73.0f
#define CORNER_ANGLE_TARGET_DEG         82.0f
#define CORNER_TIMEOUT_CYCLES          400U
#define CORNER_ALIGN_STABLE_CYCLES       3U

static uint32_t right_angle_mpu_error_count_at_start = 0U;
static uint32_t corner_advance_start_left_pulses = 0U;
static uint8_t  preturn_active = 0U;  /* ADVANCE 66mm后前进圆弧已启动 */
#if SUB20_PROFILE
static uint8_t  turn_direct_fwd = 0U;  /* SUB20 DIRECT: 100/100前进确认模式 */
#endif
static uint32_t corner_advance_start_right_pulses = 0U;
static uint32_t corner_reacquire_start_left_pulses = 0U;
static uint32_t corner_reacquire_start_right_pulses = 0U;

#define CORNER_ENCODER_MM_PER_PULSE \
    ((Perimeter * 1000.0f) / (EncoderMultiples * ENCODER_RESOLUTION * MOTOR_GEAR_RATIO))

static void Reset_Incremental_PI_State(void)
{
    pi_left_pwm        = 0.0f;
    pi_left_last_bias  = 0.0f;
    pi_right_pwm       = 0.0f;
    pi_right_last_bias = 0.0f;
}

static uint8_t Corner_Transition_Is_Valid(uint8_t from, uint8_t to)
{
    if (from == to) return 1U;
    if ((from == CORNER_STATE_IDLE) && (to == CORNER_STATE_ADVANCE)) return 1U;
    if ((from == CORNER_STATE_ADVANCE) && (to == CORNER_STATE_TURN_FAST)) return 1U;
    if ((from == CORNER_STATE_TURN_FAST) && (to == CORNER_STATE_TURN_SLOW)) return 1U;
    if (((from == CORNER_STATE_TURN_FAST) || (from == CORNER_STATE_TURN_SLOW)) &&
        (to == CORNER_STATE_POST_TURN_ALIGN)) return 1U;
    if ((from == CORNER_STATE_POST_TURN_ALIGN) &&
        ((to == CORNER_STATE_IDLE) || (to == CORNER_STATE_REACQUIRE_FAILED))) return 1U;
    if ((from == CORNER_STATE_REACQUIRE_FAILED) &&
        (to == CORNER_STATE_POST_TURN_ALIGN)) return 1U;
    if ((from == CORNER_STATE_ABORT_STOP) &&
        (to == CORNER_STATE_IDLE)) return 1U;
    if (to == CORNER_STATE_ABORT_STOP) return 1U;
    return 0U;
}

static void Corner_Set_State(uint8_t state, uint8_t reason)
{
    if (Corner_Transition_Is_Valid(corner_state, state) == 0U) {
        corner_invalid_transition_count++;
        corner_transition_error_count++;
    }
    corner_previous_state = corner_state;
    right_angle_state = state;
    corner_state = state;
    corner_sequence_active = (state == CORNER_STATE_IDLE) ? 0U : 1U;
    corner_last_transition_reason = reason;
}

static void Control_Claim_Command_Owner(uint8_t owner)
{
    if ((control_command_owner != CONTROL_OWNER_NONE) &&
        (control_command_owner != owner)) {
        control_multi_owner_conflict_count++;
    }
    control_command_owner = owner;
}

static void Corner_Set_Commands(float physical_left_mm_s, float physical_right_mm_s)
{
    corner_left_cmd = physical_left_mm_s;
    corner_right_cmd = physical_right_mm_s;
    right_angle_target_left = physical_left_mm_s;
    right_angle_target_right = physical_right_mm_s;

    /* 物理左轮=MotorB/Set_PWM参数1，物理右轮=MotorA/参数2。 */
    MotorB.Target_Encoder = physical_left_mm_s * 0.001f;
    MotorA.Target_Encoder = physical_right_mm_s * 0.001f;
    requested_left_speed = physical_left_mm_s;
    requested_right_speed = physical_right_mm_s;
}

static uint8_t Corner_Any_Valid_Line(void)
{
    return ((gray_track_sensor_mask != 0x00U) &&
            (gray_track_sensor_mask != 0xFFU)) ? 1U : 0U;
}

static void Corner_Begin_Advance(void)
{
    preturn_active = 0U;
    corner_advance_target_mm = CORNER_ADVANCE_DISTANCE_MM;
    corner_advance_actual_mm = 0.0f;
    corner_advance_left_pulses = 0U;
    corner_advance_right_pulses = 0U;
    corner_advance_left_mm = 0.0f;
    corner_advance_right_mm = 0.0f;
    corner_advance_start_left_pulses = encoder_diag_irq_left;
    corner_advance_start_right_pulses = encoder_diag_irq_right;
    corner_advance_elapsed_ms = 0U;
    corner_advance_done = 0U;
    corner_advance_timeout = 0U;
    corner_yaw_start = 0.0f;
    right_angle_start_yaw = 0.0f;
    corner_yaw_delta = 0.0f;
    right_angle_delta_yaw = 0.0f;
    corner_progress_deg = 0.0f;
    corner_elapsed_cycles = 0U;
    right_angle_mpu_error_count_at_start = mpu_diag_read_error_count;
    Reset_Incremental_PI_State();
    if (stop_reason == STOP_REASON_NORMAL_LINE_LOST) {
        stop_reason = STOP_REASON_NONE;
    }
    Corner_Set_State(CORNER_STATE_ADVANCE, CORNER_TRANSITION_LATCHED);
}

static void Right_Angle_Lock_Stop(uint8_t exit_reason)
{
    Corner_Set_State(CORNER_STATE_ABORT_STOP, CORNER_TRANSITION_SAFETY);
    corner_exit_reason = exit_reason;
    corner_abort_reason = exit_reason;
    right_angle_abort_reason = exit_reason;
    corner_left_cmd = 0.0f;
    corner_right_cmd = 0.0f;
    right_angle_target_left = 0.0f;
    right_angle_target_right = 0.0f;
    MotorA.Target_Encoder = 0.0f;
    MotorB.Target_Encoder = 0.0f;
    MotorA.Motor_Pwm = 0.0f;
    MotorB.Motor_Pwm = 0.0f;
    Reset_Incremental_PI_State();

    if (exit_reason == CORNER_EXIT_FLAG_STOP) {
        stop_reason = STOP_REASON_USER_STOP;
    } else if (exit_reason == CORNER_EXIT_MPU_ERROR) {
        stop_reason = STOP_REASON_SENSOR_FAULT;
    } else {
        stop_reason = STOP_REASON_SAFETY_STOP;
    }
}

/*
 * 定时器0中断服务函数 (5ms周期, 200Hz)
 * 功能: 按键扫描、LED闪烁、编码器读取、运动控制、PI计算、PWM输出
 */
void TIMER_0_INST_IRQHandler(void) {
    UserKeyState_t ks = USEKEY_stateless;
    uint8_t hard_stop = 0U;
    uint8_t corner_drive_active = 0U;
    uint8_t corner_stop_this_cycle = 0U;
    uint32_t corner_event_count_before = 0U;

    timer0_irq_entry_count++;  /* 诊断: CPU进入ISR即+1, 放在任何IIDX判断之前 */
    switch (DL_TimerG_getPendingInterrupt(TIMER_0_INST)) {
        case DL_TIMER_IIDX_ZERO:
            timer0_isr_count++;  /* 诊断: ISR执行计数 */
            control_command_owner = CONTROL_OWNER_NONE;
            MPU6050_Tick5ms();    /* 仅产生100Hz采样到期标志, 不访问I2C */

            /* 按键扫描: key_scan(200Hz)非阻塞状态机统一处理单击/双击 */
            {
                ks = key_scan(200);
                key_pa25_raw = (DL_GPIO_readPins(KEY_PORT, KEY_key_PIN) & KEY_key_PIN) ? 1 : 0;
                if (ks == USEKEY_single_click) {
                    Flag_Stop = !Flag_Stop;
                    key_pa25_press_count++;
                    if (!Flag_Stop) {
                        Gray8_EnterReacquire();
                        if (corner_state != CORNER_STATE_IDLE) {
                            Corner_Set_Commands(0.0f, 0.0f);
                            Reset_Incremental_PI_State();
                            Gray8_CornerResetAfterTurn();
                            corner_event_consumed = 0U;
                            Corner_Set_State(CORNER_STATE_IDLE,
                                             CORNER_TRANSITION_SAFETY);
                        }
                    }
                } else if (ks == USEKEY_double_click) {
                    if (Flag_Stop != 0U) {  /* 仅停车时允许切换模式 */
                        Run_Mode++;
                        Run_Mode %= 3;
                    }
                }
            }
            /* LED闪烁指示 */
            LED_Flash(100);
            /* 读取编码器并计算速度 (E1A接右轮, E2A接左轮, 交换) */
            encoder_diag_count_left  = (int32_t)Get_Encoder_countB;  /* E2A = 左轮, 清零前记录 */
            encoder_diag_count_right = (int32_t)Get_Encoder_countA;  /* E1A = 右轮, 清零前记录 */
            Get_Velocity_From_Encoder(-Get_Encoder_countB, -Get_Encoder_countA);
            Get_Encoder_countA = Get_Encoder_countB = 0;

#if MOTOR_EQUAL_PWM_CAL_ENABLE
            /* ===== 等PWM机械校准模式 ===== */
            {
                /* 物理映射: Set_PWM(pwmL, pwmR) → pwmL=左轮(TIMG8 CC0), pwmR=右轮(TIMG8 CC1)
                 * 编码器: encoder_diag_irq_left=E2A=左轮, encoder_diag_irq_right=E1A=右轮
                 * PI已在此代码之前执行, 但此处直接覆盖Motor_Pwm和Set_PWM, 不受PI影响 */
                static uint8_t  cal_state      = 0U;  /* 0=IDLE 1=SETTLE 2=MEASURE 3=PAUSE 4=DONE */
                static uint8_t  cal_step       = 0U;  /* 0..3 对应 15/20/25/30% */
                static uint32_t cal_elapsed_ms = 0U;
                static uint32_t cal_irq_start_left  = 0U;
                static uint32_t cal_irq_start_right = 0U;
                static int32_t  cal_left_delta       = 0;
                static int32_t  cal_right_delta      = 0;
                static uint8_t  cal_done_cycle       = 0U;  /* DONE后OLED循环显示计时 */
                static uint8_t  cal_display_step     = 0U;  /* DONE后循环显示档位 */

                /* 结果存储 (4档) - 使用文件作用域变量 */

                #define CAL_SETTLE_MS   800U
                #define CAL_MEASURE_MS  2000U
                #define CAL_PAUSE_MS    1000U
                #define CAL_PWM_PERIOD  8000U

                uint16_t pwm_raw;
                float batt_v = Voltage;

                /* 按键处理: 单击K2启动/中止, 双击在此模式中不切换Run_Mode */
                {
                    static uint8_t cal_prev_stop = 1U;
                    if (ks == USEKEY_single_click && Flag_Stop == 0U && cal_state == 0U) {
                        /* IDLE + 运行中: 开始测试 */
                        cal_state = 1U; cal_step = 0U; cal_elapsed_ms = 0U;
                        cal_done_cycle = 0U; cal_display_step = 0U;
                        vs_cal_completed = 0U;
                        Reset_Incremental_PI_State();
                    } else if (ks == USEKEY_single_click && cal_state > 0U && cal_state < 4U) {
                        /* 测试中: 立即中止 */
                        cal_state = 0U; cal_step = 0U; cal_elapsed_ms = 0U;
                        Set_PWM(0, 0);
                        MotorA.Motor_Pwm = 0.0f; MotorB.Motor_Pwm = 0.0f;
                        Reset_Incremental_PI_State();
                    } else if (ks == USEKEY_single_click && cal_state == 4U) {
                        /* DONE: 重新开始 */
                        cal_state = 1U; cal_step = 0U; cal_elapsed_ms = 0U;
                        cal_done_cycle = 0U; cal_display_step = 0U;
                        vs_cal_completed = 0U;
                        Reset_Incremental_PI_State();
                    }
                    /* 双击在此模式中被忽略, 不切换Run_Mode */
                    (void)cal_prev_stop;
                }

                /* Flag_Stop停车 */
                if (Flag_Stop != 0U) {
                    cal_state = 0U; cal_step = 0U; cal_elapsed_ms = 0U;
                    Set_PWM(0, 0);
                    MotorA.Motor_Pwm = 0.0f; MotorB.Motor_Pwm = 0.0f;
                    Reset_Incremental_PI_State();
                    return;
                }

                /* 状态机 */
                switch (cal_state) {
                case 0U: /* IDLE */
                    Set_PWM(0, 0);
                    MotorA.Motor_Pwm = 0.0f; MotorB.Motor_Pwm = 0.0f;
                    break;

                case 1U: /* SETTLE */
                    pwm_raw = (uint16_t)((uint32_t)CAL_PWM_PERIOD * cal_pwm_percent[cal_step] / 100U);
                    MotorA.Motor_Pwm = (float)pwm_raw; MotorB.Motor_Pwm = (float)pwm_raw;
                    Set_PWM((int)pwm_raw, (int)pwm_raw);
                    cal_elapsed_ms += 5U;
                    if (cal_elapsed_ms >= CAL_SETTLE_MS) {
                        cal_state = 2U; cal_elapsed_ms = 0U;
                        cal_irq_start_left  = encoder_diag_irq_left;
                        cal_irq_start_right = encoder_diag_irq_right;
                    }
                    break;

                case 2U: /* MEASURE */
                    pwm_raw = (uint16_t)((uint32_t)CAL_PWM_PERIOD * cal_pwm_percent[cal_step] / 100U);
                    MotorA.Motor_Pwm = (float)pwm_raw; MotorB.Motor_Pwm = (float)pwm_raw;
                    Set_PWM((int)pwm_raw, (int)pwm_raw);
                    cal_elapsed_ms += 5U;
                    if (cal_elapsed_ms >= CAL_MEASURE_MS) {
                        /* 原始脉冲增量 (uint32快照相减, 单调无回绕) */
                        uint32_t left_raw  = encoder_diag_irq_left - cal_irq_start_left;
                        uint32_t right_raw = encoder_diag_irq_right - cal_irq_start_right;
                        int32_t left_d  = (int32_t)left_raw;
                        int32_t right_d = (int32_t)right_raw;

                        /* 差异率: D_permille = (R-L)*2000 / (R+L), D正=右轮快 */
                        int64_t left64  = (int64_t)left_d;
                        int64_t right64 = (int64_t)right_d;
                        int64_t sum64   = left64 + right64;
                        int32_t diff_pm = 0;
                        if (sum64 > 0) {
                            diff_pm = (int32_t)((right64 - left64) * 2000LL / sum64);
                        }
                        if (diff_pm > 9999) diff_pm = 9999;
                        if (diff_pm < -9999) diff_pm = -9999;

                        cal_left_delta_r[cal_step]  = left_d;
                        cal_right_delta_r[cal_step] = right_d;
                        cal_diff_permille[cal_step] = diff_pm;
                        cal_result_valid[cal_step] =
                            (left_d > 10 && right_d > 10 && (diff_pm >= -1000 && diff_pm <= 1000))
                            ? 1U : 0U;

                        cal_state = 3U; cal_elapsed_ms = 0U;
                    }
                    break;

                case 3U: /* PAUSE */
                    Set_PWM(0, 0);
                    MotorA.Motor_Pwm = 0.0f; MotorB.Motor_Pwm = 0.0f;
                    cal_elapsed_ms += 5U;
                    if (cal_elapsed_ms >= CAL_PAUSE_MS) {
                        cal_step++;
                        if (cal_step >= 4U) {
                            cal_state = 4U; vs_cal_completed = 1U;
                        } else {
                            cal_state = 1U; cal_elapsed_ms = 0U;
                        }
                    }
                    break;

                case 4U: /* DONE */
                    Set_PWM(0, 0);
                    MotorA.Motor_Pwm = 0.0f; MotorB.Motor_Pwm = 0.0f;
                    /* OLED循环显示4组结果 */
                    cal_done_cycle++;
                    if (cal_done_cycle >= 300U) { /* ~1500ms per step */
                        cal_done_cycle = 0U;
                        cal_display_step = (cal_display_step + 1U) & 0x03U;
                    }
                    break;
                }

                /* 诊断变量更新 */
                vs_cal_state      = cal_state;
                vs_cal_step       = cal_step;
                vs_cal_elapsed_ms = cal_elapsed_ms;
                vs_cal_pwm_raw    = (cal_state == 1U || cal_state == 2U)
                    ? (uint16_t)((uint32_t)CAL_PWM_PERIOD * cal_pwm_percent[cal_step] / 100U) : 0U;
                vs_cal_left_spd   = (cal_state == 2U)
                    ? (int16_t)((int32_t)(encoder_diag_irq_left - cal_irq_start_left) * 200U / 2U) : 0;
                vs_cal_right_spd  = (cal_state == 2U)
                    ? (int16_t)((int32_t)(encoder_diag_irq_right - cal_irq_start_right) * 200U / 2U) : 0;
                vs_cal_left_cnt   = (int32_t)(encoder_diag_irq_left - (cal_state == 2U ? cal_irq_start_left : 0U));
                vs_cal_right_cnt  = (int32_t)(encoder_diag_irq_right - (cal_state == 2U ? cal_irq_start_right : 0U));
                vs_cal_diff       = (cal_state == 4U) ? cal_diff_permille[cal_display_step] : 0;

                (void)batt_v;
                return; /* 跳过后续所有正式控制 */
            }
#else
            /* 根据运行模式选择控制方式 */
            if (Run_Mode == 0) {
                Get_RC();               // APP遥控模式
            } else if (Run_Mode == 2) {
                Gray8_OvalTrack_V2();      // V2连续插值; 切回V1改为Gray8_OvalTrack()
            } else if (Run_Mode == 1) {
                corner_event_count_before = gray_corner_diag_event_count;
                Gray8_LineTrack();      // 八路灰度循迹 (替代旧 IRDM_line_inspection)

                /* 角点锁存: 灰度层已确认, 本周期原子进入ADVANCE。
                 * MPU条件延迟到ADVANCE完成、真正需要yaw时才检查。 */
                if ((corner_state == CORNER_STATE_IDLE) &&
                    (gray_corner_diag_event_count != corner_event_count_before) &&
                    (Flag_Stop == 0U) &&
                    (gray_corner_diag_last_event_direction != 0)) {
                    right_angle_direction = gray_corner_diag_last_event_direction;
                    corner_direction = right_angle_direction;
                    corner_entry_mask = gray_corner_diag_last_event_mask;
                    corner_candidate_mask = corner_entry_mask;
                    corner_yaw_start = 0.0f;
                    corner_yaw_start_deg = 0.0f;
                    corner_yaw_delta = 0.0f;
                    corner_yaw_delta_deg = 0.0f;
                    corner_progress_deg = 0.0f;
                    corner_elapsed_cycles = 0U;
                    corner_exit_reason = CORNER_EXIT_NONE;
                    corner_abort_reason = CORNER_EXIT_NONE;
                    corner_turn_complete_mask = 0U;
                    corner_event_consumed = 0U;
                    corner_advance_left_mm = 0.0f;
                    corner_advance_right_mm = 0.0f;
                    corner_yaw_progress = 0.0f;
                    post_turn_mask = 0U;
                    post_turn_center_stable_count = 0U;
                    right_angle_abort_reason = RIGHT_ANGLE_ABORT_NONE;
                    right_angle_start_yaw = 0.0f;
                    right_angle_delta_yaw = 0.0f;
                    right_angle_mpu_error_count_at_start = mpu_diag_read_error_count;
                    /* 锁存、编码器起点和ADVANCE命令在同一控制周期原子生效。 */
                    Corner_Begin_Advance();
                }

                if (corner_state == CORNER_STATE_REACQUIRE_FAILED) {
                    /* 超时后保持硬停车，但允许人工放回有效黑线后退出失败锁定。 */
                    if ((Flag_Stop != 0U) || (gray_line_lost == 2U)) {
                        corner_reacquire_cycles = 0U;
                    } else if (Corner_Any_Valid_Line() != 0U) {
                        corner_reacquire_cycles = 0U;
                        post_turn_center_stable_count = 0U;
                        corner_reacquire_actual_mm = 0.0f;
                        corner_reacquire_elapsed_ms = 0U;
                        corner_reacquire_start_left_pulses = encoder_diag_irq_left;
                        corner_reacquire_start_right_pulses = encoder_diag_irq_right;
                        Corner_Set_Commands(0.0f, 0.0f);
                        Reset_Incremental_PI_State();
                        Corner_Set_State(CORNER_STATE_POST_TURN_ALIGN,
                                         CORNER_TRANSITION_RECOVER_LINE);
                        corner_stop_this_cycle = 1U;
                        stop_reason = STOP_REASON_NONE;
                    } else {
                        corner_reacquire_cycles = 0U;
                    }
                } else if (corner_state == CORNER_STATE_ABORT_STOP) {
                    /* 凡非用户主动按键中止, 放回有效黑线后均可恢复至TRACK重新巡线。
                     * MPU校准未完成被TURN门禁拦截 → ABORT → 恢复巡线 → 等校准完成 → 重试。
                     * 仅CORNER_EXIT_FLAG_STOP(用户急停)不可自动恢复。 */
                    if ((Flag_Stop == 0U) &&
                        (corner_abort_reason != CORNER_EXIT_FLAG_STOP) &&
                        (Corner_Any_Valid_Line() != 0U)) {
                        Corner_Set_Commands(0.0f, 0.0f);
                        Reset_Incremental_PI_State();
                        Gray8_CornerResetAfterTurn();
                        Gray8_EnterReacquire();
                        corner_event_consumed = 0U;
                        Corner_Set_State(CORNER_STATE_IDLE,
                                         CORNER_TRANSITION_RECOVER_LINE);
                        corner_stop_this_cycle = 1U;
                        stop_reason = STOP_REASON_NONE;
                    }
                } else if (corner_state != CORNER_STATE_IDLE) {
                    /* 最高优先级安全条件对等待、转弯和对线阶段均有效。 */
                    if (Flag_Stop != 0U) {
                        Right_Angle_Lock_Stop(CORNER_EXIT_FLAG_STOP);
                    } else if (gray_line_lost == 2U) {
                        Right_Angle_Lock_Stop(CORNER_EXIT_ALL_BLACK);
                    } else if ((corner_state == CORNER_STATE_TURN_FAST) ||
                               (corner_state == CORNER_STATE_TURN_SLOW) ||
                               (corner_state == CORNER_STATE_POST_TURN_ALIGN)) {
                        /* MPU仅在真正需要yaw数据的阶段检查, ADVANCE阶段不因MPU瞬时错误中止。 */
                        if ((mpu_diag_init_ok == 0U) ||
                            (mpu_diag_calibrated == 0U) ||
                            (mpu_diag_last_error != 0) ||
                            (mpu_diag_read_error_count != right_angle_mpu_error_count_at_start)) {
                            Right_Angle_Lock_Stop(CORNER_EXIT_MPU_ERROR);
                        }
                    }

                    if (corner_state == CORNER_STATE_ADVANCE) {
                        Control_Claim_Command_Owner(CONTROL_OWNER_CORNER_ADVANCE);
                        corner_advance_left_pulses =
                            encoder_diag_irq_left - corner_advance_start_left_pulses;
                        corner_advance_right_pulses =
                            encoder_diag_irq_right - corner_advance_start_right_pulses;
                        corner_advance_left_mm =
                            (float)corner_advance_left_pulses * CORNER_ENCODER_MM_PER_PULSE;
                        corner_advance_right_mm =
                            (float)corner_advance_right_pulses * CORNER_ENCODER_MM_PER_PULSE;
                        corner_advance_actual_mm =
                            0.5f * (corner_advance_left_mm + corner_advance_right_mm);
                        corner_advance_elapsed_ms += (1000U / CONTROL_FREQUENCY);

                        {
                            if (corner_advance_actual_mm >= corner_advance_target_mm) {
                                corner_advance_done = 1U;
                                if ((mpu_diag_init_ok == 0U) ||
                                    (mpu_diag_calibrated == 0U) ||
                                    (mpu_diag_last_error != 0)) {
                                    Right_Angle_Lock_Stop(CORNER_EXIT_MPU_ERROR);
                                } else {
                                    if (preturn_active == 0U) {
                                        /* 兜底: 前转圆弧未启动时在此采集yaw */
                                        corner_yaw_start = mpu_diag_yaw_deg;
                                        corner_yaw_start_deg = corner_yaw_start;
                                        right_angle_start_yaw = corner_yaw_start;
                                    }
                                    corner_yaw_delta = 0.0f;
                                    right_angle_delta_yaw = 0.0f;
                                    corner_progress_deg = 0.0f;
                                    corner_elapsed_cycles = 0U;
                                    right_angle_mpu_error_count_at_start = mpu_diag_read_error_count;
                                    preturn_active = 0U;
                                    Reset_Incremental_PI_State();
                                    /* 每次转弯独立积分: 清零本次相对角度并开始累计 */
                                    mpu_turn_relative_deg = 0.0f;
                                    mpu_turn_integrate = 1U;
                                    Corner_Set_State(CORNER_STATE_TURN_FAST,
                                                     CORNER_TRANSITION_ADVANCE_DONE);
                                }
                            } else if (corner_advance_elapsed_ms >= CORNER_ADVANCE_TIMEOUT_MS) {
                                corner_advance_timeout = 1U;
                                corner_advance_timeout_count++;
                                preturn_active = 0U;
                                Right_Angle_Lock_Stop(CORNER_EXIT_ADVANCE_TIMEOUT);
#if SUB20_PROFILE
                            } else if (corner_advance_actual_mm >= 66.0f) {
                                float adv_inner = 108.0f;
                                float adv_outer = 252.0f;
                                if (preturn_active == 0U) {
                                    preturn_active = 1U;
                                    corner_yaw_start = mpu_diag_yaw_deg;
                                    corner_yaw_start_deg = corner_yaw_start;
                                    right_angle_start_yaw = corner_yaw_start;
                                    corner_yaw_delta = 0.0f;
                                    right_angle_delta_yaw = 0.0f;
                                    corner_progress_deg = 0.0f;
                                    corner_elapsed_cycles = 0U;
                                    right_angle_mpu_error_count_at_start = mpu_diag_read_error_count;
                                }
                                if (corner_direction == RIGHT_ANGLE_DIRECTION_LEFT) {
                                    Corner_Set_Commands(adv_outer, adv_inner);
                                } else {
                                    Corner_Set_Commands(adv_inner, adv_outer);
                                }
                                corner_drive_active = 1U;
#endif
                            } else {
                                Corner_Set_Commands(CORNER_ADVANCE_SPEED_MM_S,
                                                    CORNER_ADVANCE_SPEED_MM_S);
                                corner_drive_active = 1U;
                            }
                        }
                    }

                    if ((corner_state == CORNER_STATE_TURN_FAST) ||
                        (corner_state == CORNER_STATE_TURN_SLOW)) {
                        Control_Claim_Command_Owner(CONTROL_OWNER_CORNER_TURN);
                        /* 使用本次转弯独立积分角度, 不受全局累计漂移影响 */
                        corner_yaw_delta = mpu_turn_relative_deg;
                        corner_yaw_delta_deg = corner_yaw_delta;
                        right_angle_delta_yaw = corner_yaw_delta;
                        corner_progress_deg = (corner_yaw_delta >= 0.0f) ?
                            corner_yaw_delta : -corner_yaw_delta;
                        corner_yaw_progress = corner_progress_deg;
                        /* 同时更新全局诊断值 */
                        corner_yaw_start = mpu_diag_yaw_deg;
                        corner_yaw_start_deg = corner_yaw_start;
                        right_angle_start_yaw = corner_yaw_start;

                        if (corner_elapsed_cycles >= CORNER_TIMEOUT_CYCLES) {
                            right_angle_timeout_count++;
                            if (corner_direction == RIGHT_ANGLE_DIRECTION_LEFT) {
                                right_angle_left_timeout_count++;
                            } else {
                                right_angle_right_timeout_count++;
                            }
                            Right_Angle_Lock_Stop(CORNER_EXIT_TIMEOUT);
                        } else {
                            corner_elapsed_cycles++;

                            if ((corner_state == CORNER_STATE_TURN_FAST) &&
                                (corner_progress_deg >= CORNER_FAST_END_DEG)) {
                                Corner_Set_State(CORNER_STATE_TURN_SLOW,
                                                 CORNER_TRANSITION_ADVANCE_DONE);
                            }

#if SUB20_PROFILE
                            /* SUB20 DIRECT: 80°起检测, 居中后100/100对称前进3周期确认 */
                            {
                                static uint8_t turn_early_stable = 0U;
                                if (corner_state == CORNER_STATE_TURN_SLOW &&
                                    corner_progress_deg >= 80.0f) {
                                    if (turn_direct_fwd == 0U) {
                                        if (Gray8_PostTurnIsCentered() != 0U) {
                                            turn_direct_fwd = 1U;
                                            turn_early_stable = 1U;
                                        }
                                    } else {
                                        if (Gray8_PostTurnIsCentered() != 0U) {
                                            turn_early_stable++;
                                        } else {
                                            turn_early_stable = 0U;
                                            turn_direct_fwd = 0U;
                                        }
                                        if (turn_early_stable >= 3U) {
                                            turn_early_stable = 0U;
                                            turn_direct_fwd = 0U;
                                            Reset_Incremental_PI_State();
                                            Gray8_CornerResetAfterTurn();
                                            corner_event_consumed = 0U;
                                            Gray8_EnterReacquire();
                                            Corner_Set_State(CORNER_STATE_IDLE,
                                                             CORNER_TRANSITION_LINE_CENTERED);
                                            corner_stop_this_cycle = 1U;
                                            stop_reason = STOP_REASON_NONE;
                                        }
                                    }
                                } else {
                                    turn_early_stable = 0U;
                                    turn_direct_fwd = 0U;
                                }
                            }
#else
                            /* 原DIRECT: 82°起检测, 旋转中5周期确认 */
                            {
                                static uint8_t turn_early_stable = 0U;
                                if (corner_state == CORNER_STATE_TURN_SLOW &&
                                    corner_progress_deg >= 82.0f) {
                                    if (Gray8_PostTurnIsCentered() != 0U) {
                                        turn_early_stable++;
                                    } else {
                                        turn_early_stable = 0U;
                                    }
                                    if (turn_early_stable >= 5U) {
                                        turn_early_stable = 0U;
                                        mpu_turn_integrate = 0U;
                                        Corner_Set_Commands(0.0f, 0.0f);
                                        Reset_Incremental_PI_State();
                                        Gray8_CornerResetAfterTurn();
                                        corner_event_consumed = 0U;
                                        Gray8_EnterReacquire();
                                        Corner_Set_State(CORNER_STATE_IDLE,
                                                         CORNER_TRANSITION_LINE_CENTERED);
                                        corner_stop_this_cycle = 1U;
                                        stop_reason = STOP_REASON_NONE;
                                    }
                                } else {
                                    turn_early_stable = 0U;
                                }
                            }
#endif

                            if (corner_progress_deg >= CORNER_ANGLE_TARGET_DEG) {
                                corner_turn_complete_mask = gray_track_sensor_mask;
                                post_turn_mask = gray_track_sensor_mask;
                                corner_event_consumed = 1U;
                                mpu_turn_integrate = 0U;
                                Corner_Set_State(CORNER_STATE_POST_TURN_ALIGN,
                                                 CORNER_TRANSITION_ANGLE_DONE);
                                corner_exit_reason = CORNER_EXIT_ANGLE_REACHED;
                                corner_abort_reason = CORNER_EXIT_NONE;
                                corner_reacquire_cycles = 0U;
                                post_turn_center_stable_count = 0U;
                                corner_reacquire_actual_mm = 0.0f;
                                corner_reacquire_elapsed_ms = 0U;
                                post_turn_search_count = 0U;
                                corner_reacquire_start_left_pulses = encoder_diag_irq_left;
                                corner_reacquire_start_right_pulses = encoder_diag_irq_right;
                                Corner_Set_Commands(0.0f, 0.0f);
                                Reset_Incremental_PI_State();
                                corner_stop_this_cycle = 1U;
                            }

                            if ((corner_state == CORNER_STATE_TURN_FAST) ||
                                (corner_state == CORNER_STATE_TURN_SLOW)) {
#if SUB20_PROFILE
                                /* SUB20: FAST=210, 73-80°=GYRO104, 80-88°=DIRECT88或100/100 */
                                if (corner_state == CORNER_STATE_TURN_SLOW) {
                                    float slow_target;
                                    if (turn_direct_fwd != 0U) {
                                        Corner_Set_Commands(CORNER_DIRECT_FWD_MM_S,
                                                            CORNER_DIRECT_FWD_MM_S);
                                    } else if (corner_progress_deg >= 80.0f) {
                                        slow_target = CORNER_DIRECT_SPEED_MM_S;
                                        if (corner_direction == RIGHT_ANGLE_DIRECTION_LEFT) {
                                            Corner_Set_Commands(slow_target, -slow_target);
                                        } else {
                                            Corner_Set_Commands(-slow_target, slow_target);
                                        }
                                    } else {
                                        slow_target = CORNER_GYRO_SLOW_MM_S;
                                        if (corner_direction == RIGHT_ANGLE_DIRECTION_LEFT) {
                                            Corner_Set_Commands(slow_target, -slow_target);
                                        } else {
                                            Corner_Set_Commands(-slow_target, slow_target);
                                        }
                                    }
                                    corner_drive_active = 1U;
                                } else {
                                    float outer_target = CORNER_FAST_OUTER_TARGET_MM_S;
                                    if (corner_direction == RIGHT_ANGLE_DIRECTION_LEFT) {
                                        Corner_Set_Commands(outer_target, -outer_target);
                                    } else {
                                        Corner_Set_Commands(-outer_target, outer_target);
                                    }
                                    corner_drive_active = 1U;
                                }
#else
                                float outer_target =
                                    (corner_state == CORNER_STATE_TURN_FAST) ?
                                    CORNER_FAST_OUTER_TARGET_MM_S : CORNER_SLOW_OUTER_TARGET_MM_S;

                                if (corner_direction == RIGHT_ANGLE_DIRECTION_LEFT) {
                                    Corner_Set_Commands(outer_target, -outer_target);
                                } else {
                                    Corner_Set_Commands(-outer_target, outer_target);
                                }
                                corner_drive_active = 1U;
#endif
                                corner_drive_active = 1U;
                            }
                        }
                    }

                    if ((corner_state == CORNER_STATE_POST_TURN_ALIGN) &&
                        (corner_stop_this_cycle == 0U)) {
                        float align_left_cmd = CORNER_REACQUIRE_SPEED_MM_S;
                        float align_right_cmd = CORNER_REACQUIRE_SPEED_MM_S;
                        uint32_t reacquire_left_pulses =
                            encoder_diag_irq_left - corner_reacquire_start_left_pulses;
                        uint32_t reacquire_right_pulses =
                            encoder_diag_irq_right - corner_reacquire_start_right_pulses;

                        corner_reacquire_actual_mm =
                            0.5f * (float)(reacquire_left_pulses + reacquire_right_pulses) *
                            CORNER_ENCODER_MM_PER_PULSE;
                        corner_reacquire_elapsed_ms += (1000U / CONTROL_FREQUENCY);
                        post_turn_search_count++;
                        post_turn_mask = gray_track_sensor_mask;
                        Control_Claim_Command_Owner(CONTROL_OWNER_POST_TURN_ALIGN);

                        if (Gray8_PostTurnIsCentered() != 0U) {
                            if (post_turn_center_stable_count < 0xFFU) {
                                post_turn_center_stable_count++;
                            }
                        } else {
                            post_turn_center_stable_count = 0U;
                        }
                        corner_reacquire_cycles = post_turn_center_stable_count;

                        if (post_turn_center_stable_count >= CORNER_ALIGN_STABLE_CYCLES) {
                            corner_exit_reason = CORNER_EXIT_LINE_REACQUIRED;
                            corner_abort_reason = CORNER_EXIT_NONE;
                            right_angle_abort_reason = RIGHT_ANGLE_ABORT_NONE;
                            right_angle_complete_count++;
                            corner_event_count++;
                            corner_reacquire_success_count++;
                            if (corner_direction == RIGHT_ANGLE_DIRECTION_LEFT) {
                                right_angle_left_complete_count++;
                            } else {
                                right_angle_right_complete_count++;
                            }
                            Corner_Set_Commands(0.0f, 0.0f);
                            Reset_Incremental_PI_State();
                            Gray8_CornerResetAfterTurn();
                            corner_event_consumed = 0U;
                            Gray8_EnterReacquire();
                            Corner_Set_State(CORNER_STATE_IDLE,
                                             CORNER_TRANSITION_LINE_CENTERED);
                            corner_stop_this_cycle = 1U;
                            stop_reason = STOP_REASON_NONE;
                        } else if ((corner_reacquire_actual_mm >=
                                    CORNER_REACQUIRE_MAX_DISTANCE_MM) ||
                                   (corner_reacquire_elapsed_ms >=
                                    CORNER_REACQUIRE_TIMEOUT_MS)) {
                            corner_exit_reason = CORNER_EXIT_REACQUIRE_TIMEOUT;
                            corner_abort_reason = CORNER_EXIT_REACQUIRE_TIMEOUT;
                            right_angle_abort_reason = CORNER_EXIT_REACQUIRE_TIMEOUT;
                            corner_reacquire_timeout_count++;
                            post_turn_timeout_count++;
                            Corner_Set_Commands(0.0f, 0.0f);
                            Reset_Incremental_PI_State();
                            Corner_Set_State(CORNER_STATE_REACQUIRE_FAILED,
                                             CORNER_TRANSITION_TIMEOUT);
                            corner_stop_this_cycle = 1U;
                            stop_reason = STOP_REASON_POST_TURN_SEARCH_TIMEOUT;
                        } else {
                            if (Corner_Any_Valid_Line() != 0U) {
                                if ((gray_track_sensor_mask & 0xC3U) != 0U) {
                                    post_turn_edge_recovery_count++;
                                }
                                Gray8_GetPostTurnAlignCommands(
                                    CORNER_REACQUIRE_SPEED_MM_S,
                                    &align_left_cmd,
                                    &align_right_cmd);
                            }
                            Corner_Set_Commands(align_left_cmd, align_right_cmd);
                            corner_drive_active = 1U;
                        }
                    }
                }

                if ((corner_state == CORNER_STATE_IDLE) &&
                    (corner_stop_this_cycle == 0U)) {
                    if (gray_line_lost == 1U) {
                        Control_Claim_Command_Owner(CONTROL_OWNER_NORMAL_LINE_LOST);
                        if (stop_reason != STOP_REASON_NORMAL_LINE_LOST) {
                            normal_line_lost_count++;
                        }
                        stop_reason = STOP_REASON_NORMAL_LINE_LOST;
                    } else if (gray_line_lost == 2U) {
                        Control_Claim_Command_Owner(CONTROL_OWNER_SAFETY_STOP);
                        stop_reason = STOP_REASON_SAFETY_STOP;
                    } else if (Flag_Stop == 0U) {
                        Control_Claim_Command_Owner(CONTROL_OWNER_NORMAL_TRACK);
                        if (stop_reason == STOP_REASON_NORMAL_LINE_LOST) {
                            stop_reason = STOP_REASON_NONE;
                        }
                    }
                }
            }
#endif /* MOTOR_EQUAL_PWM_CAL_ENABLE */

            /* === 统一状态耗时统计 ===
             * 时间源: timer0_isr_count (200Hz, ×5=ms)。
             * Flag_Stop 1→0: 清零全部数据, 等待首个角点建参考。
             * 首个角点→建参考点(不计入圈)。
             * 此后每4边=1圈, 圈分项=累计值差值, 自动校验error_cycles。 */
            {
                static uint32_t ts_prev_complete  = 0U;
                static uint8_t  ts_prev_state     = 0xFFU;
                static uint8_t  ts_prev_subzone   = 0xFFU;
                static uint8_t  ts_prev_flag_stop = 1U;
                static timing_lap_snapshot_t ts_lap_start;
                uint32_t now = timer0_isr_count;
                uint8_t  st  = corner_state;
                uint8_t  sub = gray_curve_subzone;
                uint8_t  has_cand =
                    (corner_candidate_left || corner_candidate_right ||
                     gray_corner_diag_candidate) ? 1U : 0U;

                /* Flag_Stop边沿: 1→0清零, 0→1暂停 */
                if (Flag_Stop != ts_prev_flag_stop) {
                    if (Flag_Stop == 0U) {
                        timing_active      = 1U;
                        timing_pending_ref = 1U;
                        timing_total_cycles = 0U;
                        timing_track_center_cycles = 0U;
                        timing_track_near_cycles   = 0U;
                        timing_track_medium_cycles = 0U;
                        timing_track_sharp_cycles  = 0U;
                        timing_candidate_cycles    = 0U;
                        timing_advance_cycles      = 0U;
                        timing_turn_fast_cycles    = 0U;
                        timing_turn_slow_cycles    = 0U;
                        timing_align_cycles        = 0U;
                        timing_unclassified_cycles = 0U;
                        timing_edge_index   = 0U;
                        timing_edge_in_lap  = 0U;
                        timing_lap_count    = 0U;
                        ts_prev_complete    = right_angle_complete_count;
                        ts_prev_state       = 0xFFU;
                        ts_prev_subzone     = 0xFFU;
                        timing_state_enter_count = now;
                    } else {
                        timing_active = 0U;
                    }
                    ts_prev_flag_stop = Flag_Stop;
                }

                if (timing_active != 0U) {
                    /* 状态/subzone切换→结算上一阶段 */
                    if (st != ts_prev_state ||
                        (st == CORNER_STATE_IDLE && sub != ts_prev_subzone)) {
                        uint32_t delta = now - timing_state_enter_count;
                        if (ts_prev_state == CORNER_STATE_IDLE) {
                            switch (ts_prev_subzone) {
                            case 0: timing_track_center_cycles += delta; break;
                            case 1: timing_track_near_cycles   += delta; break;
                            case 2: timing_track_medium_cycles += delta; break;
                            case 3: timing_track_sharp_cycles  += delta; break;
                            default: timing_unclassified_cycles += delta; break;
                            }
                        } else {
                            switch (ts_prev_state) {
                            case CORNER_STATE_ADVANCE:      timing_advance_cycles   += delta; break;
                            case CORNER_STATE_TURN_FAST:    timing_turn_fast_cycles  += delta; break;
                            case CORNER_STATE_TURN_SLOW:    timing_turn_slow_cycles  += delta; break;
                            case CORNER_STATE_POST_TURN_ALIGN: timing_align_cycles   += delta; break;
                            default: timing_unclassified_cycles += delta; break;
                            }
                        }
                        timing_state_enter_count = now;
                    }
                    if (has_cand && st == CORNER_STATE_IDLE) {
                        timing_candidate_cycles++;
                    }
                    timing_total_cycles++;
                    ts_prev_state   = st;
                    ts_prev_subzone = sub;

                    /* 角点完成 */
                    if (right_angle_complete_count != ts_prev_complete) {
                        if (timing_pending_ref != 0U) {
                            /* 首个角点: 建参考, 不存边 */
                            timing_pending_ref  = 0U;
                            timing_edge_start_count = now;
                            timing_edge_in_lap = 0U;
                            ts_lap_start.total        = timing_total_cycles;
                            ts_lap_start.track_center = timing_track_center_cycles;
                            ts_lap_start.track_near   = timing_track_near_cycles;
                            ts_lap_start.track_medium = timing_track_medium_cycles;
                            ts_lap_start.track_sharp  = timing_track_sharp_cycles;
                            ts_lap_start.candidate    = timing_candidate_cycles;
                            ts_lap_start.advance      = timing_advance_cycles;
                            ts_lap_start.turn_fast    = timing_turn_fast_cycles;
                            ts_lap_start.turn_slow    = timing_turn_slow_cycles;
                            ts_lap_start.align        = timing_align_cycles;
                            ts_lap_start.unclassified = timing_unclassified_cycles;
                        } else {
                            if (timing_edge_index < 40U) {
                                timing_edge_cycles[timing_edge_index] =
                                    now - timing_edge_start_count;
                                timing_edge_index++;
                            }
                            timing_edge_start_count = now;
                            timing_edge_in_lap++;
                            if (timing_edge_in_lap >= 4U &&
                                timing_lap_count < 10U) {
                                timing_lap_snapshot_t *lp =
                                    (timing_lap_snapshot_t *)&timing_lap[timing_lap_count];
                                lp->total        = timing_total_cycles        - ts_lap_start.total;
                                lp->track_center = timing_track_center_cycles - ts_lap_start.track_center;
                                lp->track_near   = timing_track_near_cycles   - ts_lap_start.track_near;
                                lp->track_medium = timing_track_medium_cycles - ts_lap_start.track_medium;
                                lp->track_sharp  = timing_track_sharp_cycles  - ts_lap_start.track_sharp;
                                lp->candidate    = timing_candidate_cycles    - ts_lap_start.candidate;
                                lp->advance      = timing_advance_cycles      - ts_lap_start.advance;
                                lp->turn_fast    = timing_turn_fast_cycles    - ts_lap_start.turn_fast;
                                lp->turn_slow    = timing_turn_slow_cycles    - ts_lap_start.turn_slow;
                                lp->align        = timing_align_cycles        - ts_lap_start.align;
                                lp->unclassified = timing_unclassified_cycles - ts_lap_start.unclassified;
                                {
                                    uint32_t s = lp->track_center + lp->track_near
                                        + lp->track_medium + lp->track_sharp
                                        + lp->candidate + lp->advance
                                        + lp->turn_fast + lp->turn_slow
                                        + lp->align + lp->unclassified;
                                    lp->error_cycles = (lp->total > s) ?
                                        (uint32_t)(lp->total - s) : (uint32_t)(s - lp->total);
                                }
                                timing_lap_count++;
                                timing_edge_in_lap = 0U;
                                ts_lap_start.total        = timing_total_cycles;
                                ts_lap_start.track_center = timing_track_center_cycles;
                                ts_lap_start.track_near   = timing_track_near_cycles;
                                ts_lap_start.track_medium = timing_track_medium_cycles;
                                ts_lap_start.track_sharp  = timing_track_sharp_cycles;
                                ts_lap_start.candidate    = timing_candidate_cycles;
                                ts_lap_start.advance      = timing_advance_cycles;
                                ts_lap_start.turn_fast    = timing_turn_fast_cycles;
                                ts_lap_start.turn_slow    = timing_turn_slow_cycles;
                                ts_lap_start.align        = timing_align_cycles;
                                ts_lap_start.unclassified = timing_unclassified_cycles;
                            }
                        }
                        ts_prev_complete = right_angle_complete_count;
                    }
                }
            }

            /* 在线陀螺仪零偏更新: 可信直线阶段缓慢跟踪温漂 */
            {
                float track_corr_abs = (gray_track_correction >= 0.0f) ?
                    gray_track_correction : -gray_track_correction;
                uint8_t trusted = (corner_state == CORNER_STATE_IDLE) &&
                    (gray_curve_subzone == 0U) &&          /* CENTER */
                    (track_corr_abs < 5.0f) &&              /* 几乎无纠偏 */
                    (Flag_Stop == 0U) &&
                    (gray_line_lost == 0U) &&
                    (!corner_candidate_left && !corner_candidate_right &&
                     !gray_corner_diag_candidate) ? 1U : 0U;
                if (trusted != 0U) {
                    if (mpu_straight_cycles < 100U) mpu_straight_cycles++;
                    if (mpu_straight_cycles >= 40U) {       /* 200ms */
                        mpu_online_bias_enable = 1U;
                    }
                } else {
                    mpu_straight_cycles = 0U;
                    mpu_online_bias_enable = 0U;
                }
            }

            /* 每周期完整状态快照: 16项循环事件记录 (CCS Watch可观测, 不打印) */
            corner_event_log_append();

            /* 目标生成后判定本周期硬停车: 停止标志或循迹丢线/全黑 */
            hard_stop = ((Flag_Stop != 0U) ||
                         (corner_stop_this_cycle != 0U) ||
                         ((corner_state != CORNER_STATE_IDLE) &&
                          (corner_drive_active == 0U)) ||
                         ((Run_Mode == 1) && (gray_line_lost != 0U) &&
                          (corner_drive_active == 0U))) ? 1U : 0U;

            if (Flag_Stop != 0U) {
                Control_Claim_Command_Owner(CONTROL_OWNER_SAFETY_STOP);
                stop_reason = STOP_REASON_USER_STOP;
            } else if ((hard_stop != 0U) &&
                       (control_command_owner == CONTROL_OWNER_NONE)) {
                Control_Claim_Command_Owner(CONTROL_OWNER_SAFETY_STOP);
            }

            requested_left_speed = MotorB.Target_Encoder * 1000.0f;
            requested_right_speed = MotorA.Target_Encoder * 1000.0f;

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
                control_last_pwm_left = 0;
                control_last_pwm_right = 0;
                applied_left_pwm = 0;
                applied_right_pwm = 0;
            } else {
                Set_PWM(MotorB.Motor_Pwm, MotorA.Motor_Pwm);
                control_last_pwm_left = (int32_t)MotorB.Motor_Pwm;
                control_last_pwm_right = (int32_t)MotorA.Motor_Pwm;
                applied_left_pwm = control_last_pwm_left;
                applied_right_pwm = control_last_pwm_right;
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
    /* PA25单击/双击已在ISR中通过key_scan(200)统一处理, 此函数保留兼容 */
    (void)key_scan(200);  /* 消费按键状态, 避免ISR与主循环冲突 */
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
