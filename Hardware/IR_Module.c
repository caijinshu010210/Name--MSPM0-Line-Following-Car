/*
 * 8路循迹传感器驱动
 * 传感器布局: S1(最左) ... S8(最右)
 * 检测逻辑: 0=黑线, 1=白底
 *
 * 状态组合说明:
 *   sensor_state = S1<<7 | S2<<6 | S3<<5 | S4<<4 | S5<<3 | S6<<2 | S7<<1 | S8
 *   例如: 0b10000001 = 仅S1和S8检测到黑线(十字路口)
 */
#include "IR_Module.h"

/* 8路传感器状态 (0=黑线, 1=白底) */
uint32_t ir_s[8];

/*==========================================================================
 * 循迹参数 (可通过蓝牙APP调节)
 *==========================================================================*/
float Turn90Angle  = 160;   // 90度转弯角度
float TurnMaxAngle = 100;   // 大转弯角度
float TurnMidAngle = 50;    // 中转弯角度
float TurnMinAngle = 25;    // 小转弯角度
float BaseSpeed = 200;      // 基础循迹速度 (mm/s)
float ForwardLimit = 180;   // 前进限制角度
float base_speed_mm = 0;    // 基础速度 (mm/s)
float turn_diff = 0;        // 转向差值

extern int temp;

/*==========================================================================
 * 读取8路传感器状态
 * 将每个传感器的GPIO读取结果存入 ir_s[] 数组
 *==========================================================================*/
void IR_Module_Read(void) {
    ir_s[0] = IR_S1_Read();    // PB25 - 最左
    ir_s[1] = IR_S2_Read();    // PA2
    ir_s[2] = IR_S3_Read();    // PA3
    ir_s[3] = IR_S4_Read();    // PA4
    ir_s[4] = IR_S5_Read();    // PA5
    ir_s[5] = IR_S6_Read();    // PA6
    ir_s[6] = IR_S7_Read();    // PB11
    ir_s[7] = IR_S8_Read();    // PA8  - 最右
}

/*==========================================================================
 * 8路循迹主函数
 *
 * 状态编码: sensor_state = S1<<7 | S2<<6 | ... | S8
 *   1 = 白色(无黑线), 0 = 黑色(有黑线)
 *
 * 转向规则:
 *   - 左侧传感器检测到黑线 → 左转 (turn_diff > 0)
 *   - 右侧传感器检测到黑线 → 右转 (turn_diff < 0)
 *   - 全黑 → 十字路口, 直行
 *   - 全白 → 丢线, 保持上次转向
 *==========================================================================*/
void IRDM_line_inspection(void) {
    static int last_state = -1;     // 上次状态 (-1=初始值)
    float left_motor_speed = 0;
    float right_motor_speed = 0;
    uint8_t sensor_state;

    /* 读取8路传感器 */
    IR_Module_Read();

    /* 合成8位状态字: S1(bit7) ... S8(bit0) */
    sensor_state = (ir_s[0] << 7) | (ir_s[1] << 6) | (ir_s[2] << 5) | (ir_s[3] << 4) |
                   (ir_s[4] << 3) | (ir_s[5] << 2) | (ir_s[6] << 1) | ir_s[7];

    /*======================================================================
     * 状态机: 根据传感器组合计算转向差值
     *======================================================================*/
    switch (sensor_state) {
        /*--- 十字路口/全线检测 ---*/
        case 0x00:  // 00000000 - 全部检测到黑线 (十字路口)
            turn_diff = 0;
            break;

        /*--- 直行 (线在中间) ---*/
        case 0xE7:  // 11100111 - S4,S5 检测到黑线 (完美居中)
        case 0xF7:  // 11110111 - 仅S5检测到黑线 (略微偏左)
        case 0xEF:  // 11101111 - 仅S4检测到黑线 (略微偏右)
            turn_diff = 0;
            break;

        /*--- 小角度左转 (线微偏左) ---*/
        case 0xCF:  // 11001111 - S5,S6
        case 0xDF:  // 11011111 - S6
        case 0xC7:  // 11000111 - S4,S5,S6
            turn_diff = TurnMinAngle;
            break;

        /*--- 小角度右转 (线微偏右) ---*/
        case 0xF3:  // 11110011 - S3,S4
        case 0xFB:  // 11111011 - S3
        case 0xE3:  // 11100011 - S3,S4,S5
            turn_diff = -TurnMinAngle;
            break;

        /*--- 中角度左转 ---*/
        case 0x8F:  // 10001111 - S5,S6,S7
        case 0x9F:  // 10011111 - S6,S7
        case 0x87:  // 10000111 - S4,S5,S6,S7
            turn_diff = TurnMidAngle;
            break;

        /*--- 中角度右转 ---*/
        case 0xF1:  // 11110001 - S3,S4,S5
        case 0xF9:  // 11111001 - S3,S4
        case 0xE1:  // 11100001 - S3,S4,S5,S6
            turn_diff = -TurnMidAngle;
            break;

        /*--- 大角度左转 (线偏左较远) ---*/
        case 0x1F:  // 00011111 - S6,S7,S8
        case 0x3F:  // 00111111 - S7,S8
        case 0x07:  // 00000111 - S4,S5,S6,S7,S8
            turn_diff = TurnMaxAngle;
            break;

        case 0x0F:  // 00001111 - S5,S6,S7,S8
            turn_diff = TurnMaxAngle;
            break;

        /*--- 大角度右转 (线偏右较远) ---*/
        case 0xF8:  // 11111000 - S1,S2,S3
        case 0xFC:  // 11111100 - S1,S2
        case 0xE0:  // 11100000 - S1,S2,S3,S4,S5
            turn_diff = -TurnMaxAngle;
            break;

        case 0xF0:  // 11110000 - S1,S2,S3,S4
            turn_diff = -TurnMaxAngle;
            break;

        /*--- 90度左转 (线在最左侧) ---*/
        case 0x01:  // 00000001 - 仅S8 (最左)
        case 0x03:  // 00000011 - S7,S8
            turn_diff = Turn90Angle;
            break;

        /*--- 90度右转 (线在最右侧) ---*/
        case 0x80:  // 10000000 - 仅S1 (最右)
        case 0xC0:  // 11000000 - S1,S2
            turn_diff = -Turn90Angle;
            break;

        /*--- 丢线处理 (全白) ---*/
        case 0xFF:  // 11111111 - 全部白色, 丢线
            if (last_state >= 0) {
                /* 保持上次转向, 根据上次偏离程度加大转弯力度 */
                if (last_state == 0xCF || last_state == 0xDF || last_state == 0xC7)
                    turn_diff = TurnMaxAngle;       // 上次小左转 → 大左转
                else if (last_state == 0xF3 || last_state == 0xFB || last_state == 0xE3)
                    turn_diff = -TurnMaxAngle;      // 上次小右转 → 大右转
                else if (last_state == 0x8F || last_state == 0x9F || last_state == 0x87)
                    turn_diff = Turn90Angle;        // 上次中左转 → 90度左转
                else if (last_state == 0xF1 || last_state == 0xF9 || last_state == 0xE1)
                    turn_diff = -Turn90Angle;       // 上次中右转 → 90度右转
                else if (last_state == 0x1F || last_state == 0x0F || last_state == 0x3F || last_state == 0x07)
                    turn_diff = Turn90Angle * 1.2f; // 上次大左转 → 超90度左转
                else if (last_state == 0xF8 || last_state == 0xF0 || last_state == 0xFC || last_state == 0xE0)
                    turn_diff = -Turn90Angle * 1.2f;// 上次大右转 → 超90度右转
                else
                    turn_diff = TurnMaxAngle;       // 默认大转弯找线
            }
            break;

        /*--- 未定义状态: 根据检测到黑线的传感器位置估算转向 ---*/
        default: {
            /* 计算检测到黑线的传感器加权位置 */
            int8_t i;
            int32_t weight_sum = 0;     // 加权位置总和
            int32_t count = 0;          // 检测到黑线的传感器数量

            for (i = 0; i < 8; i++) {
                if (!(sensor_state & (0x80 >> i))) {    // 0=黑线
                    weight_sum += (i - 3) * 10;         // 中心为0, 左负右正
                    count++;
                }
            }

            if (count == 0) {
                /* 没有传感器检测到黑线, 保持上次方向 */
                if (last_state >= 0) {
                    turn_diff = (turn_diff > 0) ? TurnMidAngle : -TurnMidAngle;
                }
            } else {
                /* 根据加权位置计算转向角度 */
                int32_t avg_pos = weight_sum / count;   // 平均位置 (-40 ~ +40)
                turn_diff = -avg_pos * Turn90Angle / 40.0f; // 映射到转向角
            }
            break;
        }
    }

    /* 保存非丢线状态 */
    if (sensor_state != 0xFF) {
        last_state = sensor_state;
    }

    /*======================================================================
     * 根据转向角度调整基础速度
     * 转向越大, 速度越低, 但始终保持最低30%速度前进 (避免停车再启动)
     *======================================================================*/
    if (fabs(turn_diff) < ForwardLimit) {
        base_speed_mm = BaseSpeed - (BaseSpeed * 0.7f * fabs(turn_diff) / ForwardLimit);
    } else {
        base_speed_mm = BaseSpeed * 0.3f;  // 大转弯保持30%基础速度, 保持前进动力
    }

    /*======================================================================
     * 计算左右电机目标速度 (m/s)
     *======================================================================*/
    left_motor_speed  = 0.001f * (base_speed_mm - turn_diff);
    right_motor_speed = 0.001f * (base_speed_mm + turn_diff);

    /*======================================================================
     * 递增式起步: 目标速度缓慢逼近, 防止瞬间加速打滑
     * 每次中断(5ms)最多变化 MAX_ACCEL 步 (约 1.2m/s² 加速度)
     *======================================================================*/
    {
        #define MAX_ACCEL  0.0015f  // 每5ms最大速度变化量 (约0.3m/s²加速度)
        float diff_l = left_motor_speed - MotorA.Target_Encoder;
        float diff_r = right_motor_speed - MotorB.Target_Encoder;
        if (diff_l >  MAX_ACCEL) diff_l =  MAX_ACCEL;
        if (diff_l < -MAX_ACCEL) diff_l = -MAX_ACCEL;
        if (diff_r >  MAX_ACCEL) diff_r =  MAX_ACCEL;
        if (diff_r < -MAX_ACCEL) diff_r = -MAX_ACCEL;
        MotorA.Target_Encoder += diff_l;   // 左电机缓变
        MotorB.Target_Encoder += diff_r;   // 右电机缓变
    }
}
