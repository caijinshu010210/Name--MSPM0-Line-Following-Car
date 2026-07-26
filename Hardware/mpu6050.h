/*
 * MPU6050 static diagnostic driver
 * Independent software I2C: SCL=PA11, SDA=PA10
 */
#ifndef _MPU6050_H_
#define _MPU6050_H_

#include <stdint.h>

#define MPU_DIAG_DEVICE_UNKNOWN  0U
#define MPU_DIAG_DEVICE_MPU6050  1U
#define MPU_DIAG_DEVICE_MPU6500  2U

extern volatile uint8_t  mpu_diag_present;
extern volatile uint8_t  mpu_diag_address;
extern volatile uint8_t  mpu_diag_who_am_i;
extern volatile uint8_t  mpu_diag_device_type;
extern volatile uint8_t  mpu_diag_init_ok;
extern volatile uint8_t  mpu_diag_calibrated;
extern volatile int16_t  mpu_diag_gyro_z_raw;
extern volatile float    mpu_diag_gyro_z_dps;
extern volatile float    mpu_diag_bias_z_dps;
extern volatile float    mpu_diag_yaw_deg;
extern volatile float    mpu_turn_relative_deg;   /* 本次转弯独立累计角度 */
extern volatile uint8_t  mpu_turn_integrate;       /* 1=转弯积分中 */
extern volatile uint8_t  mpu_online_bias_enable;   /* 在线零偏更新开关 */
extern volatile uint32_t mpu_straight_cycles;      /* 可信直线连续周期数 */
extern volatile uint32_t mpu_diag_service_count;
extern volatile uint32_t mpu_diag_read_ok_count;
extern volatile uint32_t mpu_diag_read_error_count;
extern volatile uint32_t mpu_diag_sample_due_count;
extern volatile uint32_t mpu_diag_sample_missed_count;
extern volatile uint32_t mpu_diag_calibration_reject_count;
extern volatile float    mpu_diag_calibration_last_mean_dps;
extern volatile float    mpu_diag_calibration_last_range_dps;
extern volatile int32_t  mpu_diag_last_error;

void MPU6050_DiagInit(void);
void MPU6050_Tick5ms(void);
void MPU6050_PollService(void);

#endif
