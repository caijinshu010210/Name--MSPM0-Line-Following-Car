/*
 * MPU6050 static diagnostic driver
 *
 * The bus is deliberately independent from the PA31/PA28 OLED bus.
 * GPIO open-drain emulation never drives a high level:
 *   output enabled with a low latch = low
 *   output disabled                = released to the external 3.3 V pull-up
 */
#include "mpu6050.h"
#include "ti_msp_dl_config.h"
#include "control.h"
#include "encoder.h"
#include "board.h"

/* MSPM0G3507 SDK mspm0g350x.h:
 * IOMUX_PINCM21_PF_GPIOA_DIO10 = PA10 (SDA)
 * IOMUX_PINCM22_PF_GPIOA_DIO11 = PA11 (SCL)
 */
#define MPU_I2C_PORT             GPIOA
#define MPU_I2C_SDA_PIN          DL_GPIO_PIN_10
#define MPU_I2C_SCL_PIN          DL_GPIO_PIN_11
#define MPU_I2C_SDA_IOMUX        IOMUX_PINCM21
#define MPU_I2C_SCL_IOMUX        IOMUX_PINCM22

#define MPU_I2C_HALF_PERIOD_US   5U
#define MPU_I2C_HIGH_TIMEOUT_US  100U
#define MPU_CALIBRATION_WARMUP    100U   /* 丢弃传感器启动不稳定数据 */
#define MPU_CALIBRATION_SAMPLES   500U   /* 校准总样本数 */
#define MPU_CALIBRATION_MAX_ABS_MEAN_DPS  3.0f
#define MPU_CALIBRATION_MAX_RANGE_DPS     4.0f
#define MPU_ONLINE_BIAS_ALPHA     0.001f /* 在线更新系数 */
#define MPU_ONLINE_BIAS_MAX_STEP  0.05f  /* 单周期最大零偏改变量(dps) */
#define MPU_GYRO_LSB_PER_DPS     65.5f
#define MPU_SERVICE_DT_S         0.010f

#define MPU_REG_SMPLRT_DIV       0x19U
#define MPU_REG_CONFIG           0x1AU
#define MPU_REG_GYRO_CONFIG      0x1BU
#define MPU_REG_GYRO_ZOUT_H      0x47U
#define MPU_REG_PWR_MGMT_1       0x6BU
#define MPU_REG_WHO_AM_I         0x75U

enum {
    MPU_DIAG_OK = 0,
    MPU_DIAG_ERR_SCL_TIMEOUT = 1,
    MPU_DIAG_ERR_BUS_BUSY = 2,
    MPU_DIAG_ERR_ADDRESS_NACK = 3,
    MPU_DIAG_ERR_REGISTER_NACK = 4,
    MPU_DIAG_ERR_DATA_NACK = 5,
    MPU_DIAG_ERR_NOT_FOUND = 6,
    MPU_DIAG_ERR_WHO_AM_I = 7,
    MPU_DIAG_ERR_NOT_INITIALIZED = 8
};

volatile uint8_t  mpu_diag_present          = 0U;
volatile uint8_t  mpu_diag_address          = 0U;
volatile uint8_t  mpu_diag_who_am_i          = 0U;
volatile uint8_t  mpu_diag_device_type       = MPU_DIAG_DEVICE_UNKNOWN;
volatile uint8_t  mpu_diag_init_ok           = 0U;
volatile uint8_t  mpu_diag_calibrated        = 0U;
volatile int16_t  mpu_diag_gyro_z_raw        = 0;
volatile float    mpu_diag_gyro_z_dps        = 0.0f;
volatile float    mpu_diag_bias_z_dps        = 0.0f;
volatile float    mpu_diag_yaw_deg           = 0.0f;
volatile float    mpu_turn_relative_deg      = 0.0f;
volatile uint8_t  mpu_turn_integrate         = 0U;
volatile uint8_t  mpu_online_bias_enable     = 0U;
volatile uint32_t mpu_straight_cycles        = 0U;
volatile uint32_t mpu_diag_service_count     = 0U;
volatile uint32_t mpu_diag_read_ok_count     = 0U;
volatile uint32_t mpu_diag_read_error_count  = 0U;
volatile uint32_t mpu_diag_sample_due_count  = 0U;
volatile uint32_t mpu_diag_sample_missed_count = 0U;
volatile uint32_t mpu_diag_calibration_reject_count = 0U;
volatile float    mpu_diag_calibration_last_mean_dps = 0.0f;
volatile float    mpu_diag_calibration_last_range_dps = 0.0f;
volatile int32_t  mpu_diag_last_error        = MPU_DIAG_OK;

static uint16_t calibration_count = 0U;
static float calibration_sum_dps = 0.0f;
static float calibration_min_dps = 0.0f;
static float calibration_max_dps = 0.0f;
static volatile uint8_t mpu_sample_due = 0U;
static volatile uint8_t mpu_poll_busy = 0U;
static uint8_t mpu_tick_divider = 0U;

static void mpu_i2c_delay(void)
{
    delay_us(MPU_I2C_HALF_PERIOD_US);
}

static void mpu_scl_low(void)
{
    DL_GPIO_clearPins(MPU_I2C_PORT, MPU_I2C_SCL_PIN);
    DL_GPIO_enableOutput(MPU_I2C_PORT, MPU_I2C_SCL_PIN);
}

static void mpu_scl_release(void)
{
    DL_GPIO_disableOutput(MPU_I2C_PORT, MPU_I2C_SCL_PIN);
}

static void mpu_sda_low(void)
{
    DL_GPIO_clearPins(MPU_I2C_PORT, MPU_I2C_SDA_PIN);
    DL_GPIO_enableOutput(MPU_I2C_PORT, MPU_I2C_SDA_PIN);
}

static void mpu_sda_release(void)
{
    DL_GPIO_disableOutput(MPU_I2C_PORT, MPU_I2C_SDA_PIN);
}

static uint8_t mpu_scl_read(void)
{
    return (DL_GPIO_readPins(MPU_I2C_PORT, MPU_I2C_SCL_PIN) != 0U) ? 1U : 0U;
}

static uint8_t mpu_sda_read(void)
{
    return (DL_GPIO_readPins(MPU_I2C_PORT, MPU_I2C_SDA_PIN) != 0U) ? 1U : 0U;
}

static int32_t mpu_wait_scl_high(void)
{
    uint32_t waited_us;

    for (waited_us = 0U; waited_us < MPU_I2C_HIGH_TIMEOUT_US; waited_us++) {
        if (mpu_scl_read() != 0U) {
            return MPU_DIAG_OK;
        }
        delay_us(1U);
    }
    return MPU_DIAG_ERR_SCL_TIMEOUT;
}

static void mpu_transaction_begin(void)
{
    TIMER0_PollService();
    ENCODER_PollService();
}

static void mpu_transaction_end(void)
{
    TIMER0_PollService();
    ENCODER_PollService();
}

static int32_t mpu_i2c_start(void)
{
    int32_t status;

    mpu_sda_release();
    mpu_scl_release();
    status = mpu_wait_scl_high();
    if (status != MPU_DIAG_OK) {
        return status;
    }
    if (mpu_sda_read() == 0U) {
        return MPU_DIAG_ERR_BUS_BUSY;
    }
    mpu_i2c_delay();
    mpu_sda_low();
    mpu_i2c_delay();
    mpu_scl_low();
    return MPU_DIAG_OK;
}

static int32_t mpu_i2c_repeated_start(void)
{
    int32_t status;

    mpu_sda_release();
    mpu_i2c_delay();
    mpu_scl_release();
    status = mpu_wait_scl_high();
    if (status != MPU_DIAG_OK) {
        return status;
    }
    mpu_i2c_delay();
    mpu_sda_low();
    mpu_i2c_delay();
    mpu_scl_low();
    return MPU_DIAG_OK;
}

static int32_t mpu_i2c_stop(void)
{
    int32_t status;

    mpu_sda_low();
    mpu_i2c_delay();
    mpu_scl_release();
    status = mpu_wait_scl_high();
    mpu_i2c_delay();
    mpu_sda_release();
    mpu_i2c_delay();
    return status;
}

static int32_t mpu_i2c_write_byte(uint8_t value, uint8_t nack_error)
{
    uint8_t bit;
    int32_t status;

    for (bit = 0U; bit < 8U; bit++) {
        if ((value & 0x80U) != 0U) {
            mpu_sda_release();
        } else {
            mpu_sda_low();
        }
        mpu_i2c_delay();
        mpu_scl_release();
        status = mpu_wait_scl_high();
        if (status != MPU_DIAG_OK) {
            return status;
        }
        mpu_i2c_delay();
        mpu_scl_low();
        value <<= 1;
    }

    mpu_sda_release();
    mpu_i2c_delay();
    mpu_scl_release();
    status = mpu_wait_scl_high();
    if (status != MPU_DIAG_OK) {
        return status;
    }
    mpu_i2c_delay();
    bit = mpu_sda_read();
    mpu_scl_low();
    return (bit == 0U) ? MPU_DIAG_OK : (int32_t)nack_error;
}

static int32_t mpu_i2c_read_byte(uint8_t *value, uint8_t send_nack)
{
    uint8_t bit;
    uint8_t data = 0U;
    int32_t status;

    mpu_sda_release();
    for (bit = 0U; bit < 8U; bit++) {
        data <<= 1;
        mpu_i2c_delay();
        mpu_scl_release();
        status = mpu_wait_scl_high();
        if (status != MPU_DIAG_OK) {
            return status;
        }
        mpu_i2c_delay();
        if (mpu_sda_read() != 0U) {
            data |= 1U;
        }
        mpu_scl_low();
    }

    if (send_nack != 0U) {
        mpu_sda_release();
    } else {
        mpu_sda_low();
    }
    mpu_i2c_delay();
    mpu_scl_release();
    status = mpu_wait_scl_high();
    if (status != MPU_DIAG_OK) {
        return status;
    }
    mpu_i2c_delay();
    mpu_scl_low();
    mpu_sda_release();
    *value = data;
    return MPU_DIAG_OK;
}

static int32_t mpu_write_register(uint8_t address, uint8_t reg, uint8_t value)
{
    int32_t status;
    int32_t stop_status;

    mpu_transaction_begin();
    status = mpu_i2c_start();
    if (status == MPU_DIAG_OK) {
        status = mpu_i2c_write_byte((uint8_t)(address << 1), MPU_DIAG_ERR_ADDRESS_NACK);
    }
    if (status == MPU_DIAG_OK) {
        status = mpu_i2c_write_byte(reg, MPU_DIAG_ERR_REGISTER_NACK);
    }
    if (status == MPU_DIAG_OK) {
        status = mpu_i2c_write_byte(value, MPU_DIAG_ERR_DATA_NACK);
    }
    stop_status = mpu_i2c_stop();
    if ((status == MPU_DIAG_OK) && (stop_status != MPU_DIAG_OK)) {
        status = stop_status;
    }
    mpu_transaction_end();
    return status;
}

static int32_t mpu_read_registers(uint8_t address, uint8_t reg,
                                  uint8_t *data, uint8_t length)
{
    uint8_t index;
    int32_t status;
    int32_t stop_status;

    mpu_transaction_begin();
    status = mpu_i2c_start();
    if (status == MPU_DIAG_OK) {
        status = mpu_i2c_write_byte((uint8_t)(address << 1), MPU_DIAG_ERR_ADDRESS_NACK);
    }
    if (status == MPU_DIAG_OK) {
        status = mpu_i2c_write_byte(reg, MPU_DIAG_ERR_REGISTER_NACK);
    }
    if (status == MPU_DIAG_OK) {
        status = mpu_i2c_repeated_start();
    }
    if (status == MPU_DIAG_OK) {
        status = mpu_i2c_write_byte((uint8_t)((address << 1) | 1U), MPU_DIAG_ERR_ADDRESS_NACK);
    }
    for (index = 0U; (index < length) && (status == MPU_DIAG_OK); index++) {
        status = mpu_i2c_read_byte(&data[index],
                                   (index == (uint8_t)(length - 1U)) ? 1U : 0U);
    }
    stop_status = mpu_i2c_stop();
    if ((status == MPU_DIAG_OK) && (stop_status != MPU_DIAG_OK)) {
        status = stop_status;
    }
    mpu_transaction_end();
    return status;
}

static int32_t mpu_bus_recovery(void)
{
    uint8_t pulse;
    int32_t status = MPU_DIAG_OK;

    mpu_transaction_begin();
    mpu_sda_release();
    mpu_scl_release();
    for (pulse = 0U; (pulse < 9U) && (mpu_sda_read() == 0U); pulse++) {
        mpu_scl_low();
        mpu_i2c_delay();
        mpu_scl_release();
        status = mpu_wait_scl_high();
        if (status != MPU_DIAG_OK) {
            break;
        }
        mpu_i2c_delay();
    }
    if (status == MPU_DIAG_OK) {
        status = mpu_i2c_stop();
    } else {
        mpu_sda_release();
        mpu_scl_release();
    }
    mpu_transaction_end();
    return status;
}

void MPU6050_DiagInit(void)
{
    static const uint8_t candidate_address[2] = {0x68U, 0x69U};
    uint8_t index;
    uint8_t who = 0U;
    int32_t status;

    mpu_diag_present = 0U;
    mpu_diag_address = 0U;
    mpu_diag_who_am_i = 0U;
    mpu_diag_device_type = MPU_DIAG_DEVICE_UNKNOWN;
    mpu_diag_init_ok = 0U;
    mpu_diag_calibrated = 0U;
    mpu_diag_gyro_z_raw = 0;
    mpu_diag_gyro_z_dps = 0.0f;
    mpu_diag_bias_z_dps = 0.0f;
    mpu_diag_yaw_deg = 0.0f;
    mpu_diag_service_count = 0U;
    mpu_diag_read_ok_count = 0U;
    mpu_diag_read_error_count = 0U;
    mpu_diag_sample_due_count = 0U;
    mpu_diag_sample_missed_count = 0U;
    mpu_diag_calibration_reject_count = 0U;
    mpu_diag_calibration_last_mean_dps = 0.0f;
    mpu_diag_calibration_last_range_dps = 0.0f;
    mpu_diag_last_error = MPU_DIAG_OK;
    calibration_count = 0U;
    calibration_sum_dps = 0.0f;
    calibration_min_dps = 0.0f;
    calibration_max_dps = 0.0f;
    mpu_sample_due = 0U;
    mpu_poll_busy = 0U;
    mpu_tick_divider = 0U;

    DL_GPIO_initDigitalInputFeatures(MPU_I2C_SDA_IOMUX,
        DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_NONE,
        DL_GPIO_HYSTERESIS_DISABLE, DL_GPIO_WAKEUP_DISABLE);
    DL_GPIO_initDigitalInputFeatures(MPU_I2C_SCL_IOMUX,
        DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_NONE,
        DL_GPIO_HYSTERESIS_DISABLE, DL_GPIO_WAKEUP_DISABLE);
    DL_GPIO_clearPins(MPU_I2C_PORT, MPU_I2C_SDA_PIN | MPU_I2C_SCL_PIN);
    mpu_sda_release();
    mpu_scl_release();

    status = mpu_bus_recovery();
    if (status != MPU_DIAG_OK) {
        mpu_diag_last_error = status;
        return;
    }

    status = MPU_DIAG_ERR_NOT_FOUND;
    for (index = 0U; index < 2U; index++) {
        who = 0U;
        status = mpu_read_registers(candidate_address[index], MPU_REG_WHO_AM_I, &who, 1U);
        if (status == MPU_DIAG_OK) {
            mpu_diag_present = 1U;
            mpu_diag_address = candidate_address[index];
            mpu_diag_who_am_i = who;
            break;
        }
    }
    if (mpu_diag_present == 0U) {
        mpu_diag_last_error = MPU_DIAG_ERR_NOT_FOUND;
        return;
    }
    switch (mpu_diag_who_am_i) {
        case 0x68U:
            mpu_diag_device_type = MPU_DIAG_DEVICE_MPU6050;
            break;
        case 0x70U:
            mpu_diag_device_type = MPU_DIAG_DEVICE_MPU6500;
            break;
        default:
            mpu_diag_last_error = MPU_DIAG_ERR_WHO_AM_I;
            return;
    }

    status = mpu_write_register(mpu_diag_address, MPU_REG_PWR_MGMT_1, 0x01U);
    if (status == MPU_DIAG_OK) {
        status = mpu_write_register(mpu_diag_address, MPU_REG_CONFIG, 0x03U);
    }
    if (status == MPU_DIAG_OK) {
        status = mpu_write_register(mpu_diag_address, MPU_REG_SMPLRT_DIV, 9U);
    }
    if (status == MPU_DIAG_OK) {
        status = mpu_write_register(mpu_diag_address, MPU_REG_GYRO_CONFIG, 0x08U);
    }

    mpu_diag_last_error = status;
    if (status == MPU_DIAG_OK) {
        mpu_diag_init_ok = 1U;
    }
}

void MPU6050_Tick5ms(void)
{
    if (mpu_diag_init_ok == 0U) {
        mpu_tick_divider = 0U;
        return;
    }

    mpu_tick_divider++;
    if (mpu_tick_divider < 2U) {
        return;
    }
    mpu_tick_divider = 0U;
    mpu_diag_sample_due_count++;

    if (mpu_sample_due != 0U) {
        mpu_diag_sample_missed_count++;
    } else {
        mpu_sample_due = 1U;
    }
}

void MPU6050_PollService(void)
{
    uint8_t data[2];
    int32_t status;
    float raw_dps;

    if (mpu_diag_init_ok == 0U) {
        if (mpu_diag_last_error == MPU_DIAG_OK) {
            mpu_diag_last_error = MPU_DIAG_ERR_NOT_INITIALIZED;
        }
        return;
    }
    if ((mpu_sample_due == 0U) || (mpu_poll_busy != 0U)) {
        return;
    }

    mpu_poll_busy = 1U;
    mpu_sample_due = 0U;
    mpu_diag_service_count++;

    status = mpu_read_registers(mpu_diag_address, MPU_REG_GYRO_ZOUT_H, data, 2U);
    if (status != MPU_DIAG_OK) {
        mpu_diag_read_error_count++;
        mpu_diag_last_error = status;
        mpu_poll_busy = 0U;
        return;
    }

    mpu_diag_gyro_z_raw = (int16_t)(((uint16_t)data[0] << 8) | data[1]);
    raw_dps = (float)mpu_diag_gyro_z_raw / MPU_GYRO_LSB_PER_DPS;
    mpu_diag_read_ok_count++;
    mpu_diag_last_error = MPU_DIAG_OK;

    if (mpu_diag_calibrated == 0U) {
        float abs_mean_dps;

        mpu_diag_gyro_z_dps = raw_dps;
        calibration_count++;
        /* 丢弃前MPU_CALIBRATION_WARMUP个样本(传感器启动不稳定期) */
        if (calibration_count <= MPU_CALIBRATION_WARMUP) {
            calibration_sum_dps = 0.0f;
            calibration_min_dps = 0.0f;
            calibration_max_dps = 0.0f;
            mpu_poll_busy = 0U;
            return;
        }
        if (calibration_count == (MPU_CALIBRATION_WARMUP + 1U)) {
            calibration_min_dps = raw_dps;
            calibration_max_dps = raw_dps;
        } else {
            if (raw_dps < calibration_min_dps) calibration_min_dps = raw_dps;
            if (raw_dps > calibration_max_dps) calibration_max_dps = raw_dps;
        }
        calibration_sum_dps += raw_dps;
        if (calibration_count >= (MPU_CALIBRATION_WARMUP + MPU_CALIBRATION_SAMPLES)) {
            mpu_diag_calibration_last_mean_dps =
                calibration_sum_dps / (float)MPU_CALIBRATION_SAMPLES;
            /* 重置为0, 准备可能的重新校准 */
            mpu_diag_calibration_last_range_dps =
                calibration_max_dps - calibration_min_dps;
            abs_mean_dps = (mpu_diag_calibration_last_mean_dps >= 0.0f) ?
                mpu_diag_calibration_last_mean_dps :
                -mpu_diag_calibration_last_mean_dps;

            mpu_diag_yaw_deg = 0.0f;
            if ((abs_mean_dps <= MPU_CALIBRATION_MAX_ABS_MEAN_DPS) &&
                (mpu_diag_calibration_last_range_dps <= MPU_CALIBRATION_MAX_RANGE_DPS)) {
                mpu_diag_bias_z_dps = mpu_diag_calibration_last_mean_dps;
                mpu_diag_calibrated = 1U;
            } else {
                mpu_diag_calibration_reject_count++;
                mpu_diag_bias_z_dps = 0.0f;
                mpu_diag_calibrated = 0U;
                calibration_count = 0U;
                calibration_sum_dps = 0.0f;
                calibration_min_dps = 0.0f;
                calibration_max_dps = 0.0f;
            }
        }
        mpu_poll_busy = 0U;
        return;
    }

    mpu_diag_gyro_z_dps = raw_dps - mpu_diag_bias_z_dps;
    /* 全局累计(诊断用) */
    mpu_diag_yaw_deg += mpu_diag_gyro_z_dps * MPU_SERVICE_DT_S;
    if (mpu_diag_yaw_deg >= 180.0f) {
        mpu_diag_yaw_deg -= 360.0f;
    } else if (mpu_diag_yaw_deg < -180.0f) {
        mpu_diag_yaw_deg += 360.0f;
    }
    /* 每次转弯独立累计(仅在TURN期间) */
    if (mpu_turn_integrate != 0U) {
        mpu_turn_relative_deg += mpu_diag_gyro_z_dps * MPU_SERVICE_DT_S;
    }
    /* 在线慢速零偏更新(仅可信直线阶段) */
    if (mpu_online_bias_enable != 0U) {
        float bias_correction = MPU_ONLINE_BIAS_ALPHA * (raw_dps - mpu_diag_bias_z_dps);
        if (bias_correction > MPU_ONLINE_BIAS_MAX_STEP)
            bias_correction = MPU_ONLINE_BIAS_MAX_STEP;
        else if (bias_correction < -MPU_ONLINE_BIAS_MAX_STEP)
            bias_correction = -MPU_ONLINE_BIAS_MAX_STEP;
        mpu_diag_bias_z_dps += bias_correction;
    }
    mpu_poll_busy = 0U;
}
