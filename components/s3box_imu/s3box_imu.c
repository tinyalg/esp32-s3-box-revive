/*
 * SPDX-License-Identifier: Apache-2.0
 * Copyright (c) 2026 TinyAlg
 */

/**
 * @file s3box_imu.c
 * @brief Auto-detecting ICM-42607-P / ICM-42670-P / MPU-6050 driver for ESP32-S3-BOX.
 *
 * ============================================================================
 * HARDWARE NOTES & VERIFIED DATASHEET DETAILS (Original ESP32-S3-BOX IMU)
 * ============================================================================
 * 1. Physical Chip & Bus Topology on Original ESP32-S3-BOX:
 *    - The original ESP32-S3-BOX mainboard mounts a TDK InvenSense `ICM-42607-P`
 *      6-axis MEMS IMU on the shared `I2C0` bus (`SDA = GPIO 8`, `SCL = GPIO 18`)
 *      with `AP_AD0` tied to GND -> 7-bit I2C address `0x68`.
 *    - Unlike `TT21100` (`0x24`), `ES8311` (`0x18`), and `ES7210` (`0x40`), the IMU
 *      is permanently powered from the 3.3V main rail (unaffected by Hardware Mute),
 *      and its `INT1` / `INT2` pins are NOT routed to any ESP32-S3 GPIO on the BOX PCB,
 *      so periodic I2C burst-read polling is the intended access method.
 *
 * 2. Critical Register-Map Difference — `ICM-42607-P / 42670-P` vs. `ICM-42688-P / 42605`:
 *    Do NOT confuse `ICM-42607-P` / `ICM-42670-P` with `ICM-42688-P`! Although both share
 *    `WHO_AM_I` at `0x75`, their Bank-0 control/data register addresses are completely
 *    different:
 *      - `ICM-42607-P / 42670-P` : `TEMP_DATA1 = 0x09`, `ACCEL_DATA_X1 = 0x0B`,
 *        `GYRO_DATA_X1 = 0x11`, `PWR_MGMT0 = 0x1F`, `GYRO_CONFIG0 = 0x20`, `ACCEL_CONFIG0 = 0x21`.
 *      - `ICM-42688-P / 42605`   : `TEMP_DATA1 = 0x1D`, `ACCEL_DATA_X1 = 0x1F`, `PWR_MGMT0 = 0x4E`.
 *    Using `ICM-42688-P` addresses on `ESP32-S3-BOX` will leave the sensor asleep!
 *
 * 3. `PWR_MGMT0` Timing Requirement on `ICM-42607-P / 42670-P`:
 *    Per the InvenSense datasheet, when transitioning Accel/Gyro from OFF to Low-Noise
 *    mode (`PWR_MGMT0 = 0x0F`), host software MUST wait at least 200 us before issuing
 *    any subsequent register write, and ~45 ms for the gyroscope MEMS drive loop to
 *    settle (prior to settling, unread data registers output the sentinel `-32768` / `0x8000`).
 *
 * 4. Shared `I2C0` Clock Rate Selection (`100 kHz`):
 *    `TT21100`, `ES8311`, and `ES7210` all operate at `100 kHz` on `I2C0`. Keeping the IMU
 *    device handle at `100 kHz` avoids reconfiguring the ESP32-S3 I2C peripheral timing
 *    registers between concurrent LVGL touch polls and IMU reads, while a 14-byte burst
 *    read still completes in ~1.4 ms (easily supporting 50..100 Hz motion updates).
 * ============================================================================
 */

#include "s3box_imu.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_check.h"
#include "esp_log.h"

static const char *TAG = "s3box_imu";

/* Shared I2C0 pins (used only if standalone bus creation is requested) */
#define BOX_I2C_PORT                   I2C_NUM_0
#define BOX_I2C_PIN_SDA                GPIO_NUM_8
#define BOX_I2C_PIN_SCL                GPIO_NUM_18
#define BOX_IMU_I2C_CLK_HZ             (100 * 1000)
#define BOX_IMU_I2C_TIMEOUT_MS         50

/* Common InvenSense identification register across ICM-426xx and MPU-6050/6500 */
#define IMU_REG_WHO_AM_I               0x75
#define WHO_AM_I_ICM42607P             0x60
#define WHO_AM_I_ICM42670P             0x67
#define WHO_AM_I_MPU6050               0x68
#define WHO_AM_I_MPU6500               0x70
#define WHO_AM_I_MPU9250               0x71
#define WHO_AM_I_MPU6555               0x72
#define WHO_AM_I_MPU6886_ALT           0x98

/* ICM-42607-P / ICM-42670-P Bank 0 Register Map */
#define ICM42607_REG_SIGNAL_PATH_RESET 0x02  /* Bit 4 (0x10) = SOFT_RESET_DEVICE_CONFIG */
#define ICM42607_REG_TEMP_DATA1        0x09  /* 14-byte burst: TEMP(2) + ACCEL(6) + GYRO(6) */
#define ICM42607_REG_PWR_MGMT0         0x1F  /* Bits[3:2]=GYRO_MODE, Bits[1:0]=ACCEL_MODE */
#define ICM42607_REG_GYRO_CONFIG0      0x20  /* Bits[6:5]=UI_FS_SEL, Bits[3:0]=ODR */
#define ICM42607_REG_ACCEL_CONFIG0     0x21  /* Bits[6:5]=UI_FS_SEL, Bits[3:0]=ODR */

/* ICM-42607-P / ICM-42670-P Configuration Constants */
#define ICM42607_SOFT_RESET_CMD        0x10
#define ICM42607_PWR_6AXIS_LOW_NOISE   0x0F  /* Gyro LN (0b11 << 2) | Accel LN (0b11) */
#define ICM42607_GYRO_500DPS_100HZ     0x49  /* UI_FS_SEL=0b10 (+-500 dps) | ODR=0x09 (100 Hz) */
#define ICM42607_ACCEL_2G_100HZ        0x69  /* UI_FS_SEL=0b11 (+-2 g)     | ODR=0x09 (100 Hz) */
#define ICM42607_INVALID_SAMPLE        (-32768)

/* MPU-6050 / MPU-6500 Register Map */
#define MPU6050_REG_SMPLRT_DIV         0x19
#define MPU6050_REG_CONFIG             0x1A
#define MPU6050_REG_GYRO_CONFIG        0x1B
#define MPU6050_REG_ACCEL_CONFIG       0x1C
#define MPU6050_REG_ACCEL_XOUT_H       0x3B  /* 14-byte burst: ACCEL(6) + TEMP(2) + GYRO(6) */
#define MPU6050_REG_PWR_MGMT_1         0x6B

/* Scale factors matching +-2 g (16384 LSB/g) and +-500 dps (65.5 LSB/dps) */
#define ACCEL_SENSITIVITY_2G           16384.0f
#define GYRO_SENSITIVITY_500DPS        65.5f

static i2c_master_bus_handle_t s_i2c_bus   = NULL;
static i2c_master_dev_handle_t s_imu_dev   = NULL;
static s3box_imu_chip_t        s_chip_type = S3BOX_IMU_CHIP_NONE;
static uint8_t                 s_i2c_addr  = 0;
static uint8_t                 s_who_am_i  = 0;

static esp_err_t imu_write_reg(uint8_t reg, uint8_t val)
{
    const uint8_t tx[2] = {reg, val};
    return i2c_master_transmit(s_imu_dev, tx, sizeof(tx), BOX_IMU_I2C_TIMEOUT_MS);
}

static esp_err_t imu_read_regs(uint8_t start_reg, uint8_t *rx_buf, size_t len)
{
    return i2c_master_transmit_receive(s_imu_dev, &start_reg, 1,
                                       rx_buf, len, BOX_IMU_I2C_TIMEOUT_MS);
}

static inline int16_t be16_to_i16(uint8_t msb, uint8_t lsb)
{
    return (int16_t)(((uint16_t)msb << 8) | (uint16_t)lsb);
}

static esp_err_t configure_icm42607(void)
{
    /* 1. Trigger software reset and allow OTP / internal MCLK reload (10 ms) */
    ESP_RETURN_ON_ERROR(imu_write_reg(ICM42607_REG_SIGNAL_PATH_RESET, ICM42607_SOFT_RESET_CMD),
                        TAG, "ICM42607 soft-reset failed");
    vTaskDelay(pdMS_TO_TICKS(10));

    /* 2. Set +-500 dps & +-2 g at 100 Hz ODR before enabling sensors */
    ESP_RETURN_ON_ERROR(imu_write_reg(ICM42607_REG_GYRO_CONFIG0, ICM42607_GYRO_500DPS_100HZ),
                        TAG, "ICM42607 GYRO_CONFIG0 write failed");
    ESP_RETURN_ON_ERROR(imu_write_reg(ICM42607_REG_ACCEL_CONFIG0, ICM42607_ACCEL_2G_100HZ),
                        TAG, "ICM42607 ACCEL_CONFIG0 write failed");

    /* 3. Enable 6-axis Low-Noise mode and wait 50 ms (>=200 us reg lock + 45 ms gyro wakeup) */
    ESP_RETURN_ON_ERROR(imu_write_reg(ICM42607_REG_PWR_MGMT0, ICM42607_PWR_6AXIS_LOW_NOISE),
                        TAG, "ICM42607 PWR_MGMT0 write failed");
    vTaskDelay(pdMS_TO_TICKS(50));
    return ESP_OK;
}

static esp_err_t configure_mpu6050(void)
{
    /* 1. Reset device and wake up using X-gyro PLL clock reference */
    ESP_RETURN_ON_ERROR(imu_write_reg(MPU6050_REG_PWR_MGMT_1, 0x80),
                        TAG, "MPU6050 reset failed");
    vTaskDelay(pdMS_TO_TICKS(50));
    ESP_RETURN_ON_ERROR(imu_write_reg(MPU6050_REG_PWR_MGMT_1, 0x01),
                        TAG, "MPU6050 wakeup failed");
    vTaskDelay(pdMS_TO_TICKS(20));

    /* 2. Set DLPF ~44 Hz (1 kHz base), 100 Hz sample rate (div=9), +-500 dps, +-2 g */
    ESP_RETURN_ON_ERROR(imu_write_reg(MPU6050_REG_CONFIG, 0x03), TAG, "MPU6050 CONFIG failed");
    ESP_RETURN_ON_ERROR(imu_write_reg(MPU6050_REG_SMPLRT_DIV, 0x09), TAG, "MPU6050 SMPLRT failed");
    ESP_RETURN_ON_ERROR(imu_write_reg(MPU6050_REG_GYRO_CONFIG, 0x08), TAG, "MPU6050 GYRO_CFG failed");
    ESP_RETURN_ON_ERROR(imu_write_reg(MPU6050_REG_ACCEL_CONFIG, 0x00), TAG, "MPU6050 ACCEL_CFG failed");
    vTaskDelay(pdMS_TO_TICKS(20));
    return ESP_OK;
}

esp_err_t s3box_imu_init(i2c_master_bus_handle_t shared_i2c_bus)
{
    if (s_chip_type != S3BOX_IMU_CHIP_NONE) {
        return ESP_OK;
    }

    if (shared_i2c_bus != NULL) {
        s_i2c_bus = shared_i2c_bus;
    } else if (s_i2c_bus == NULL) {
        const i2c_master_bus_config_t bus_cfg = {
            .i2c_port          = BOX_I2C_PORT,
            .sda_io_num        = BOX_I2C_PIN_SDA,
            .scl_io_num        = BOX_I2C_PIN_SCL,
            .clk_source        = I2C_CLK_SRC_DEFAULT,
            .glitch_ignore_cnt = 7,
            .flags = {
                .enable_internal_pullup = true,
            },
        };
        ESP_RETURN_ON_ERROR(i2c_new_master_bus(&bus_cfg, &s_i2c_bus),
                            TAG, "Failed to create standalone I2C0 bus");
    }

    /* Probe candidate IMU addresses (0x68 standard on ESP32-S3-BOX, 0x69 if AD0 high) */
    const uint8_t candidate_addrs[2] = {0x68, 0x69};
    for (size_t i = 0; i < 2; i++) {
        uint8_t addr = candidate_addrs[i];
        if (i2c_master_probe(s_i2c_bus, addr, BOX_IMU_I2C_TIMEOUT_MS) != ESP_OK) {
            continue;
        }

        const i2c_device_config_t dev_cfg = {
            .dev_addr_length = I2C_ADDR_BIT_LEN_7,
            .device_address  = addr,
            .scl_speed_hz    = BOX_IMU_I2C_CLK_HZ,
        };
        if (i2c_master_bus_add_device(s_i2c_bus, &dev_cfg, &s_imu_dev) != ESP_OK) {
            continue;
        }

        uint8_t who = 0;
        if (imu_read_regs(IMU_REG_WHO_AM_I, &who, 1) == ESP_OK) {
            s_i2c_addr = addr;
            s_who_am_i = who;
            break;
        }

        i2c_master_bus_rm_device(s_imu_dev);
        s_imu_dev = NULL;
    }

    if (s_imu_dev == NULL) {
        ESP_LOGE(TAG, "No IMU responded at I2C0 0x68 or 0x69.");
        return ESP_ERR_NOT_FOUND;
    }

    /* Match WHO_AM_I (0x75) against supported InvenSense 6-axis chip families */
    esp_err_t cfg_err = ESP_ERR_NOT_SUPPORTED;
    switch (s_who_am_i) {
        case WHO_AM_I_ICM42607P:
            s_chip_type = S3BOX_IMU_CHIP_ICM42607P;
            cfg_err = configure_icm42607();
            break;
        case WHO_AM_I_ICM42670P:
            s_chip_type = S3BOX_IMU_CHIP_ICM42670P;
            cfg_err = configure_icm42607();
            break;
        case WHO_AM_I_MPU6050:
        case WHO_AM_I_MPU6500:
        case WHO_AM_I_MPU9250:
        case WHO_AM_I_MPU6555:
        case WHO_AM_I_MPU6886_ALT:
            s_chip_type = S3BOX_IMU_CHIP_MPU6050;
            cfg_err = configure_mpu6050();
            break;
        default:
            ESP_LOGE(TAG, "Unsupported IMU at 0x%02X (WHO_AM_I=0x%02X)", s_i2c_addr, s_who_am_i);
            i2c_master_bus_rm_device(s_imu_dev);
            s_imu_dev = NULL;
            return ESP_ERR_NOT_SUPPORTED;
    }

    if (cfg_err != ESP_OK) {
        s_chip_type = S3BOX_IMU_CHIP_NONE;
        i2c_master_bus_rm_device(s_imu_dev);
        s_imu_dev = NULL;
        return cfg_err;
    }

    ESP_LOGI(TAG, "Detected %s at I2C0 0x%02X (WHO_AM_I=0x%02X, +-2g, +-500dps, 100Hz)",
             s3box_imu_get_chip_name(), s_i2c_addr, s_who_am_i);
    return ESP_OK;
}

esp_err_t s3box_imu_read(s3box_imu_data_t *out_data)
{
    ESP_RETURN_ON_FALSE(out_data != NULL, ESP_ERR_INVALID_ARG, TAG, "out_data is NULL");
    ESP_RETURN_ON_FALSE(s_imu_dev != NULL && s_chip_type != S3BOX_IMU_CHIP_NONE,
                        ESP_ERR_INVALID_STATE, TAG, "IMU not initialized");

    uint8_t raw[14] = {0};

    if (s_chip_type == S3BOX_IMU_CHIP_ICM42607P || s_chip_type == S3BOX_IMU_CHIP_ICM42670P) {
        /* ICM-42607-P / 42670-P layout from 0x09: TEMP(2) + ACCEL_XYZ(6) + GYRO_XYZ(6) */
        ESP_RETURN_ON_ERROR(imu_read_regs(ICM42607_REG_TEMP_DATA1, raw, sizeof(raw)),
                            TAG, "ICM42607 burst read failed");

        int16_t raw_temp = be16_to_i16(raw[0],  raw[1]);
        int16_t raw_ax   = be16_to_i16(raw[2],  raw[3]);
        int16_t raw_ay   = be16_to_i16(raw[4],  raw[5]);
        int16_t raw_az   = be16_to_i16(raw[6],  raw[7]);
        int16_t raw_gx   = be16_to_i16(raw[8],  raw[9]);
        int16_t raw_gy   = be16_to_i16(raw[10], raw[11]);
        int16_t raw_gz   = be16_to_i16(raw[12], raw[13]);

        if (raw_ax == ICM42607_INVALID_SAMPLE) raw_ax = 0;
        if (raw_ay == ICM42607_INVALID_SAMPLE) raw_ay = 0;
        if (raw_az == ICM42607_INVALID_SAMPLE) raw_az = 0;
        if (raw_gx == ICM42607_INVALID_SAMPLE) raw_gx = 0;
        if (raw_gy == ICM42607_INVALID_SAMPLE) raw_gy = 0;
        if (raw_gz == ICM42607_INVALID_SAMPLE) raw_gz = 0;

        out_data->accel_x_g  = (float)raw_ax / ACCEL_SENSITIVITY_2G;
        out_data->accel_y_g  = (float)raw_ay / ACCEL_SENSITIVITY_2G;
        out_data->accel_z_g  = (float)raw_az / ACCEL_SENSITIVITY_2G;
        out_data->gyro_x_dps = (float)raw_gx / GYRO_SENSITIVITY_500DPS;
        out_data->gyro_y_dps = (float)raw_gy / GYRO_SENSITIVITY_500DPS;
        out_data->gyro_z_dps = (float)raw_gz / GYRO_SENSITIVITY_500DPS;
        out_data->temp_c     = (raw_temp == ICM42607_INVALID_SAMPLE)
                               ? 25.0f
                               : (((float)raw_temp / 128.0f) + 25.0f);
    } else {
        /* MPU-6050 / 6500 layout from 0x3B: ACCEL_XYZ(6) + TEMP(2) + GYRO_XYZ(6) */
        ESP_RETURN_ON_ERROR(imu_read_regs(MPU6050_REG_ACCEL_XOUT_H, raw, sizeof(raw)),
                            TAG, "MPU6050 burst read failed");

        int16_t raw_ax   = be16_to_i16(raw[0],  raw[1]);
        int16_t raw_ay   = be16_to_i16(raw[2],  raw[3]);
        int16_t raw_az   = be16_to_i16(raw[4],  raw[5]);
        int16_t raw_temp = be16_to_i16(raw[6],  raw[7]);
        int16_t raw_gx   = be16_to_i16(raw[8],  raw[9]);
        int16_t raw_gy   = be16_to_i16(raw[10], raw[11]);
        int16_t raw_gz   = be16_to_i16(raw[12], raw[13]);

        out_data->accel_x_g  = (float)raw_ax / ACCEL_SENSITIVITY_2G;
        out_data->accel_y_g  = (float)raw_ay / ACCEL_SENSITIVITY_2G;
        out_data->accel_z_g  = (float)raw_az / ACCEL_SENSITIVITY_2G;
        out_data->gyro_x_dps = (float)raw_gx / GYRO_SENSITIVITY_500DPS;
        out_data->gyro_y_dps = (float)raw_gy / GYRO_SENSITIVITY_500DPS;
        out_data->gyro_z_dps = (float)raw_gz / GYRO_SENSITIVITY_500DPS;
        out_data->temp_c     = ((float)raw_temp / 340.0f) + 36.53f;
    }

    return ESP_OK;
}

s3box_imu_chip_t s3box_imu_get_chip_type(void)
{
    return s_chip_type;
}

const char *s3box_imu_get_chip_name(void)
{
    switch (s_chip_type) {
        case S3BOX_IMU_CHIP_ICM42607P: return "ICM-42607-P";
        case S3BOX_IMU_CHIP_ICM42670P: return "ICM-42670-P";
        case S3BOX_IMU_CHIP_MPU6050:   return "MPU-6050/6500";
        default:                       return "None";
    }
}

uint8_t s3box_imu_get_i2c_addr(void)
{
    return s_i2c_addr;
}
