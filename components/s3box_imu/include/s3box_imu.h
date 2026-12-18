/*
 * SPDX-License-Identifier: Apache-2.0
 * Copyright (c) 2026 TinyAlg
 */

/**
 * @file s3box_imu.h
 * @brief 6-axis IMU (accelerometer, gyroscope, and die temperature) driver for the
 *        original Espressif ESP32-S3-BOX over `I2C0` (`driver/i2c_master.h`).
 *
 * Probes I2C addresses `0x68` and `0x69`, reads `WHO_AM_I` (`0x75`), and configures
 * supported InvenSense 6-axis IMUs:
 *   - `ICM-42607-P` (`WHO_AM_I = 0x60`): Standard IMU on the original ESP32-S3-BOX
 *   - `ICM-42670-P` (`WHO_AM_I = 0x67`): Register-compatible variant
 *   - `MPU-6050` / `MPU-6500` (`WHO_AM_I = 0x68 / 0x70 / 0x71 / 0x72 / 0x98`)
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "driver/i2c_master.h"
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Supported onboard IMU models. */
typedef enum {
    S3BOX_IMU_CHIP_NONE = 0,
    S3BOX_IMU_CHIP_ICM42607P,   /**< TDK InvenSense ICM-42607-P (WHO_AM_I = 0x60) */
    S3BOX_IMU_CHIP_ICM42670P,   /**< TDK InvenSense ICM-42670-P (WHO_AM_I = 0x67) */
    S3BOX_IMU_CHIP_MPU6050,     /**< InvenSense MPU-6050 / MPU-6500 family */
} s3box_imu_chip_t;

/** Scaled 6-axis motion and die temperature sample. */
typedef struct {
    float accel_x_g;    /**< X-axis linear acceleration in g (1.0 g ~= 9.80665 m/s^2) */
    float accel_y_g;    /**< Y-axis linear acceleration in g */
    float accel_z_g;    /**< Z-axis linear acceleration in g */
    float gyro_x_dps;   /**< X-axis angular rate in degrees/second */
    float gyro_y_dps;   /**< Y-axis angular rate in degrees/second */
    float gyro_z_dps;   /**< Z-axis angular rate in degrees/second */
    float temp_c;       /**< IMU die temperature in degrees Celsius */
} s3box_imu_data_t;

/**
 * @brief Probes, detects, and initializes the onboard 6-axis IMU on `I2C0`.
 *
 * Configures full-scale ranges to `+-2 g` (16384 LSB/g) and `+-500 dps` (65.5 LSB/dps)
 * at a `100 Hz` output data rate in low-noise mode.
 *
 * @param[in] shared_i2c_bus Existing `i2c_master_bus_handle_t` from
 *                           `s3box_audio_get_i2c_bus()` or `s3box_display_get_i2c_bus()`,
 *                           or `NULL` to create `I2C0` (`SDA=GPIO8`, `SCL=GPIO18`) internally.
 * @return
 *      - `ESP_OK` on success
 *      - `ESP_ERR_NOT_FOUND` if no supported IMU responds at `0x68` or `0x69`
 *      - Other ESP-IDF error codes on bus failure
 */
esp_err_t s3box_imu_init(i2c_master_bus_handle_t shared_i2c_bus);

/**
 * @brief Reads accelerometer, gyroscope, and die temperature registers in a single
 *        14-byte I2C burst and converts them to physical units.
 *
 * @param[out] out_data Destination struct for scaled sensor readings.
 * @return `ESP_OK` on success, or an ESP-IDF error code.
 */
esp_err_t s3box_imu_read(s3box_imu_data_t *out_data);

/**
 * @brief Gets the detected IMU chip type.
 *
 * @return Detected `s3box_imu_chip_t` value, or `S3BOX_IMU_CHIP_NONE` if uninitialized.
 */
s3box_imu_chip_t s3box_imu_get_chip_type(void);

/**
 * @brief Gets the detected IMU model name string (for example, `"ICM-42607-P"`).
 *
 * @return Null-terminated model name string.
 */
const char *s3box_imu_get_chip_name(void);

/**
 * @brief Gets the active 7-bit I2C address (`0x68` or `0x69`).
 *
 * @return 7-bit I2C address, or `0` if uninitialized.
 */
uint8_t s3box_imu_get_i2c_addr(void);

#ifdef __cplusplus
}
#endif
