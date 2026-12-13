/*
 * SPDX-License-Identifier: Apache-2.0
 * Copyright (c) 2026 TinyAlg
 */

/**
 * @file s3box_display.h
 * @brief Standalone LCD, Capacitive Touch, Capacitive Home Button, and PWM Backlight
 *        driver for the original Espressif ESP32-S3-BOX (ILI9342C + TT21100)
 *        on ESP-IDF v5.x + LVGL 9.
 *
 * Designed as a clean, patch-free replacement for the deprecated `espressif/esp-box` BSP.
 * It initializes only the display/input subsystem (SPI LCD, I2C touch + home key, LEDC
 * backlight, and `esp_lvgl_port`) using the modern `driver/i2c_master.h` API.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "driver/i2c_master.h"
#include "esp_err.h"
#include "lvgl.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Native horizontal resolution of the ESP32-S3-BOX ILI9342C panel. */
#define S3BOX_LCD_H_RES  320

/** Native vertical resolution of the ESP32-S3-BOX ILI9342C panel. */
#define S3BOX_LCD_V_RES  240

/**
 * @brief Callback signature for the red circle capacitive Home button below the screen.
 *
 * @note Invoked from an LVGL timer inside the `esp_lvgl_port` task (the LVGL lock is
 *       already held). You may call `lv_*` functions directly without `lvgl_port_lock()`.
 *
 * @param[in] pressed  `true` when touched/pressed, `false` when released.
 * @param[in] user_ctx Opaque user pointer passed to `s3box_display_register_home_button_cb()`.
 */
typedef void (*s3box_home_btn_cb_t)(bool pressed, void *user_ctx);

/**
 * @brief Initialize the ESP32-S3-BOX LCD panel, TT21100 touch + home button controller,
 *        LEDC PWM backlight, and the `esp_lvgl_port` background task.
 *
 * @note The backlight starts at 0% brightness to avoid boot flashes. Call
 *       `s3box_display_set_brightness()` after building your initial LVGL UI.
 *
 * @return Pointer to the registered LVGL `lv_display_t` instance.
 */
lv_display_t *s3box_display_init(void);

/**
 * @brief Same as `s3box_display_init()`, but optionally reuses an existing `I2C0` master
 *        bus handle (e.g., from `s3box_audio_get_i2c_bus()` when audio is initialized first).
 *
 * @note If `TT21100` (`0x24`) does not ACK immediately at boot, a self-terminating
 *       background task automatically probes `0x24` every 250 ms and hot-attaches touch
 *       and the capacitive Home button to LVGL as soon as the controller responds.
 *
 * @param[in] shared_i2c_bus Existing `i2c_master_bus_handle_t` for I2C0, or NULL to create one.
 * @return Pointer to the registered LVGL `lv_display_t` instance.
 */
lv_display_t *s3box_display_init_with_i2c(i2c_master_bus_handle_t shared_i2c_bus);

/**
 * @brief Set the LCD backlight brightness level using LEDC PWM.
 *
 * @param[in] brightness_percent Brightness from 0 (off) to 100 (maximum).
 * @return ESP_OK on success, or an ESP-IDF LEDC error code.
 */
esp_err_t s3box_display_set_brightness(uint8_t brightness_percent);

/**
 * @brief Convenience wrapper to turn the LCD backlight fully on (100%) or off (0%).
 */
esp_err_t s3box_display_set_backlight(bool on);

/**
 * @brief Dynamically flip both the ILI9342C LCD hardware scan direction (`MADCTL`)
 *        and TT21100 touch coordinates by 180 degrees (zero CPU rotation overhead).
 *
 * @param[in] upside_down `false` for normal 0-degree landscape orientation,
 *                        `true` for 180-degree inverted landscape orientation.
 * @return ESP_OK on success, or an ESP-IDF error code.
 */
esp_err_t s3box_display_set_upside_down(bool upside_down);

/**
 * @brief Return `true` if the display is currently rotated 180 degrees (upside-down).
 */
bool s3box_display_is_upside_down(void);

/**
 * @brief Register an event callback for the red circle capacitive Home button.
 *
 * On the original ESP32-S3-BOX, the red circle printed on the front bezel below
 * the LCD is connected to Button Channel 0 of the TT21100 touch controller.
 *
 * @param[in] cb       Callback invoked on press/release edges (pass NULL to unregister).
 * @param[in] user_ctx Optional user context pointer forwarded to `cb`.
 */
void s3box_display_register_home_button_cb(s3box_home_btn_cb_t cb, void *user_ctx);

/**
 * @brief Poll the latest cached state of the red circle capacitive Home button.
 *
 * @return `true` if currently pressed, `false` otherwise.
 */
bool s3box_display_is_home_button_pressed(void);

/**
 * @brief Retrieve the LVGL touch input device handle (`TT21100`),
 *        or NULL if touch has not been initialized / hot-attached yet.
 */
lv_indev_t *s3box_display_get_touch_indev(void);

/**
 * @brief Retrieve the initialized `i2c_master_bus_handle_t` for I2C0 (SDA=GPIO8, SCL=GPIO18).
 *
 * Shared across TT21100 (0x24), ES8311 Audio DAC (0x18), ES7210 Audio ADC (0x40), and IMU.
 * Useful for attaching extra I2C0 peripherals (such as the onboard IMU) when `s3box_display`
 * created the bus. (When using `s3box_audio`, prefer calling `s3box_audio_init(NULL)` first
 * and passing `s3box_audio_get_i2c_bus()` into `s3box_display_init_with_i2c()`.)
 */
i2c_master_bus_handle_t s3box_display_get_i2c_bus(void);

#ifdef __cplusplus
}
#endif
