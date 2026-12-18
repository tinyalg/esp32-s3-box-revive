/*
 * SPDX-License-Identifier: Apache-2.0
 * Copyright (c) 2026 TinyAlg
 */

/**
 * @file s3box_display.h
 * @brief LCD, capacitive touch, Home button, and PWM backlight driver for the
 *        original Espressif ESP32-S3-BOX (ILI9342C + TT21100) on ESP-IDF v5.x and LVGL 9.
 *
 * Provides a standalone display and input component as an alternative to the
 * deprecated `espressif/esp-box` BSP, using `driver/i2c_master.h` and `esp_lvgl_port`.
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
 * @brief Callback type for the capacitive Home button below the display.
 *
 * @note Runs from an LVGL timer inside the `esp_lvgl_port` task while the LVGL
 *       lock is held. You can call `lv_*` functions directly without calling
 *       `lvgl_port_lock()`.
 *
 * @param[in] pressed  `true` when pressed, `false` when released.
 * @param[in] user_ctx User context pointer passed to `s3box_display_register_home_button_cb()`.
 */
typedef void (*s3box_home_btn_cb_t)(bool pressed, void *user_ctx);

/**
 * @brief Initializes the LCD panel, TT21100 touch and Home button controller,
 *        LEDC PWM backlight, and `esp_lvgl_port` task.
 *
 * @note The backlight starts at 0% brightness to prevent boot artifacts. Call
 *       `s3box_display_set_brightness()` after creating the initial LVGL UI.
 *
 * @return Pointer to the registered LVGL `lv_display_t` instance.
 */
lv_display_t *s3box_display_init(void);

/**
 * @brief Initializes the display subsystem using an existing `I2C0` master bus handle.
 *
 * @note If `TT21100` (`0x24`) does not acknowledge during boot, a background task
 *       polls `0x24` every 250 ms, attaches touch and Home button input to LVGL once
 *       the controller responds, and then exits.
 *
 * @param[in] shared_i2c_bus Existing `i2c_master_bus_handle_t` for `I2C0`, or `NULL`
 *                           to create a new bus internally.
 * @return Pointer to the registered LVGL `lv_display_t` instance.
 */
lv_display_t *s3box_display_init_with_i2c(i2c_master_bus_handle_t shared_i2c_bus);

/**
 * @brief Sets the LCD backlight brightness level via LEDC PWM.
 *
 * @param[in] brightness_percent Brightness percentage from 0 (off) to 100 (maximum).
 * @return `ESP_OK` on success, or an ESP-IDF LEDC error code.
 */
esp_err_t s3box_display_set_brightness(uint8_t brightness_percent);

/**
 * @brief Turns the LCD backlight on (100%) or off (0%).
 *
 * @param[in] on `true` for 100% brightness, `false` for 0%.
 * @return `ESP_OK` on success, or an ESP-IDF LEDC error code.
 */
esp_err_t s3box_display_set_backlight(bool on);

/**
 * @brief Rotates the display and touch coordinates by 180 degrees in hardware.
 *
 * Updates the ILI9342C scan direction (`MADCTL`) and TT21100 axis mirroring without
 * software frame-buffer rotation.
 *
 * @param[in] upside_down `false` for 0-degree landscape orientation,
 *                        `true` for 180-degree inverted landscape orientation.
 * @return `ESP_OK` on success, or an ESP-IDF error code.
 */
esp_err_t s3box_display_set_upside_down(bool upside_down);

/**
 * @brief Checks whether the display is rotated 180 degrees.
 *
 * @return `true` if rotated 180 degrees, `false` otherwise.
 */
bool s3box_display_is_upside_down(void);

/**
 * @brief Registers a callback for the capacitive Home button below the screen.
 *
 * On the original ESP32-S3-BOX, the red circle on the front bezel connects to
 * button channel 0 of the TT21100 touch controller.
 *
 * @param[in] cb       Callback invoked on press and release transitions, or `NULL` to clear.
 * @param[in] user_ctx Optional user context pointer passed to `cb`.
 */
void s3box_display_register_home_button_cb(s3box_home_btn_cb_t cb, void *user_ctx);

/**
 * @brief Gets the cached state of the capacitive Home button.
 *
 * @return `true` if pressed, `false` otherwise.
 */
bool s3box_display_is_home_button_pressed(void);

/**
 * @brief Gets the LVGL touch input device handle (`TT21100`).
 *
 * @return Pointer to `lv_indev_t`, or `NULL` if touch is not attached yet.
 */
lv_indev_t *s3box_display_get_touch_indev(void);

/**
 * @brief Gets the `i2c_master_bus_handle_t` for `I2C0` (`SDA=GPIO8`, `SCL=GPIO18`).
 *
 * `I2C0` is shared by TT21100 (`0x24`), ES8311 (`0x18`), ES7210 (`0x40`), and the
 * onboard IMU (`0x68`). When using both `s3box_audio` and `s3box_display`, initialize
 * `s3box_audio_init(NULL)` first and pass `s3box_audio_get_i2c_bus()` to
 * `s3box_display_init_with_i2c()`.
 *
 * @return Initialized `i2c_master_bus_handle_t`, or `NULL` if uninitialized.
 */
i2c_master_bus_handle_t s3box_display_get_i2c_bus(void);

#ifdef __cplusplus
}
#endif
