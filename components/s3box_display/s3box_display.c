/*
 * SPDX-License-Identifier: Apache-2.0
 * Copyright (c) 2026 TinyAlg
 */

/**
 * @file s3box_display.c
 * @brief Hardware bring-up for the original ESP32-S3-BOX display, touch, home key, and backlight.
 *
 * ============================================================================
 * HARDWARE NOTES & VERIFIED FINDINGS (Original ESP32-S3-BOX, 16MB Flash / 8MB OPI PSRAM)
 * ============================================================================
 * 1. ILI9342C Custom Vendor Initialization:
 *    The original ESP32-S3-BOX uses an Ilitek ILI9342C (native 320x240 landscape) controller.
 *    Passing `s_ili9342c_init_cmds` (unlocking `0xC8: FF 93 42`, configuring VCOM/power, and
 *    setting 240 gate lines) via `ili9341_vendor_config_t` is mandatory to start its charge pump.
 *
 * 2. Reset Pin (`GPIO 48`) Polarity — Original BOX vs. BOX-3 trap:
 *    - `ESP32-S3-BOX-3` has an external MOSFET inverter on `GPIO 48` (Active-HIGH reset).
 *    - Hardware SPI probing (`RDDID 0x04`) on the **original ESP32-S3-BOX** proved `GPIO 48`
 *      is a **standard Active-LOW reset** (panel runs when `GPIO 48 = HIGH`).
 *
 * 3. Shared Reset Line (`GPIO 48`) between LCD and Touch (`TT21100`):
 *    `GPIO 48` resets both ILI9342C and TT21100 simultaneously. `TT21100` MUST be configured
 *    with `.rst_gpio_num = GPIO_NUM_NC` so touch init never re-pulses `GPIO 48`.
 *
 * 4. Color Inversion, BGR Order, Endianness, and Zero-Overhead 180-Degree Rotation:
 *    - `esp_lcd_panel_invert_color(panel, false)` yields true colors, subpixel order is
 *      `LCD_RGB_ELEMENT_ORDER_BGR`, and `.flags.swap_bytes = true` handles SPI big-endian RGB565.
 *    - Because ILI9342C has an exact 320x240 GRAM matrix, flipping `MADCTL` `MX`/`MY` via
 *      `esp_lcd_panel_mirror(panel, !upside_down, !upside_down)` paired with flipping TT21100
 *      `mirror_x = !upside_down, mirror_y = upside_down` achieves instant 180-degree rotation
 *      in hardware without software buffer rotation or coordinate offset shifts.
 *
 * 5. TT21100 Polling & Red Circle Capacitive Home Button:
 *    - `.int_gpio_num = GPIO_NUM_NC` avoids level-triggered `INT` (`GPIO 3`) lockups.
 *    - The red circle below the screen is wired to TT21100 Button 0. An LVGL timer reads
 *      cached button state via `esp_lcd_touch_get_button_state()` thread-safely.
 *
 * 6. Muted Warm-Reset I2C0 Interaction with ES7210 & Automatic Touch Hot-Attach:
 *    - Once `ES7210` (dual-mic ADC on shared `I2C0`) has been active, its external `VMID` /
 *      `MICBIAS` decoupling capacitors hold charge. If the user engages Hardware Mute
 *      (`MUTE_PWR` cut, red LED ON) and presses Reset, `ES7210` can disturb `I2C0` while
 *      `I2S0 MCLK` is stopped—until `s3box_audio_init()` starts `I2S0 MCLK` (or Mute is
 *      released), at which point `I2C0` immediately operates normally.
 *    - Best practice when using both audio and display: call `s3box_audio_init(NULL)` FIRST
 *      so `I2S0 MCLK` stabilizes `I2C0` before `TT21100` resets and initializes.
 *    - Defense-in-depth: if `TT21100` (`0x24`) does not ACK during `s3box_display_init*()`,
 *      `tt21100_hot_attach_task` quietly probes `0x24` every 250 ms (without red error spam)
 *      and dynamically registers touch + Home button with LVGL the instant `0x24` responds.
 * ============================================================================
 */

#include "s3box_display.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/ledc.h"
#include "driver/spi_master.h"
#include "esp_check.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_vendor.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_ili9341.h"
#include "esp_lcd_touch.h"
#include "esp_lcd_touch_tt21100.h"
#include "esp_lvgl_port.h"

static const char *TAG = "s3box_display";

/* --------------------------------------------------------------------------
 * Pin & Peripheral Definitions (Original ESP32-S3-BOX)
 * -------------------------------------------------------------------------- */

/* LCD SPI interface (ILI9342C) */
#define BOX_LCD_SPI_HOST          SPI2_HOST
#define BOX_LCD_PCLK_HZ           (40 * 1000 * 1000) /* 40 MHz SPI pixel clock */
#define BOX_LCD_PIN_SCLK          GPIO_NUM_7
#define BOX_LCD_PIN_MOSI          GPIO_NUM_6
#define BOX_LCD_PIN_DC            GPIO_NUM_4
#define BOX_LCD_PIN_CS            GPIO_NUM_5
#define BOX_LCD_PIN_RST           GPIO_NUM_48       /* Shared Active-LOW reset (LCD + TT21100) */
#define BOX_LCD_DRAW_BUF_LINES    40                /* DMA bounce buffer height (320x40x2 = 25.6 KB) */

/* Backlight PWM (LEDC) */
#define BOX_BL_PIN                GPIO_NUM_45       /* Active-HIGH backlight on original BOX */
#define BOX_BL_LEDC_MODE          LEDC_LOW_SPEED_MODE /* ESP32-S3 supports Low-Speed LEDC mode only */
#define BOX_BL_LEDC_TIMER         LEDC_TIMER_0
#define BOX_BL_LEDC_CHANNEL       LEDC_CHANNEL_0
#define BOX_BL_LEDC_FREQ_HZ       5000              /* 5 kHz avoids visible flicker and coil whine */
#define BOX_BL_LEDC_DUTY_RES      LEDC_TIMER_10_BIT /* 0..1023 duty range */
#define BOX_BL_MAX_DUTY           ((1U << BOX_BL_LEDC_DUTY_RES) - 1U)

/* Shared I2C0 Bus & Touch Controller (TT21100 at 0x24) */
#define BOX_I2C_PORT              I2C_NUM_0
#define BOX_I2C_PIN_SDA           GPIO_NUM_8
#define BOX_I2C_PIN_SCL           GPIO_NUM_18
#define BOX_TOUCH_I2C_ADDR        ESP_LCD_TOUCH_IO_I2C_TT21100_ADDRESS /* 0x24 */
#define BOX_TOUCH_I2C_CLK_HZ      (100 * 1000)      /* 100 kHz standard clock for TT21100 stability */
#define BOX_HOME_BTN_POLL_MS      30                /* Match LVGL input polling cadence */
#define BOX_TOUCH_HOTPLUG_POLL_MS 250

/* LVGL port task stack size (LVGL 9 software renderer requires >= 8 KB) */
#define BOX_LVGL_TASK_STACK       8192

/* Module state handles */
static i2c_master_bus_handle_t s_i2c_bus           = NULL;
static esp_lcd_panel_handle_t  s_panel_handle      = NULL;
static esp_lcd_touch_handle_t  s_tp_handle         = NULL;
static lv_display_t           *s_lvgl_disp         = NULL;
static lv_indev_t             *s_touch_indev       = NULL;
static bool                    s_bl_ready          = false;
static volatile bool           s_upside_down       = false;

static s3box_home_btn_cb_t     s_home_btn_cb       = NULL;
static void                   *s_home_btn_user_ctx = NULL;
static volatile bool           s_home_btn_pressed  = false;

/* --------------------------------------------------------------------------
 * ILI9342C Custom Initialization Register Table
 * --------------------------------------------------------------------------
 * Note: Overwriting commands 0x36 (MADCTL) and 0x3A (COLMOD) triggers benign
 * warning logs from `esp_lcd_ili9341` confirming this table took effect.
 */
static const ili9341_lcd_init_cmd_t s_ili9342c_init_cmds[] = {
    /* Unlock ILI9342C extended command set */
    {0xC8, (uint8_t []){0xFF, 0x93, 0x42}, 3, 0},
    /* Power Control 1 & 2 (GVDD / step-up factor) */
    {0xC0, (uint8_t []){0x12, 0x12}, 2, 0},
    {0xC1, (uint8_t []){0x03}, 1, 0},
    /* VCOM Control 1 */
    {0xC5, (uint8_t []){0xF2}, 1, 0},
    /* RGB Interface Signal Control */
    {0xB0, (uint8_t []){0xE0}, 1, 0},
    /* Interface Control */
    {0xF6, (uint8_t []){0x01, 0x00, 0x00}, 3, 0},
    /* Display Inversion Control (2-dot inversion) */
    {0xB4, (uint8_t []){0x02}, 1, 0},
    /* Display Function Control: NL = 0x1D -> 8 * (29 + 1) = 240 gate lines */
    {0xB6, (uint8_t []){0x08, 0x82, 0x1D, 0x04}, 4, 0},
    /* Memory Access Control (MY=1, MX=1, MV=0, BGR=1) */
    {0x36, (uint8_t []){0xC8}, 1, 0},
    /* Pixel Format Set: 16 bits/pixel (RGB565) */
    {0x3A, (uint8_t []){0x55}, 1, 0},
    /* Positive & Negative Gamma Correction */
    {0xE0, (uint8_t []){0x00, 0x0C, 0x11, 0x04, 0x11, 0x08, 0x37, 0x89,
                        0x4C, 0x06, 0x0C, 0x0A, 0x2E, 0x34, 0x0F}, 15, 0},
    {0xE1, (uint8_t []){0x00, 0x0B, 0x11, 0x05, 0x13, 0x09, 0x33, 0x67,
                        0x48, 0x07, 0x0E, 0x0B, 0x2E, 0x33, 0x0F}, 15, 0},
    /* Exit Sleep Mode and wait 120 ms for internal charge pumps to stabilize */
    {0x11, NULL, 0, 120},
    /* Turn Display ON */
    {0x29, NULL, 0, 20},
};

/* --------------------------------------------------------------------------
 * Internal Helpers
 * -------------------------------------------------------------------------- */

/**
 * @brief If an I2C0 slave was interrupted mid-byte across MCU reset and holds SDA low,
 *        clock up to 9 SCL pulses + STOP condition before creating the I2C0 master bus.
 */
static void i2c0_bus_unstick_if_needed(void)
{
    const gpio_config_t in_cfg = {
        .pin_bit_mask = (1ULL << BOX_I2C_PIN_SDA) | (1ULL << BOX_I2C_PIN_SCL),
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    gpio_config(&in_cfg);
    esp_rom_delay_us(200);

    if (gpio_get_level(BOX_I2C_PIN_SDA) == 0) {
        ESP_LOGW(TAG, "I2C0 SDA held LOW; clocking 9 SCL recovery pulses...");
        gpio_set_level(BOX_I2C_PIN_SDA, 1);
        gpio_set_level(BOX_I2C_PIN_SCL, 1);
        const gpio_config_t od_cfg = {
            .pin_bit_mask = (1ULL << BOX_I2C_PIN_SDA) | (1ULL << BOX_I2C_PIN_SCL),
            .mode         = GPIO_MODE_INPUT_OUTPUT_OD,
            .pull_up_en   = GPIO_PULLUP_ENABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type    = GPIO_INTR_DISABLE,
        };
        gpio_config(&od_cfg);

        for (int i = 0; i < 9; i++) {
            gpio_set_level(BOX_I2C_PIN_SCL, 0);
            esp_rom_delay_us(10);
            gpio_set_level(BOX_I2C_PIN_SCL, 1);
            esp_rom_delay_us(10);
            if (gpio_get_level(BOX_I2C_PIN_SDA) == 1) {
                break;
            }
        }
        gpio_set_level(BOX_I2C_PIN_SCL, 0);
        esp_rom_delay_us(10);
        gpio_set_level(BOX_I2C_PIN_SDA, 0);
        esp_rom_delay_us(10);
        gpio_set_level(BOX_I2C_PIN_SCL, 1);
        esp_rom_delay_us(10);
        gpio_set_level(BOX_I2C_PIN_SDA, 1);
        esp_rom_delay_us(10);
    }
}

/**
 * @brief LVGL timer callback that inspects TT21100 Button 0 cached state.
 *
 * Runs inside the LVGL task right alongside `esp_lvgl_port`'s touch indev reader,
 * avoiding duplicate I2C reads and guaranteeing thread-safe LVGL widget access.
 */
static void home_button_poll_timer_cb(lv_timer_t *timer)
{
    (void)timer;
    if (s_tp_handle == NULL) {
        return;
    }

    uint8_t raw_state = 0;
    bool pressed = false;

    /* Returns ESP_OK once at least one button report (0x03) has been received */
    if (esp_lcd_touch_get_button_state(s_tp_handle, 0, &raw_state) == ESP_OK) {
        pressed = (raw_state != 0);
    }

    if (pressed != s_home_btn_pressed) {
        s_home_btn_pressed = pressed;
        ESP_LOGI(TAG, "Capacitive Home button %s", pressed ? "PRESSED" : "RELEASED");
        if (s_home_btn_cb != NULL) {
            s_home_btn_cb(pressed, s_home_btn_user_ctx);
        }
    }
}

/**
 * @brief Configure LEDC PWM on GPIO 45 with initial duty = 0 (backlight off).
 */
static esp_err_t backlight_pwm_init(void)
{
    const ledc_timer_config_t timer_cfg = {
        .speed_mode      = BOX_BL_LEDC_MODE,
        .duty_resolution = BOX_BL_LEDC_DUTY_RES,
        .timer_num       = BOX_BL_LEDC_TIMER,
        .freq_hz         = BOX_BL_LEDC_FREQ_HZ,
        .clk_cfg         = LEDC_AUTO_CLK,
    };
    ESP_RETURN_ON_ERROR(ledc_timer_config(&timer_cfg), TAG, "LEDC timer init failed");

    const ledc_channel_config_t ch_cfg = {
        .gpio_num   = BOX_BL_PIN,
        .speed_mode = BOX_BL_LEDC_MODE,
        .channel    = BOX_BL_LEDC_CHANNEL,
        .intr_type  = LEDC_INTR_DISABLE,
        .timer_sel  = BOX_BL_LEDC_TIMER,
        .duty       = 0, /* Keep screen dark until UI is rendered */
        .hpoint     = 0,
    };
    ESP_RETURN_ON_ERROR(ledc_channel_config(&ch_cfg), TAG, "LEDC channel init failed");

    s_bl_ready = true;
    return ESP_OK;
}

/**
 * @brief Quietly probe TT21100 (`0x24`) and, if responsive, initialize the driver
 *        and bind both touch XY and capacitive Home button polling to LVGL.
 */
static esp_err_t touch_tt21100_try_attach(void)
{
    if (s_touch_indev != NULL) {
        return ESP_OK;
    }

    /* Probe 0x24 first so we never spam error logs or leak panel_io handles on NACK */
    esp_err_t probe_err = i2c_master_probe(s_i2c_bus, BOX_TOUCH_I2C_ADDR, 50);
    if (probe_err != ESP_OK) {
        return probe_err;
    }

    esp_lcd_panel_io_handle_t tp_io_handle = NULL;
    esp_lcd_panel_io_i2c_config_t tp_io_cfg = ESP_LCD_TOUCH_IO_I2C_TT21100_CONFIG();
    tp_io_cfg.scl_speed_hz = BOX_TOUCH_I2C_CLK_HZ;

    ESP_RETURN_ON_ERROR(esp_lcd_new_panel_io_i2c(s_i2c_bus, &tp_io_cfg, &tp_io_handle),
                        TAG, "Failed to create TT21100 I2C panel IO");

    bool inv = s_upside_down;
    const esp_lcd_touch_config_t tp_cfg = {
        .x_max        = S3BOX_LCD_H_RES,
        .y_max        = S3BOX_LCD_V_RES,
        .rst_gpio_num = GPIO_NUM_NC, /* Shared GPIO 48 was already pulsed by LCD reset */
        .int_gpio_num = GPIO_NUM_NC, /* Timer polling avoids TT21100 level-INT latch */
        .levels = {
            .reset     = 0,
            .interrupt = 0,
        },
        .flags = {
            .swap_xy  = 0,
            .mirror_x = inv ? 0 : 1,
            .mirror_y = inv ? 1 : 0,
        },
    };

    esp_err_t tp_err = esp_lcd_touch_new_i2c_tt21100(tp_io_handle, &tp_cfg, &s_tp_handle);
    if (tp_err != ESP_OK) {
        esp_lcd_panel_io_del(tp_io_handle);
        s_tp_handle = NULL;
        return tp_err;
    }

    const lvgl_port_touch_cfg_t lvgl_touch_cfg = {
        .disp   = s_lvgl_disp,
        .handle = s_tp_handle,
    };
    s_touch_indev = lvgl_port_add_touch(&lvgl_touch_cfg);
    if (s_touch_indev == NULL) {
        esp_lcd_touch_del(s_tp_handle);
        esp_lcd_panel_io_del(tp_io_handle);
        s_tp_handle = NULL;
        return ESP_FAIL;
    }

    if (lvgl_port_lock(0)) {
        lv_timer_create(home_button_poll_timer_cb, BOX_HOME_BTN_POLL_MS, NULL);
        lvgl_port_unlock();
    }

    ESP_LOGI(TAG, "TT21100 touch + Home button initialized on I2C0 (SDA=%d, SCL=%d)",
             BOX_I2C_PIN_SDA, BOX_I2C_PIN_SCL);
    return ESP_OK;
}

/**
 * @brief Self-terminating background worker that hot-attaches TT21100 once I2C0
 *        stabilizes (e.g., right after I2S0 MCLK starts or Mute is released).
 */
static void tt21100_hot_attach_task(void *arg)
{
    (void)arg;
    while (s_touch_indev == NULL) {
        vTaskDelay(pdMS_TO_TICKS(BOX_TOUCH_HOTPLUG_POLL_MS));
        if (touch_tt21100_try_attach() == ESP_OK) {
            ESP_LOGI(TAG, "TT21100 hot-attached to LVGL successfully.");
            break;
        }
    }
    vTaskDelete(NULL);
}

/* --------------------------------------------------------------------------
 * Public API
 * -------------------------------------------------------------------------- */

lv_display_t *s3box_display_init_with_i2c(i2c_master_bus_handle_t shared_i2c_bus)
{
    if (s_lvgl_disp != NULL) {
        return s_lvgl_disp;
    }

    ESP_LOGI(TAG, "Initializing original ESP32-S3-BOX display subsystem...");

    ESP_ERROR_CHECK(backlight_pwm_init());

    /* 1. Initialize SPI2 bus & ILI9342C LCD panel */
    const spi_bus_config_t buscfg = {
        .sclk_io_num     = BOX_LCD_PIN_SCLK,
        .mosi_io_num     = BOX_LCD_PIN_MOSI,
        .miso_io_num     = -1,
        .quadwp_io_num   = -1,
        .quadhd_io_num   = -1,
        .max_transfer_sz = S3BOX_LCD_H_RES * BOX_LCD_DRAW_BUF_LINES * sizeof(uint16_t),
    };
    ESP_ERROR_CHECK(spi_bus_initialize(BOX_LCD_SPI_HOST, &buscfg, SPI_DMA_CH_AUTO));

    esp_lcd_panel_io_handle_t io_handle = NULL;
    const esp_lcd_panel_io_spi_config_t io_config = {
        .dc_gpio_num       = BOX_LCD_PIN_DC,
        .cs_gpio_num       = BOX_LCD_PIN_CS,
        .pclk_hz           = BOX_LCD_PCLK_HZ,
        .lcd_cmd_bits      = 8,
        .lcd_param_bits    = 8,
        .spi_mode          = 0,
        .trans_queue_depth = 10,
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi(
        (esp_lcd_spi_bus_handle_t)BOX_LCD_SPI_HOST, &io_config, &io_handle));

    const ili9341_vendor_config_t vendor_config = {
        .init_cmds      = s_ili9342c_init_cmds,
        .init_cmds_size = sizeof(s_ili9342c_init_cmds) / sizeof(s_ili9342c_init_cmds[0]),
    };
    const esp_lcd_panel_dev_config_t panel_config = {
        .reset_gpio_num = BOX_LCD_PIN_RST,
        .rgb_ele_order  = LCD_RGB_ELEMENT_ORDER_BGR,
        .bits_per_pixel = 16,
        .vendor_config  = (void *)&vendor_config,
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_ili9341(io_handle, &panel_config, &s_panel_handle));

    /*
     * Pulse GPIO 48 (resets both ILI9342C and TT21100) and wait 150 ms + 140 ms
     * (inside s_ili9342c_init_cmds) = 290 ms total so TT21100 finishes internal
     * PSoC4 firmware boot & capacitive calibration before its first I2C access.
     */
    ESP_ERROR_CHECK(esp_lcd_panel_reset(s_panel_handle));
    vTaskDelay(pdMS_TO_TICKS(150));
    ESP_ERROR_CHECK(esp_lcd_panel_init(s_panel_handle));
    ESP_ERROR_CHECK(esp_lcd_panel_invert_color(s_panel_handle, false));
    ESP_ERROR_CHECK(esp_lcd_panel_disp_on_off(s_panel_handle, true));

    /* 2. Start esp_lvgl_port and register the display */
    lvgl_port_cfg_t lvgl_cfg = ESP_LVGL_PORT_INIT_CONFIG();
    lvgl_cfg.task_stack = BOX_LVGL_TASK_STACK;
    ESP_ERROR_CHECK(lvgl_port_init(&lvgl_cfg));

    const lvgl_port_display_cfg_t disp_cfg = {
        .io_handle     = io_handle,
        .panel_handle  = s_panel_handle,
        .buffer_size   = S3BOX_LCD_H_RES * BOX_LCD_DRAW_BUF_LINES,
        .double_buffer = true,
        .hres          = S3BOX_LCD_H_RES,
        .vres          = S3BOX_LCD_V_RES,
        .monochrome    = false,
        .color_format  = LV_COLOR_FORMAT_RGB565,
        .rotation = {
            .swap_xy  = false,
            .mirror_x = true,
            .mirror_y = true,
        },
        .flags = {
            .buff_dma   = true,
            .swap_bytes = true,
        },
    };
    s_lvgl_disp = lvgl_port_add_disp(&disp_cfg);
    assert(s_lvgl_disp != NULL);

    /* 3. Adopt shared I2C0 bus or create a new I2C0 master bus */
    if (shared_i2c_bus != NULL) {
        s_i2c_bus = shared_i2c_bus;
    } else if (s_i2c_bus == NULL) {
        i2c0_bus_unstick_if_needed();
        const i2c_master_bus_config_t i2c_bus_cfg = {
            .i2c_port          = BOX_I2C_PORT,
            .sda_io_num        = BOX_I2C_PIN_SDA,
            .scl_io_num        = BOX_I2C_PIN_SCL,
            .clk_source        = I2C_CLK_SRC_DEFAULT,
            .glitch_ignore_cnt = 7,
            .flags = {
                .enable_internal_pullup = true,
            },
        };
        ESP_ERROR_CHECK(i2c_new_master_bus(&i2c_bus_cfg, &s_i2c_bus));
    }

    /* 4. Attach TT21100 now, or arm background hot-attach worker if not yet ready */
    if (touch_tt21100_try_attach() != ESP_OK) {
        ESP_LOGW(TAG, "TT21100 (0x24) not ready at boot; armed background hot-attach task.");
        xTaskCreate(tt21100_hot_attach_task, "tt21100_attach", 4096, NULL, 4, NULL);
    }

    return s_lvgl_disp;
}

lv_display_t *s3box_display_init(void)
{
    return s3box_display_init_with_i2c(NULL);
}

esp_err_t s3box_display_set_brightness(uint8_t brightness_percent)
{
    ESP_RETURN_ON_FALSE(s_bl_ready, ESP_ERR_INVALID_STATE, TAG, "Backlight PWM not initialized");

    if (brightness_percent > 100) {
        brightness_percent = 100;
    }

    const uint32_t duty = (BOX_BL_MAX_DUTY * (uint32_t)brightness_percent) / 100U;
    ESP_RETURN_ON_ERROR(ledc_set_duty(BOX_BL_LEDC_MODE, BOX_BL_LEDC_CHANNEL, duty),
                        TAG, "ledc_set_duty failed");
    ESP_RETURN_ON_ERROR(ledc_update_duty(BOX_BL_LEDC_MODE, BOX_BL_LEDC_CHANNEL),
                        TAG, "ledc_update_duty failed");
    return ESP_OK;
}

esp_err_t s3box_display_set_backlight(bool on)
{
    return s3box_display_set_brightness(on ? 100 : 0);
}

esp_err_t s3box_display_set_upside_down(bool upside_down)
{
    ESP_RETURN_ON_FALSE(s_panel_handle != NULL && s_lvgl_disp != NULL,
                        ESP_ERR_INVALID_STATE, TAG, "Display not initialized");

    if (upside_down == s_upside_down) {
        return ESP_OK;
    }

    if (lvgl_port_lock(0)) {
        s_upside_down = upside_down;

        /*
         * Normal (0 deg)  : LCD mirror_x = true,  mirror_y = true  (MADCTL = 0xC8)
         *                   TP  mirror_x = true,  mirror_y = false
         * Upside-down 180 : LCD mirror_x = false, mirror_y = false (MADCTL = 0x08)
         *                   TP  mirror_x = false, mirror_y = true
         */
        esp_err_t err = esp_lcd_panel_mirror(s_panel_handle, !upside_down, !upside_down);
        if (err != ESP_OK) {
            lvgl_port_unlock();
            return err;
        }

        if (s_tp_handle != NULL) {
            esp_lcd_touch_set_mirror_x(s_tp_handle, !upside_down);
            esp_lcd_touch_set_mirror_y(s_tp_handle, upside_down);
        }

        /* Invalidate active screen so LVGL flushes a full frame in the new scan order */
        lv_obj_t *scr = lv_display_get_screen_active(s_lvgl_disp);
        if (scr != NULL) {
            lv_obj_invalidate(scr);
        }

        lvgl_port_unlock();
    }

    ESP_LOGI(TAG, "Display & touch orientation switched to %s",
             upside_down ? "180 deg (upside-down)" : "0 deg (normal)");
    return ESP_OK;
}

bool s3box_display_is_upside_down(void)
{
    return s_upside_down;
}

void s3box_display_register_home_button_cb(s3box_home_btn_cb_t cb, void *user_ctx)
{
    s_home_btn_user_ctx = user_ctx;
    s_home_btn_cb       = cb;
}

bool s3box_display_is_home_button_pressed(void)
{
    return s_home_btn_pressed;
}

lv_indev_t *s3box_display_get_touch_indev(void)
{
    return s_touch_indev;
}

i2c_master_bus_handle_t s3box_display_get_i2c_bus(void)
{
    return s_i2c_bus;
}
