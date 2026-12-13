/*
 * SPDX-License-Identifier: Apache-2.0
 * Copyright (c) 2026 TinyAlg
 */

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_err.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_lvgl_port.h"
#include "lvgl.h"
#include "s3box_display.h"
#include "s3box_audio.h"
#include "s3box_imu.h"

static const char *TAG = "app_main";

#define REC_SECONDS              3
#define CHUNK_FRAMES             480  /* 20 ms stereo chunk at 24 kHz */
#define CHUNK_BYTES              (CHUNK_FRAMES * 2 * sizeof(int16_t))
#define REC_TOTAL_FRAMES         (S3BOX_AUDIO_SAMPLE_RATE_HZ * REC_SECONDS)
#define REC_TOTAL_BYTES          (REC_TOTAL_FRAMES * 2 * sizeof(int16_t))

/*
 * Default in-plane gravity unit vector when holding the ESP32-S3-BOX upright (0 deg).
 * Hold the box upright normally and tap "Calib 0°" once to lock onto your board's exact
 * ICM-42607-P mounting axis; the calibrated constants will be printed to serial log.
 */
#define DEFAULT_UP_GX            0.0f
#define DEFAULT_UP_GY            (-1.0f)

/* Auto-rotation thresholds & debounce */
#define ROT_MIN_PLANE_G          0.40f  /* Deadzone when lying flat on a desk (< ~24 deg) */
#define ROT_HYSTERESIS_PROJ_G    0.45f  /* Gravity projection threshold along upright axis */
#define ROT_DEBOUNCE_SAMPLES     4      /* 4 * 80 ms = ~320 ms sustained tilt before flip */


/* UI widgets updated by the audio worker task */
static lv_obj_t *s_mute_badge  = NULL;
static lv_obj_t *s_mute_label  = NULL;
static lv_obj_t *s_imu_label   = NULL;
static lv_obj_t *s_vu_bar      = NULL;
static lv_obj_t *s_vu_label    = NULL;
static lv_obj_t *s_rec_btn     = NULL;
static lv_obj_t *s_rec_label   = NULL;

static bool          s_imu_ok           = false;
static float         s_up_gx            = DEFAULT_UP_GX;
static float         s_up_gy            = DEFAULT_UP_GY;
static int           s_rot_debounce     = 0;
static volatile bool s_record_requested = false;
static volatile bool s_calib_requested  = false;

static void compute_stereo_peaks(const int16_t *stereo_pcm, size_t frames,
                                 int32_t *out_peak_l, int32_t *out_peak_r)
{
    int32_t max_l = 0;
    int32_t max_r = 0;
    for (size_t i = 0; i < frames; i++) {
        int32_t l = abs((int)stereo_pcm[i * 2]);
        int32_t r = abs((int)stereo_pcm[i * 2 + 1]);
        if (l > max_l) max_l = l;
        if (r > max_r) max_r = r;
    }
    *out_peak_l = max_l;
    *out_peak_r = max_r;
}

static void evaluate_auto_rotation(const s3box_imu_data_t *imu)
{
    const float ax = imu->accel_x_g;
    const float ay = imu->accel_y_g;
    const float plane_g = sqrtf((ax * ax) + (ay * ay));

    /* Keep current orientation steady when the box is lying flat on a table */
    if (plane_g < ROT_MIN_PLANE_G) {
        s_rot_debounce = 0;
        return;
    }

    /* Positive projection = upright (0 deg), negative projection = upside-down (180 deg) */
    const float proj = (ax * s_up_gx) + (ay * s_up_gy);
    const bool cur_inv = s3box_display_is_upside_down();
    bool want_inv = cur_inv;

    if (!cur_inv && proj < -ROT_HYSTERESIS_PROJ_G) {
        want_inv = true;
    } else if (cur_inv && proj > ROT_HYSTERESIS_PROJ_G) {
        want_inv = false;
    }

    if (want_inv != cur_inv) {
        if (++s_rot_debounce >= ROT_DEBOUNCE_SAMPLES) {
            s_rot_debounce = 0;
            s3box_display_set_upside_down(want_inv);
        }
    } else {
        s_rot_debounce = 0;
    }
}

static void handle_upright_calibration(void)
{
    s3box_imu_data_t imu = {0};
    if (!s_imu_ok || s3box_imu_read(&imu) != ESP_OK) {
        return;
    }

    const float plane_g = sqrtf((imu.accel_x_g * imu.accel_x_g) +
                                (imu.accel_y_g * imu.accel_y_g));
    if (plane_g < 0.35f) {
        ESP_LOGW(TAG, "Hold the box upright (>= 20 deg tilt) before tapping Calib 0 deg "
                      "(current in-plane g=%.2f)", plane_g);
        s3box_audio_play_tone(330, 80);
        return;
    }

    s_up_gx = imu.accel_x_g / plane_g;
    s_up_gy = imu.accel_y_g / plane_g;
    s_rot_debounce = 0;
    s3box_display_set_upside_down(false);
    s3box_audio_play_tone(1175, 50);

    ESP_LOGI(TAG, "Calibrated 0-deg upright vector: DEFAULT_UP_GX=%.3ff, DEFAULT_UP_GY=%.3ff",
             s_up_gx, s_up_gy);
}

static void refresh_live_ui(bool hw_muted, uint32_t init_cnt, int32_t peak_l, int32_t peak_r)
{
    int32_t max_peak = (peak_l > peak_r) ? peak_l : peak_r;
    int32_t pct = (max_peak * 100) / 16000;
    if (pct > 100) pct = 100;

    s3box_imu_data_t imu = {0};
    bool have_imu = (s_imu_ok && s3box_imu_read(&imu) == ESP_OK);
    if (have_imu) {
        evaluate_auto_rotation(&imu);
    }

    const int deg = s3box_display_is_upside_down() ? 180 : 0;

    if (lvgl_port_lock(20)) {
        if (hw_muted) {
            lv_obj_set_style_bg_color(s_mute_badge, lv_color_hex(0xDC2626), LV_PART_MAIN);
            lv_label_set_text_fmt(s_mute_label, "MUTED | %s | %d deg",
                                  s3box_imu_get_chip_name(), deg);
        } else {
            lv_obj_set_style_bg_color(s_mute_badge, lv_color_hex(0x15803D), LV_PART_MAIN);
            lv_label_set_text_fmt(s_mute_label, "MIC #%lu | %s | %d deg",
                                  (unsigned long)init_cnt,
                                  s3box_imu_get_chip_name(), deg);
        }

        if (have_imu) {
            char imu_buf[96];
            snprintf(imu_buf, sizeof(imu_buf),
                     "Acc(g): %+.2f  %+.2f  %+.2f\n"
                     "Gyr(d): %+4.0f  %+4.0f  %+4.0f | %.1fC",
                     imu.accel_x_g, imu.accel_y_g, imu.accel_z_g,
                     imu.gyro_x_dps, imu.gyro_y_dps, imu.gyro_z_dps,
                     imu.temp_c);
            lv_label_set_text(s_imu_label, imu_buf);
        }

        lv_bar_set_value(s_vu_bar, pct, LV_ANIM_OFF);
        lv_label_set_text_fmt(s_vu_label, "MIC1(L): %5ld   MIC2(R): %5ld",
                              (long)peak_l, (long)peak_r);
        lvgl_port_unlock();
    }
}

static void set_rec_button_state(const char *text, uint32_t bg_hex, bool enabled)
{
    if (lvgl_port_lock(50)) {
        lv_label_set_text(s_rec_label, text);
        lv_obj_set_style_bg_color(s_rec_btn, lv_color_hex(bg_hex), LV_PART_MAIN);
        if (enabled) {
            lv_obj_remove_state(s_rec_btn, LV_STATE_DISABLED);
        } else {
            lv_obj_add_state(s_rec_btn, LV_STATE_DISABLED);
        }
        lvgl_port_unlock();
    }
}

static void sensor_and_audio_task(void *arg)
{
    (void)arg;
    int16_t *chunk_buf = heap_caps_malloc(CHUNK_BYTES, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    int16_t *rec_buf   = heap_caps_malloc(REC_TOTAL_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    assert(chunk_buf != NULL && rec_buf != NULL);

    uint32_t ui_div = 0;

    while (1) {
        if (s_calib_requested) {
            s_calib_requested = false;
            handle_upright_calibration();
        }

        if (s_record_requested) {
            s_record_requested = false;

            set_rec_button_state("Rec 3.0s...", 0xD97706, false);
            s3box_audio_play_tone(880, 70);
            vTaskDelay(pdMS_TO_TICKS(50));

            size_t offset_bytes = 0;
            while (offset_bytes < REC_TOTAL_BYTES) {
                size_t to_read = REC_TOTAL_BYTES - offset_bytes;
                if (to_read > CHUNK_BYTES) to_read = CHUNK_BYTES;

                s3box_audio_read_mic((uint8_t *)rec_buf + offset_bytes, to_read);

                int32_t pl = 0, pr = 0;
                compute_stereo_peaks((const int16_t *)((uint8_t *)rec_buf + offset_bytes),
                                     to_read / (2 * sizeof(int16_t)), &pl, &pr);
                if ((++ui_div % 4) == 0) {
                    refresh_live_ui(s3box_audio_is_hw_muted(),
                                  s3box_audio_get_mic_reinit_count(), pl, pr);
                }
                offset_bytes += to_read;
            }

            /* Cue double-beep then play back recorded stereo clip */
            set_rec_button_state("Playing...", 0x7C3AED, false);
            s3box_audio_play_tone(1047, 50);
            s3box_audio_play_tone(0,    30);
            s3box_audio_play_tone(1319, 60);

            size_t played_bytes = 0;
            while (played_bytes < REC_TOTAL_BYTES) {
                size_t to_write = REC_TOTAL_BYTES - played_bytes;
                if (to_write > CHUNK_BYTES) to_write = CHUNK_BYTES;

                s3box_audio_write_pcm((const uint8_t *)rec_buf + played_bytes, to_write);
                played_bytes += to_write;
            }

            set_rec_button_state("Record 3s", 0x0284C7, true);
        }

        /* Continuous 20 ms live microphone monitoring */
        if (s3box_audio_read_mic(chunk_buf, CHUNK_BYTES) == ESP_OK) {
            int32_t pl = 0, pr = 0;
            compute_stereo_peaks(chunk_buf, CHUNK_FRAMES, &pl, &pr);

            /* Refresh IMU + Mic UI every ~80 ms (12.5 Hz) */
            if ((++ui_div % 4) == 0) {
                refresh_live_ui(s3box_audio_is_hw_muted(),
                              s3box_audio_get_mic_reinit_count(), pl, pr);
            }
        }
    }
}

static void rec_button_cb(lv_event_t *e)
{
    (void)e;
    s_record_requested = true;
}

static void calib_button_cb(lv_event_t *e)
{
    (void)e;
    s_calib_requested = true;
}

static void home_button_cb(bool pressed, void *user_ctx)
{
    (void)user_ctx;
    if (pressed) {
        s_record_requested = true;
    }
}

void app_main(void)
{
    /* 1. Initialize Audio first so I2S0 MCLK stabilizes shared I2C0 across muted resets */
    ESP_ERROR_CHECK(s3box_audio_init(NULL));
    i2c_master_bus_handle_t i2c0 = s3box_audio_get_i2c_bus();

    /* 2. Initialize Display + TT21100 Touch + Home Button on shared I2C0 */
    s3box_display_init_with_i2c(i2c0);

    /* 3. Auto-detect & initialize onboard 6-axis IMU (ICM-42607-P) on shared I2C0 */
    s_imu_ok = (s3box_imu_init(i2c0) == ESP_OK);

    if (lvgl_port_lock(0)) {
        lv_obj_t *scr = lv_screen_active();
        lv_obj_set_style_bg_color(scr, lv_color_hex(0x0F172A), LV_PART_MAIN);
        lv_obj_set_style_bg_opa(scr, LV_OPA_COVER, LV_PART_MAIN);

        /* Container card */
        lv_obj_t *card = lv_obj_create(scr);
        lv_obj_set_size(card, 308, 228);
        lv_obj_center(card);
        lv_obj_set_style_bg_color(card, lv_color_hex(0x1E293B), LV_PART_MAIN);
        lv_obj_set_style_bg_opa(card, LV_OPA_COVER, LV_PART_MAIN);
        lv_obj_set_style_border_color(card, lv_color_hex(0x38BDF8), LV_PART_MAIN);
        lv_obj_set_style_border_width(card, 2, LV_PART_MAIN);
        lv_obj_set_style_radius(card, 10, LV_PART_MAIN);
        lv_obj_set_style_pad_all(card, 6, LV_PART_MAIN);
        lv_obj_remove_flag(card, LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_set_flex_flow(card, LV_FLEX_FLOW_COLUMN);
        lv_obj_set_flex_align(card, LV_FLEX_ALIGN_SPACE_EVENLY,
                              LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);

        /* Status badge (Mic state + IMU model + current rotation angle) */
        s_mute_badge = lv_obj_create(card);
        lv_obj_set_size(s_mute_badge, 288, 28);
        lv_obj_set_style_bg_color(s_mute_badge, lv_color_hex(0x334155), LV_PART_MAIN);
        lv_obj_set_style_bg_opa(s_mute_badge, LV_OPA_COVER, LV_PART_MAIN);
        lv_obj_set_style_border_width(s_mute_badge, 0, LV_PART_MAIN);
        lv_obj_set_style_radius(s_mute_badge, 6, LV_PART_MAIN);
        lv_obj_set_style_pad_all(s_mute_badge, 0, LV_PART_MAIN);
        lv_obj_remove_flag(s_mute_badge, LV_OBJ_FLAG_SCROLLABLE);

        s_mute_label = lv_label_create(s_mute_badge);
        lv_label_set_text(s_mute_label, "Initializing Sensors...");
        lv_obj_set_style_text_color(s_mute_label, lv_color_hex(0xFFFFFF), LV_PART_MAIN);
        lv_obj_center(s_mute_label);

        /* Live 6-axis IMU readout */
        s_imu_label = lv_label_create(card);
        lv_label_set_text(s_imu_label, s_imu_ok ? "Reading IMU..." : "IMU not detected");
        lv_obj_set_style_text_color(s_imu_label, lv_color_hex(0xFDE047), LV_PART_MAIN);
        lv_obj_set_style_text_align(s_imu_label, LV_TEXT_ALIGN_CENTER, LV_PART_MAIN);

        /* Mic VU meter + L/R peaks */
        s_vu_bar = lv_bar_create(card);
        lv_obj_set_size(s_vu_bar, 276, 14);
        lv_bar_set_range(s_vu_bar, 0, 100);
        lv_bar_set_value(s_vu_bar, 0, LV_ANIM_OFF);
        lv_obj_set_style_bg_color(s_vu_bar, lv_color_hex(0x0F172A), LV_PART_MAIN);
        lv_obj_set_style_bg_color(s_vu_bar, lv_color_hex(0x22C55E), LV_PART_INDICATOR);

        s_vu_label = lv_label_create(card);
        lv_label_set_text(s_vu_label, "MIC1(L):     0   MIC2(R):     0");
        lv_obj_set_style_text_color(s_vu_label, lv_color_hex(0xBAE6FD), LV_PART_MAIN);

        /* Bottom row: [Record 3s] + [Calib 0 deg] */
        lv_obj_t *btn_row = lv_obj_create(card);
        lv_obj_set_size(btn_row, 286, 40);
        lv_obj_set_style_bg_opa(btn_row, LV_OPA_TRANSP, LV_PART_MAIN);
        lv_obj_set_style_border_width(btn_row, 0, LV_PART_MAIN);
        lv_obj_set_style_pad_all(btn_row, 0, LV_PART_MAIN);
        lv_obj_remove_flag(btn_row, LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_set_flex_flow(btn_row, LV_FLEX_FLOW_ROW);
        lv_obj_set_flex_align(btn_row, LV_FLEX_ALIGN_SPACE_BETWEEN,
                              LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);

        s_rec_btn = lv_button_create(btn_row);
        lv_obj_set_size(s_rec_btn, 174, 38);
        lv_obj_set_style_bg_color(s_rec_btn, lv_color_hex(0x0284C7), LV_PART_MAIN);
        lv_obj_add_event_cb(s_rec_btn, rec_button_cb, LV_EVENT_CLICKED, NULL);

        s_rec_label = lv_label_create(s_rec_btn);
        lv_label_set_text(s_rec_label, "Record 3s");
        lv_obj_center(s_rec_label);

        lv_obj_t *cal_btn = lv_button_create(btn_row);
        lv_obj_set_size(cal_btn, 102, 38);
        lv_obj_set_style_bg_color(cal_btn, lv_color_hex(0x475569), LV_PART_MAIN);
        lv_obj_add_event_cb(cal_btn, calib_button_cb, LV_EVENT_CLICKED, NULL);

        lv_obj_t *cal_label = lv_label_create(cal_btn);
        lv_label_set_text(cal_label, "Calib 0 deg");
        lv_obj_center(cal_label);

        s3box_display_register_home_button_cb(home_button_cb, NULL);

        lvgl_port_unlock();
    }

    /* Turn on backlight at 80% after the initial UI frame is ready */
    ESP_ERROR_CHECK(s3box_display_set_brightness(80));

    /* Boot chime (C5 -> 40ms rest -> E5) */
    s3box_audio_play_tone(523, 80);
    s3box_audio_play_tone(0,   40);
    s3box_audio_play_tone(659, 100);

    xTaskCreatePinnedToCore(sensor_and_audio_task, "sens_audio",
                            6144, NULL, 5, NULL, 1);

    ESP_LOGI(TAG, "All ESP32-S3-BOX subsystems running with auto-180 rotation.");
}
