/*
 * SPDX-License-Identifier: Apache-2.0
 * Copyright (c) 2026 TinyAlg
 */

/**
 * @file s3box_audio.c
 * @brief Full-duplex ES8311 Speaker + ES7210 Dual-Microphone implementation
 *        with Hardware Privacy-Mute power-cut recovery for the original ESP32-S3-BOX.
 *
 * ============================================================================
 * HARDWARE NOTES & VERIFIED FINDINGS (Original ESP32-S3-BOX Audio Subsystem)
 * ============================================================================
 * 1. Shared Full-Duplex I2S0 Bus (Master Role on ESP32-S3):
 *    Both ES8311 (Speaker DAC) and ES7210 (Dual-Mic ADC) share I2S0 clocks:
 *      - MCLK : `GPIO 2`  (256 * fs = 6.144 MHz at 24 kHz)
 *      - BCLK : `GPIO 17` (Bit clock)
 *      - LRCK : `GPIO 47` (Word select / WS; Note: BOX-3 swapped 45/47, original BOX = 47)
 *      - DOUT : `GPIO 15` (ESP32-S3 TX -> ES8311 DSDIN)
 *      - DIN  : `GPIO 16` (ES7210 SDOUT -> ESP32-S3 RX via `MUTE_DATA` isolation gate)
 *    Allocating `tx_chan` and `rx_chan` together in a single `i2s_new_channel()` call
 *    runs I2S0 in true full-duplex mode and pairs both handles inside `esp_codec_dev`.
 *
 * 2. ES7210 Dual-Microphone Wiring & Plain Stereo I2S Mode:
 *    - I2C Address: `AD1=0, AD0=0` -> 7-bit `0x40` (`ES7210_CODEC_DEFAULT_ADDR = 0x80`).
 *    - Microphones: Two analog MEMS mics wired to `MIC1` and `MIC2` inputs.
 *    - With `mic_selected = ES7210_SEL_MIC1 | ES7210_SEL_MIC2` and `channel = 2`,
 *      `esp_codec_dev` outputs standard 2-slot I2S stereo (`[Left = MIC1, Right = MIC2]`).
 *
 * 3. Top Physical "Mute" Button (`GPIO 1` / Red LED) & ES7210 Power-Cut Recovery:
 *    - Pressing the top Mute button toggles a hardware D-flip-flop:
 *        * Red LED ON  (`GPIO 1 == LOW`)  : `MUTE_PWR` switches OFF the power MOSFET
 *          supplying ES7210, and `MUTE_DATA` cuts `I2S_ADC_SDOUT` (`GPIO 16`).
 *        * Red LED OFF (`GPIO 1 == HIGH`) : Power returns to ES7210, but all internal
 *          registers wake up in unconfigured power-on-reset state!
 *    - Two critical software requirements result from this circuit:
 *        (a) NEVER access ES7210 over I2C while `GPIO 1 == LOW` (including if the user
 *            boots/resets the board with the red Mute LED ON), or I2C will NACK.
 *        (b) Whenever `GPIO 1` transitions `LOW -> HIGH`, wait ~60 ms for `AVDD`/`DVDD`
 *            rail stabilization, close & re-open `s_mic_dev` (re-enabling `s_i2s_rx_chan`
 *            in between so `esp_codec_dev`'s internal `i2s_channel_disable()` succeeds
 *            without logging an error), restore PGA gain, and discard ~80 ms of initial
 *            PCM samples to strip the analog `MICBIAS`/`VMID` charge-up pop.
 * ============================================================================
 */

#include "s3box_audio.h"

#include <math.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/i2s_std.h"
#include "esp_check.h"
#include "esp_codec_dev.h"
#include "esp_codec_dev_defaults.h"
#include "esp_log.h"

static const char *TAG = "s3box_audio";

/* Original ESP32-S3-BOX Audio & I2C Pinout */
#define BOX_AUDIO_I2S_PORT         I2S_NUM_0
#define BOX_AUDIO_PIN_MCLK         GPIO_NUM_2
#define BOX_AUDIO_PIN_BCLK         GPIO_NUM_17
#define BOX_AUDIO_PIN_LRCK         GPIO_NUM_47   /* Original BOX = GPIO 47 (GPIO 45 is LCD BL) */
#define BOX_AUDIO_PIN_DOUT         GPIO_NUM_15   /* To ES8311 Speaker DAC */
#define BOX_AUDIO_PIN_DIN          GPIO_NUM_16   /* From ES7210 Dual-Mic ADC */
#define BOX_AUDIO_PIN_PA           GPIO_NUM_46   /* Active-HIGH NS4150 Speaker PA */
#define BOX_AUDIO_PIN_MUTE_STAT    GPIO_NUM_1    /* LOW = Top red Mute LED ON (ES7210 unpowered) */

#define BOX_I2C_PORT               I2C_NUM_0
#define BOX_I2C_PIN_SDA            GPIO_NUM_8
#define BOX_I2C_PIN_SCL            GPIO_NUM_18

#define BOX_AUDIO_MCLK_MULT        256
#define BOX_AUDIO_DEFAULT_VOL      70            /* Safe, clear indoor volume (0..100) */
#define BOX_MIC_POWERUP_SETTLE_MS  60         /* Rail stabilization after MUTE_PWR turns ON */
#define BOX_MIC_POP_FLUSH_MS       80         /* Discard initial analog bias settle frames */
#define TONE_CHUNK_FRAMES          256           /* 256 stereo frames = 1024 bytes per write */

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static SemaphoreHandle_t          s_audio_mutex      = NULL;
static i2c_master_bus_handle_t    s_i2c_bus          = NULL;
static i2s_chan_handle_t          s_i2s_tx_chan      = NULL;
static i2s_chan_handle_t          s_i2s_rx_chan      = NULL;
static const audio_codec_data_if_t *s_i2s_data_if    = NULL;

static esp_codec_dev_handle_t     s_spk_dev          = NULL;
static esp_codec_dev_handle_t     s_mic_dev          = NULL;

static bool                       s_mic_is_open      = false;
static bool                       s_mic_needs_reinit = true;
static float                      s_mic_gain_db      = S3BOX_AUDIO_DEFAULT_MIC_GAIN_DB;
static volatile uint32_t          s_mic_reinit_count = 0;
static volatile bool              s_follow_hw_mute   = false;

/**
 * @brief Allocate and enable full-duplex I2S0 TX (ES8311) + RX (ES7210) channels.
 */
static esp_err_t init_i2s_full_duplex(void)
{
    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(BOX_AUDIO_I2S_PORT, I2S_ROLE_MASTER);
    /* Automatically zero DMA buffer on underflow so speaker stays silent when idle */
    chan_cfg.auto_clear = true;
    ESP_RETURN_ON_ERROR(i2s_new_channel(&chan_cfg, &s_i2s_tx_chan, &s_i2s_rx_chan),
                        TAG, "Failed to allocate full-duplex I2S0 TX/RX channels");

    i2s_std_config_t std_cfg = {
        .clk_cfg  = I2S_STD_CLK_DEFAULT_CONFIG(S3BOX_AUDIO_SAMPLE_RATE_HZ),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT,
                                                        I2S_SLOT_MODE_STEREO),
        .gpio_cfg = {
            .mclk = BOX_AUDIO_PIN_MCLK,
            .bclk = BOX_AUDIO_PIN_BCLK,
            .ws   = BOX_AUDIO_PIN_LRCK,
            .dout = BOX_AUDIO_PIN_DOUT,
            .din  = BOX_AUDIO_PIN_DIN,
            .invert_flags = {
                .mclk_inv = false,
                .bclk_inv = false,
                .ws_inv   = false,
            },
        },
    };
    std_cfg.clk_cfg.mclk_multiple = I2S_MCLK_MULTIPLE_256;

    ESP_RETURN_ON_ERROR(i2s_channel_init_std_mode(s_i2s_tx_chan, &std_cfg),
                        TAG, "Failed to init I2S0 TX std mode");
    ESP_RETURN_ON_ERROR(i2s_channel_init_std_mode(s_i2s_rx_chan, &std_cfg),
                        TAG, "Failed to init I2S0 RX std mode");

    ESP_RETURN_ON_ERROR(i2s_channel_enable(s_i2s_tx_chan), TAG, "Failed to enable I2S0 TX");
    ESP_RETURN_ON_ERROR(i2s_channel_enable(s_i2s_rx_chan), TAG, "Failed to enable I2S0 RX");
    return ESP_OK;
}

/**
 * @brief Create (if needed) and open/re-open the ES7210 ADC over I2C after confirming
 *        hardware power (`GPIO 1 == HIGH`) is present. Caller MUST hold `s_audio_mutex`.
 */
static esp_err_t es7210_open_or_reinit_locked(bool wait_for_power_rail)
{
    if (s3box_audio_is_hw_muted()) {
        s_mic_needs_reinit = true;
        return ESP_OK;
    }

    if (wait_for_power_rail) {
        /* Allow MUTE_PWR MOSFET and ES7210 AVDD/DVDD decoupling caps to stabilize */
        vTaskDelay(pdMS_TO_TICKS(BOX_MIC_POWERUP_SETTLE_MS));
        if (s3box_audio_is_hw_muted()) {
            s_mic_needs_reinit = true;
            return ESP_OK;
        }
    }

    /* Lazily construct ES7210 codec instance on first powered opportunity */
    if (s_mic_dev == NULL) {
        audio_codec_i2c_cfg_t mic_i2c_cfg = {
            .port       = BOX_I2C_PORT,
            .addr       = ES7210_CODEC_DEFAULT_ADDR, /* 0x80 (8-bit shifted 0x40) */
            .bus_handle = s_i2c_bus,
        };
        const audio_codec_ctrl_if_t *mic_ctrl_if = audio_codec_new_i2c_ctrl(&mic_i2c_cfg);
        ESP_RETURN_ON_FALSE(mic_ctrl_if != NULL, ESP_FAIL,
                            TAG, "Failed to create ES7210 I2C ctrl_if");

        es7210_codec_cfg_t es7210_cfg = {
            .ctrl_if      = mic_ctrl_if,
            .master_mode  = false,
            .mic_selected = ES7210_SEL_MIC1 | ES7210_SEL_MIC2,
            .mclk_div     = BOX_AUDIO_MCLK_MULT,
        };
        const audio_codec_if_t *mic_codec_if = es7210_codec_new(&es7210_cfg);
        ESP_RETURN_ON_FALSE(mic_codec_if != NULL, ESP_FAIL,
                            TAG, "es7210_codec_new failed");

        esp_codec_dev_cfg_t mic_dev_cfg = {
            .dev_type = ESP_CODEC_DEV_TYPE_IN,
            .codec_if = mic_codec_if,
            .data_if  = s_i2s_data_if,
        };
        s_mic_dev = esp_codec_dev_new(&mic_dev_cfg);
        ESP_RETURN_ON_FALSE(s_mic_dev != NULL, ESP_FAIL,
                            TAG, "esp_codec_dev_new (ES7210) failed");
    } else if (s_mic_is_open) {
        /*
         * Close `s_mic_dev` (which disables `s_i2s_rx_chan`), then re-enable
         * `s_i2s_rx_chan` before calling `esp_codec_dev_open()` below.
         * Why: `esp_codec_dev`'s I2S data layer unconditionally calls
         * `i2s_channel_disable(rx_handle)` inside `set_fmt()` before reconfiguring
         * slots, which would otherwise print `E (...) i2s_common: the channel has
         * not been enabled yet`.
         */
        esp_codec_dev_close(s_mic_dev);
        s_mic_is_open = false;
        ESP_RETURN_ON_ERROR(i2s_channel_enable(s_i2s_rx_chan),
                            TAG, "Failed to re-enable I2S0 RX before ES7210 reopen");
    }

    esp_codec_dev_sample_info_t fs = {
        .bits_per_sample = 16,
        .channel         = 2, /* Plain I2S stereo: Left = MIC1, Right = MIC2 */
        .channel_mask    = 0,
        .sample_rate     = S3BOX_AUDIO_SAMPLE_RATE_HZ,
        .mclk_multiple   = 0,
    };
    ESP_RETURN_ON_FALSE(esp_codec_dev_open(s_mic_dev, &fs) == ESP_CODEC_DEV_OK,
                        ESP_FAIL, TAG, "esp_codec_dev_open (ES7210) failed");
    ESP_RETURN_ON_FALSE(esp_codec_dev_set_in_gain(s_mic_dev, s_mic_gain_db) == ESP_CODEC_DEV_OK,
                        ESP_FAIL, TAG, "esp_codec_dev_set_in_gain (ES7210) failed");

    /* Flush initial analog MICBIAS / VMID settling frames to prevent unmute pop */
    int16_t discard_buf[240 * 2]; /* 10 ms stereo chunk at 24 kHz */
    const int flush_iters = BOX_MIC_POP_FLUSH_MS / 10;
    for (int i = 0; i < flush_iters; i++) {
        if (s3box_audio_is_hw_muted()) {
            break;
        }
        esp_codec_dev_read(s_mic_dev, discard_buf, sizeof(discard_buf));
    }

    s_mic_is_open      = true;
    s_mic_needs_reinit = false;
    s_mic_reinit_count++;

    ESP_LOGI(TAG, "ES7210 dual-mic ready (init #%lu, %d Hz, MIC1+MIC2 stereo, gain=%.1f dB)",
             (unsigned long)s_mic_reinit_count, S3BOX_AUDIO_SAMPLE_RATE_HZ, s_mic_gain_db);
    return ESP_OK;
}

esp_err_t s3box_audio_init(i2c_master_bus_handle_t shared_i2c_bus)
{
    if (s_spk_dev != NULL) {
        return ESP_OK;
    }

    s_audio_mutex = xSemaphoreCreateMutex();
    ESP_RETURN_ON_FALSE(s_audio_mutex != NULL, ESP_ERR_NO_MEM, TAG, "Mutex alloc failed");

    ESP_LOGI(TAG, "Initializing full-duplex I2S0, ES8311 speaker, and ES7210 dual-mic...");

    /* Configure GPIO 1 to monitor the top hardware Mic-Mute flip-flop status */
    const gpio_config_t mute_in_cfg = {
        .pin_bit_mask = 1ULL << BOX_AUDIO_PIN_MUTE_STAT,
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    ESP_RETURN_ON_ERROR(gpio_config(&mute_in_cfg), TAG, "Mute status GPIO init failed");

    /* 1. Use shared I2C0 bus from s3box_display, or create standalone I2C0 */
    if (shared_i2c_bus != NULL) {
        s_i2c_bus = shared_i2c_bus;
    } else {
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

    /* 2. Start full-duplex I2S0 (TX + RX paired on shared MCLK/BCLK/LRCK) */
    ESP_RETURN_ON_ERROR(init_i2s_full_duplex(), TAG, "Full-duplex I2S0 init failed");

    /*
     * 3. Bind I2S data interface and new-driver I2C control interface.
     * Note: `esp_codec_dev` constructors take non-const config pointers, so these
     * config structs are intentionally declared without `const`.
     */
    audio_codec_i2s_cfg_t i2s_cfg = {
        .port      = BOX_AUDIO_I2S_PORT,
        .rx_handle = s_i2s_rx_chan,
        .tx_handle = s_i2s_tx_chan,
    };
    s_i2s_data_if = audio_codec_new_i2s_data(&i2s_cfg);
    ESP_RETURN_ON_FALSE(s_i2s_data_if != NULL, ESP_FAIL, TAG, "audio_codec_new_i2s_data failed");

    /* 4. Initialize ES8311 Speaker DAC + NS4150 PA (always powered regardless of Mute LED) */
    audio_codec_i2c_cfg_t spk_i2c_cfg = {
        .port       = BOX_I2C_PORT,
        .addr       = ES8311_CODEC_DEFAULT_ADDR, /* 0x30 (8-bit shifted 0x18) */
        .bus_handle = s_i2c_bus,
    };
    const audio_codec_ctrl_if_t *spk_ctrl_if = audio_codec_new_i2c_ctrl(&spk_i2c_cfg);
    ESP_RETURN_ON_FALSE(spk_ctrl_if != NULL, ESP_FAIL, TAG, "ES8311 I2C ctrl_if failed");

    const audio_codec_gpio_if_t *gpio_if = audio_codec_new_gpio();
    ESP_RETURN_ON_FALSE(gpio_if != NULL, ESP_FAIL, TAG, "audio_codec_new_gpio failed");

    /* Instantiate ES8311 DAC codec driver with PA control on GPIO 46 */
    es8311_codec_cfg_t es8311_cfg = {
        .ctrl_if     = spk_ctrl_if,
        .gpio_if     = gpio_if,
        .codec_mode  = ESP_CODEC_DEV_WORK_MODE_DAC,
        .pa_pin      = BOX_AUDIO_PIN_PA,
        .pa_reverted = false, /* HIGH enables NS4150 PA */
        .master_mode = false,
        .use_mclk    = true,
        .digital_mic = false,
        .invert_mclk = false,
        .invert_sclk = false,
        .hw_gain = {
            .pa_voltage        = 5.0f,
            .codec_dac_voltage = 3.3f,
        },
        .no_dac_ref  = false,
        .mclk_div    = BOX_AUDIO_MCLK_MULT,
    };
    const audio_codec_if_t *spk_codec_if = es8311_codec_new(&es8311_cfg);
    ESP_RETURN_ON_FALSE(spk_codec_if != NULL, ESP_FAIL, TAG, "es8311_codec_new failed");

    esp_codec_dev_cfg_t spk_dev_cfg = {
        .dev_type = ESP_CODEC_DEV_TYPE_OUT,
        .codec_if = spk_codec_if,
        .data_if  = s_i2s_data_if,
    };
    s_spk_dev = esp_codec_dev_new(&spk_dev_cfg);
    ESP_RETURN_ON_FALSE(s_spk_dev != NULL, ESP_FAIL, TAG, "esp_codec_dev_new (ES8311) failed");

    /* 5. Open output stream and allow 40 ms for NS4150 PA wake-up settle */
    esp_codec_dev_sample_info_t spk_fs = {
        .bits_per_sample = 16,
        .channel         = 2,
        .channel_mask    = 0,
        .sample_rate     = S3BOX_AUDIO_SAMPLE_RATE_HZ,
        .mclk_multiple   = 0,
    };
    ESP_RETURN_ON_FALSE(esp_codec_dev_open(s_spk_dev, &spk_fs) == ESP_CODEC_DEV_OK,
                        ESP_FAIL, TAG, "esp_codec_dev_open (ES8311) failed");
    ESP_RETURN_ON_ERROR(s3box_audio_set_volume(BOX_AUDIO_DEFAULT_VOL),
                        TAG, "Failed to set initial speaker volume");

    /* 6. Initialize ES7210 Dual-Mic if unmuted, or defer cleanly if booted muted */
    xSemaphoreTake(s_audio_mutex, portMAX_DELAY);
    if (s3box_audio_is_hw_muted()) {
        s_mic_needs_reinit = true;
        ESP_LOGW(TAG, "Booted with top Mic-Mute LED ON (GPIO1=LOW, ES7210 power cut). "
                      "ES7210 I2C setup deferred until unmuted.");
    } else {
        esp_err_t mic_err = es7210_open_or_reinit_locked(false);
        if (mic_err != ESP_OK) {
            xSemaphoreGive(s_audio_mutex);
            return mic_err;
        }
    }
    xSemaphoreGive(s_audio_mutex);

    vTaskDelay(pdMS_TO_TICKS(40));
    return ESP_OK;
}

esp_err_t s3box_audio_set_volume(uint8_t volume_percent)
{
    ESP_RETURN_ON_FALSE(s_spk_dev != NULL, ESP_ERR_INVALID_STATE, TAG, "Audio not initialized");
    if (volume_percent > 100) {
        volume_percent = 100;
    }
    int ret = esp_codec_dev_set_out_vol(s_spk_dev, (int)volume_percent);
    return (ret == ESP_CODEC_DEV_OK) ? ESP_OK : ESP_FAIL;
}

esp_err_t s3box_audio_set_mute(bool mute)
{
    ESP_RETURN_ON_FALSE(s_spk_dev != NULL, ESP_ERR_INVALID_STATE, TAG, "Audio not initialized");
    int ret = esp_codec_dev_set_out_mute(s_spk_dev, mute);
    return (ret == ESP_CODEC_DEV_OK) ? ESP_OK : ESP_FAIL;
}

esp_err_t s3box_audio_set_mic_gain(float gain_db)
{
    ESP_RETURN_ON_FALSE(s_audio_mutex != NULL, ESP_ERR_INVALID_STATE, TAG, "Audio not initialized");
    xSemaphoreTake(s_audio_mutex, portMAX_DELAY);
    s_mic_gain_db = gain_db;
    esp_err_t err = ESP_OK;
    if (s_mic_is_open && !s3box_audio_is_hw_muted()) {
        if (esp_codec_dev_set_in_gain(s_mic_dev, s_mic_gain_db) != ESP_CODEC_DEV_OK) {
            err = ESP_FAIL;
        }
    }
    xSemaphoreGive(s_audio_mutex);
    return err;
}

bool s3box_audio_is_hw_muted(void)
{
    return (gpio_get_level(BOX_AUDIO_PIN_MUTE_STAT) == 0);
}

void s3box_audio_set_follow_hw_mute(bool enable)
{
    s_follow_hw_mute = enable;
}

uint32_t s3box_audio_get_mic_reinit_count(void)
{
    return s_mic_reinit_count;
}

esp_err_t s3box_audio_check_mic_recovery(bool *out_reinitialized)
{
    if (out_reinitialized != NULL) {
        *out_reinitialized = false;
    }
    ESP_RETURN_ON_FALSE(s_audio_mutex != NULL, ESP_ERR_INVALID_STATE, TAG, "Audio not initialized");

    xSemaphoreTake(s_audio_mutex, portMAX_DELAY);
    esp_err_t err = ESP_OK;

    if (s3box_audio_is_hw_muted()) {
        if (!s_mic_needs_reinit) {
            ESP_LOGW(TAG, "Hardware Mic-Mute engaged (GPIO1=LOW): ES7210 power & GPIO16 cut.");
            s_mic_needs_reinit = true;
        }
    } else if (s_mic_needs_reinit) {
        ESP_LOGI(TAG, "Hardware Mic-Mute released (GPIO1=HIGH): restoring ES7210 registers...");
        err = es7210_open_or_reinit_locked(true);
        if (err == ESP_OK && !s_mic_needs_reinit && out_reinitialized != NULL) {
            *out_reinitialized = true;
        }
    }

    xSemaphoreGive(s_audio_mutex);
    return err;
}

esp_err_t s3box_audio_read_mic(void *pcm_buf, size_t size_bytes)
{
    ESP_RETURN_ON_FALSE(s_audio_mutex != NULL, ESP_ERR_INVALID_STATE, TAG, "Audio not initialized");
    if (pcm_buf == NULL || size_bytes == 0) {
        return ESP_OK;
    }

    /* Ensure mute transitions & ES7210 register recovery are handled before reading */
    ESP_RETURN_ON_ERROR(s3box_audio_check_mic_recovery(NULL), TAG, "Mic recovery failed");

    xSemaphoreTake(s_audio_mutex, portMAX_DELAY);
    esp_err_t err = ESP_OK;

    if (s_mic_is_open) {
        /*
         * Note: `esp_codec_dev_read()` performs I2S RX DMA reads ONLY (no I2C transfers).
         * Reading even when `GPIO 1 == LOW` directly captures the physical `GPIO 16` line,
         * which `MUTE_DATA` & `MUTE_PWR` force to zero—proving hardware isolation!
         */
        int ret = esp_codec_dev_read(s_mic_dev, pcm_buf, (int)size_bytes);
        err = (ret == ESP_CODEC_DEV_OK) ? ESP_OK : ESP_FAIL;
    } else {
        /* Booted while muted and never unmuted yet: output silence at real-time pace */
        memset(pcm_buf, 0, size_bytes);
        uint32_t frames = (uint32_t)(size_bytes / (2U * sizeof(int16_t)));
        uint32_t wait_ms = (frames * 1000U) / S3BOX_AUDIO_SAMPLE_RATE_HZ;
        xSemaphoreGive(s_audio_mutex);
        vTaskDelay(pdMS_TO_TICKS(wait_ms > 0 ? wait_ms : 1));
        return ESP_OK;
    }

    xSemaphoreGive(s_audio_mutex);
    return err;
}

esp_err_t s3box_audio_write_pcm(const void *pcm_data, size_t size_bytes)
{
    ESP_RETURN_ON_FALSE(s_spk_dev != NULL, ESP_ERR_INVALID_STATE, TAG, "Audio not initialized");
    if (pcm_data == NULL || size_bytes == 0) {
        return ESP_OK;
    }
    /* Suppress speaker output when linked to the top Mute button and red LED is ON */
    if (s_follow_hw_mute && s3box_audio_is_hw_muted()) {
        return ESP_OK;
    }
    int ret = esp_codec_dev_write(s_spk_dev, (void *)pcm_data, (int)size_bytes);
    return (ret == ESP_CODEC_DEV_OK) ? ESP_OK : ESP_FAIL;
}

esp_err_t s3box_audio_play_tone(uint32_t freq_hz, uint32_t duration_ms)
{
    ESP_RETURN_ON_FALSE(s_spk_dev != NULL, ESP_ERR_INVALID_STATE, TAG, "Audio not initialized");
    if (duration_ms == 0) {
        return ESP_OK;
    }
    if (s_follow_hw_mute && s3box_audio_is_hw_muted()) {
        return ESP_OK;
    }

    const uint32_t total_frames = (S3BOX_AUDIO_SAMPLE_RATE_HZ * duration_ms) / 1000U;
    /* 5 ms linear attack/release ramp prevents audible speaker clicks */
    uint32_t ramp_frames = (S3BOX_AUDIO_SAMPLE_RATE_HZ * 5U) / 1000U;
    if (ramp_frames * 2U > total_frames) {
        ramp_frames = total_frames / 2U;
    }

    int16_t chunk[TONE_CHUNK_FRAMES * 2]; /* Interleaved Stereo [L, R] */
    const float phase_inc = (2.0f * (float)M_PI * (float)freq_hz) / (float)S3BOX_AUDIO_SAMPLE_RATE_HZ;
    const float max_amp   = 12000.0f;     /* ~37% full-scale headroom for clean sine output */

    uint32_t generated = 0;
    while (generated < total_frames) {
        uint32_t batch = total_frames - generated;
        if (batch > TONE_CHUNK_FRAMES) {
            batch = TONE_CHUNK_FRAMES;
        }

        for (uint32_t i = 0; i < batch; i++) {
            uint32_t idx = generated + i;
            float sample_f = 0.0f;

            if (freq_hz > 0) {
                float env = 1.0f;
                if (ramp_frames > 0) {
                    if (idx < ramp_frames) {
                        env = (float)idx / (float)ramp_frames;
                    } else if (idx > total_frames - ramp_frames) {
                        env = (float)(total_frames - idx) / (float)ramp_frames;
                    }
                }
                sample_f = sinf(phase_inc * (float)idx) * max_amp * env;
            }

            int16_t s = (int16_t)sample_f;
            chunk[i * 2]     = s; /* Left */
            chunk[i * 2 + 1] = s; /* Right */
        }

        ESP_RETURN_ON_ERROR(s3box_audio_write_pcm(chunk, batch * 2U * sizeof(int16_t)),
                            TAG, "PCM write failed during tone playback");
        generated += batch;
    }

    return ESP_OK;
}

i2c_master_bus_handle_t s3box_audio_get_i2c_bus(void)
{
    return s_i2c_bus;
}
