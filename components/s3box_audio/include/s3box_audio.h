/*
 * SPDX-License-Identifier: Apache-2.0
 * Copyright (c) 2026 TinyAlg
 */

/**
 * @file s3box_audio.h
 * @brief Full-duplex Audio driver for the original Espressif ESP32-S3-BOX:
 *        - Speaker Output : ES8311 DAC + NS4150 Power Amplifier (`GPIO 46`)
 *        - Dual Microphone: ES7210 ADC (`MIC1` + `MIC2` on `GPIO 16`)
 *        - Hardware Mute  : Automatic detection & ES7210 power-restore recovery (`GPIO 1`)
 *
 * Built on ESP-IDF v5.3+ `driver/i2s_std.h`, `driver/i2c_master.h`, and
 * `espressif/esp_codec_dev` without any legacy I2C dependencies.
 */

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "driver/i2c_master.h"
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Shared full-duplex I2S0 sample rate (Hz) for both ES8311 speaker and ES7210 mics. */
#define S3BOX_AUDIO_SAMPLE_RATE_HZ  24000

/** Default ES7210 analog microphone PGA gain in dB (clear indoor speech sensitivity). */
#define S3BOX_AUDIO_DEFAULT_MIC_GAIN_DB  36.0f

/**
 * @brief Initialize full-duplex I2S0 (`TX=GPIO15`, `RX=GPIO16`), ES8311 speaker DAC,
 *        NS4150 PA (`GPIO 46`), and ES7210 dual-microphone ADC.
 *
 * @note Safe to call even when the top Hardware Mute red LED is ON (`GPIO 1 == LOW`):
 *       because `MUTE_PWR` physically removes power from ES7210 while muted, this driver
 *       defers ES7210 I2C register programming until the user unmutes the board.
 *
* @note Recommended initialization order when used together with `s3box_display`:
 *       Call `s3box_audio_init(NULL)` FIRST so `I2S0 MCLK` stabilizes the shared `I2C0`
 *       bus across muted warm-resets, then pass `s3box_audio_get_i2c_bus()` to
 *       `s3box_display_init_with_i2c()`. (Passing `s3box_display_get_i2c_bus()` here
 *       is also supported if display was initialized first.)
 *
 * @param[in] shared_i2c_bus Existing `i2c_master_bus_handle_t` for I2C0, or NULL to create I2C0.
 * @return ESP_OK on success, or an ESP-IDF error code.
 */
esp_err_t s3box_audio_init(i2c_master_bus_handle_t shared_i2c_bus);

/**
 * @brief Set the ES8311 speaker output volume percentage (0..100).

 *
 * @param[in] volume_percent 0 (silent) to 100 (maximum). Recommended: 60..80.
 * @return ESP_OK on success.
 */
esp_err_t s3box_audio_set_volume(uint8_t volume_percent);

/**
 * @brief Mute or unmute the ES8311 speaker output in software.
 */
esp_err_t s3box_audio_set_mute(bool mute);

/**
 * @brief Set the ES7210 microphone input gain in dB (typical range: 0.0f .. 37.5f).
 *
 * Stored and automatically re-applied whenever ES7210 recovers from hardware mute.
 */
esp_err_t s3box_audio_set_mic_gain(float gain_db);

/**
 * @brief Check whether the top-edge hardware Microphone Mute latch (`GPIO 1`) is active.
 *
 * @note On the ESP32-S3-BOX hardware schematic, the top physical "Mute" button + red LED
 *       is a **microphone privacy switch**: its D-flip-flop physically cuts power and I2S
 *       data to the `ES7210` microphone ADC, while leaving the `ES8311` speaker DAC active.
 *       `GPIO 1` reads `LOW` when the red LED is ON (mic muted) and `HIGH` when OFF.
 *
 * @return `true` when top red LED is ON (`GPIO 1 == LOW`, ES7210 power & data cut),
 *         `false` when top red LED is OFF (`GPIO 1 == HIGH`, microphone powered).
 */
bool s3box_audio_is_hw_muted(void);

/**
 * @brief Optionally silence speaker playback as well whenever the top Mute LED is ON.
 *
 * Because the hardware Mute circuit only cuts the microphone ADC, speaker playback
 * remains audible by default even when the red Mute LED is lit. Enabling this option
 * makes `s3box_audio_write_pcm()` / `s3box_audio_play_tone()` automatically suppress
 * speaker playback whenever the top red Mute LED is ON (`GPIO 1 == LOW`).
 *
 * @param[in] enable `true` to silence speaker when red Mute LED is ON,
 *                   `false` (default) for standard mic-only hardware mute behavior.
 */
void s3box_audio_set_follow_hw_mute(bool enable);

/**
 * @brief Poll `GPIO 1` hardware mute state and automatically re-initialize ES7210
 *        registers if the board just transitioned from Muted (`LOW`) to Unmuted (`HIGH`).
 *
 * @param[out] out_reinitialized Optional pointer set to `true` when an ES7210 power-on
 *                               re-initialization was just performed on this call.
 * @return ESP_OK on success (including while muted), or an error code if I2C re-init fails.
 */
esp_err_t s3box_audio_check_mic_recovery(bool *out_reinitialized);

/**
 * @brief Return the total number of times ES7210 has been (re-)initialized after boot
 *        or hardware unmute transitions.
 */
uint32_t s3box_audio_get_mic_reinit_count(void);

/**
 * @brief Read 16-bit signed stereo PCM frames (`[MIC1_L, MIC2_R, ...]`) at
 *        `S3BOX_AUDIO_SAMPLE_RATE_HZ` from the ES7210 dual-microphone array.
 *
 * Automatically tracks `GPIO 1` hardware mute transitions:
 * - If previously open and now hardware-muted (`GPIO 1 == LOW`), reads the actual
 *   I2S0 RX DMA stream from `GPIO 16` (which hardware `MUTE_DATA` forces to `0`)
 *   without touching unpowered ES7210 I2C registers.
 * - If booted while muted (ES7210 never opened yet), outputs zeroed PCM frames at
 *   real-time cadence until unmuted.
 * - Upon unmuting (`GPIO 1 == HIGH`), automatically restores ES7210 registers,
 *   flushes power-on pop samples, and resumes live capture.
 *
 * @param[out] pcm_buf    Destination buffer for interleaved 16-bit stereo PCM samples.
 * @param[in]  size_bytes Number of bytes to read (multiple of 4 bytes).
 * @return ESP_OK on success.
 */
esp_err_t s3box_audio_read_mic(void *pcm_buf, size_t size_bytes);

/**
 * @brief Write raw 16-bit signed stereo PCM frames (`S3BOX_AUDIO_SAMPLE_RATE_HZ`)
 *        to the ES8311 speaker output.
 *
 * @param[in] pcm_data   Pointer to interleaved 16-bit `[L, R, L, R, ...]` PCM buffer.
 * @param[in] size_bytes Number of bytes to write.
 * @return ESP_OK on success.
 */
esp_err_t s3box_audio_write_pcm(const void *pcm_data, size_t size_bytes);

/**
 * @brief Play a clean sine-wave tone with soft fade-in/fade-out envelope (click-free).
 *
 * @param[in] freq_hz     Tone frequency in Hz (e.g., 440..2000). Pass 0 for silence.
 * @param[in] duration_ms Duration in milliseconds.
 * @return ESP_OK on success.
 */
esp_err_t s3box_audio_play_tone(uint32_t freq_hz, uint32_t duration_ms);

/**
 * @brief Retrieve the `i2c_master_bus_handle_t` used by `s3box_audio`.
 */
i2c_master_bus_handle_t s3box_audio_get_i2c_bus(void);

#ifdef __cplusplus
}
#endif
