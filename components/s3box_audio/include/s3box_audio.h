/*
 * SPDX-License-Identifier: Apache-2.0
 * Copyright (c) 2026 TinyAlg
 */

/**
 * @file s3box_audio.h
 * @brief Full-duplex audio driver for the original Espressif ESP32-S3-BOX:
 *        - Speaker output: ES8311 DAC and NS4150 power amplifier (`GPIO 46`)
 *        - Dual microphone: ES7210 ADC (`MIC1` + `MIC2` on `GPIO 16`)
 *        - Hardware Mute: Status detection and ES7210 power-restore recovery (`GPIO 1`)
 *
 * Uses ESP-IDF v5.3+ `driver/i2s_std.h`, `driver/i2c_master.h`, and
 * `espressif/esp_codec_dev`.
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

/** Shared full-duplex I2S0 sample rate (Hz) for ES8311 speaker and ES7210 microphones. */
#define S3BOX_AUDIO_SAMPLE_RATE_HZ  24000

/** Default ES7210 analog microphone PGA gain in dB. */
#define S3BOX_AUDIO_DEFAULT_MIC_GAIN_DB  36.0f

/**
 * @brief Initializes full-duplex `I2S0` (`TX=GPIO15`, `RX=GPIO16`), ES8311 speaker DAC,
 *        NS4150 PA (`GPIO 46`), and ES7210 dual-microphone ADC.
 *
 * @note If called while the top Hardware Mute LED is on (`GPIO 1 == LOW`), `MUTE_PWR`
 *       cuts power to ES7210, so this driver defers ES7210 I2C configuration until
 *       Hardware Mute is released.
 *
 * @note When used with `s3box_display`, call `s3box_audio_init(NULL)` first so `I2S0 MCLK`
 *       stabilizes `I2C0` across muted warm resets, then pass `s3box_audio_get_i2c_bus()`
 *       to `s3box_display_init_with_i2c()`. Passing `s3box_display_get_i2c_bus()` is also
 *       supported when the display is initialized first.
 *
 * @param[in] shared_i2c_bus Existing `i2c_master_bus_handle_t` for `I2C0`, or `NULL`
 *                           to create `I2C0` internally.
 * @return `ESP_OK` on success, or an ESP-IDF error code.
 */
esp_err_t s3box_audio_init(i2c_master_bus_handle_t shared_i2c_bus);

/**
 * @brief Sets the ES8311 speaker output volume percentage.
 *
 * @param[in] volume_percent Volume from 0 (silent) to 100 (maximum). Typical range: 60..80.
 * @return `ESP_OK` on success, or `ESP_FAIL` on codec error.
 */
esp_err_t s3box_audio_set_volume(uint8_t volume_percent);

/**
 * @brief Mutes or unmutes the ES8311 speaker output in software.
 *
 * @param[in] mute `true` to mute, `false` to unmute.
 * @return `ESP_OK` on success, or `ESP_FAIL` on codec error.
 */
esp_err_t s3box_audio_set_mute(bool mute);

/**
 * @brief Sets the ES7210 microphone input gain in dB (typical range: `0.0f` to `37.5f`).
 *
 * The gain value is cached and reapplied automatically after ES7210 recovers from
 * Hardware Mute.
 *
 * @param[in] gain_db Microphone PGA gain in dB.
 * @return `ESP_OK` on success, or an error code.
 */
esp_err_t s3box_audio_set_mic_gain(float gain_db);

/**
 * @brief Checks whether the top-edge Hardware Mute latch (`GPIO 1`) is active.
 *
 * @note On the ESP32-S3-BOX, the top Mute button toggles a D-flip-flop that cuts power
 *       and I2S data to the `ES7210` microphone ADC while leaving the `ES8311` speaker
 *       DAC active. `GPIO 1` reads `LOW` when the red LED is on (microphone muted) and
 *       `HIGH` when off.
 *
 * @return `true` when the red Mute LED is on (`GPIO 1 == LOW`), `false` otherwise.
 */
bool s3box_audio_is_hw_muted(void);

/**
 * @brief Configures whether speaker playback also mutes when the top Mute LED is on.
 *
 * Because the hardware Mute circuit affects only the microphone ADC, speaker output
 * remains enabled by default. When `enable` is `true`, `s3box_audio_write_pcm()` and
 * `s3box_audio_play_tone()` suppress speaker output while `GPIO 1` is `LOW`.
 *
 * @param[in] enable `true` to silence speaker output while Hardware Mute is active,
 *                   `false` (default) to keep speaker output independent.
 */
void s3box_audio_set_follow_hw_mute(bool enable);

/**
 * @brief Checks `GPIO 1` and reinitializes ES7210 registers after a transition from
 *        muted (`LOW`) to unmuted (`HIGH`).
 *
 * @param[out] out_reinitialized Optional pointer set to `true` if ES7210 was
 *                               reinitialized during this call.
 * @return `ESP_OK` on success (including while muted), or an error code if reinitialization fails.
 */
esp_err_t s3box_audio_check_mic_recovery(bool *out_reinitialized);

/**
 * @brief Gets the number of times ES7210 has been initialized since boot.
 *
 * @return Initialization count across boot and Hardware Mute recovery cycles.
 */
uint32_t s3box_audio_get_mic_reinit_count(void);

/**
 * @brief Reads 16-bit signed stereo PCM frames (`[MIC1_L, MIC2_R, ...]`) at
 *        `S3BOX_AUDIO_SAMPLE_RATE_HZ` from the ES7210 dual-microphone array.
 *
 * Handles `GPIO 1` Hardware Mute transitions automatically:
 * - If ES7210 was previously open and is now muted (`GPIO 1 == LOW`), reads the `I2S0`
 *   RX DMA stream from `GPIO 16` (held at `0` by `MUTE_DATA`) without accessing ES7210
 *   over I2C.
 * - If booted while muted (ES7210 not yet opened), outputs zeroed PCM frames at
 *   real-time cadence until unmuted.
 * - When unmuted (`GPIO 1 == HIGH`), restores ES7210 registers, discards initial
 *   settling samples, and resumes capture.
 *
 * @param[out] pcm_buf    Destination buffer for interleaved 16-bit stereo PCM samples.
 * @param[in]  size_bytes Number of bytes to read (multiple of 4 bytes).
 * @return `ESP_OK` on success, or an error code.
 */
esp_err_t s3box_audio_read_mic(void *pcm_buf, size_t size_bytes);

/**
 * @brief Writes 16-bit signed stereo PCM frames (`S3BOX_AUDIO_SAMPLE_RATE_HZ`)
 *        to the ES8311 speaker output.
 *
 * @param[in] pcm_data   Pointer to interleaved 16-bit `[L, R, L, R, ...]` PCM samples.
 * @param[in] size_bytes Number of bytes to write.
 * @return `ESP_OK` on success, or `ESP_FAIL` on codec error.
 */
esp_err_t s3box_audio_write_pcm(const void *pcm_data, size_t size_bytes);

/**
 * @brief Plays a sine-wave tone with a 5 ms linear fade-in/fade-out envelope.
 *
 * @param[in] freq_hz     Tone frequency in Hz (for example, 440..2000), or 0 for silence.
 * @param[in] duration_ms Duration in milliseconds.
 * @return `ESP_OK` on success, or an error code.
 */
esp_err_t s3box_audio_play_tone(uint32_t freq_hz, uint32_t duration_ms);

/**
 * @brief Gets the `i2c_master_bus_handle_t` used by `s3box_audio`.
 *
 * @return Initialized `i2c_master_bus_handle_t`, or `NULL` if uninitialized.
 */
i2c_master_bus_handle_t s3box_audio_get_i2c_bus(void);

#ifdef __cplusplus
}
#endif
