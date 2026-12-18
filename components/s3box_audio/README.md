# s3box_audio

Full-duplex speaker (`ES8311` + `NS4150` PA) and dual-microphone (`ES7210`) audio driver for the original **Espressif ESP32-S3-BOX** on ESP-IDF v5.3+.

> **Target hardware:** Original **ESP32-S3-BOX** (`I2S0 LRCK` on `GPIO 47`, PA enable on `GPIO 46`, Hardware Mute status on `GPIO 1`). Not compatible with `ESP32-S3-BOX-Lite` or `ESP32-S3-BOX-3` without pin changes.

## Features

- **Full-duplex `I2S0`:** Shared 24 kHz, 16-bit stereo stream (`MCLK=GPIO 2`, `BCLK=GPIO 17`, `LRCK=GPIO 47`, `DOUT=GPIO 15`, `DIN=GPIO 16`).
- **Speaker output (`ES8311` + `NS4150`):** Volume control (`0–100%`), software mute, raw stereo PCM playback, and envelope-shaped sine tone generation.
- **Dual-microphone input (`ES7210`):** Standard stereo PCM capture (`Left = MIC1`, `Right = MIC2`) with configurable PGA gain (default `36.0 dB`).
- **Hardware Mute recovery:** Monitors the top Mute latch (`GPIO 1`). Because the hardware Mute switch cuts power to `ES7210`, this driver defers I2C setup when booted muted and restores `ES7210` registers when unmuted.
- **Shared `I2C0` support:** Uses `driver/i2c_master.h` (`SDA=GPIO 8`, `SCL=GPIO 18`) and shares the bus handle with `tinyalg/s3box_display` and `tinyalg/s3box_imu`.

## Installation

```bash
idf.py add-dependency "tinyalg/s3box_audio^0.1.0"
```

## Usage

```c
#include <stdint.h>
#include "esp_err.h"
#include "s3box_audio.h"

void app_main(void)
{
    ESP_ERROR_CHECK(s3box_audio_init(NULL));
    ESP_ERROR_CHECK(s3box_audio_set_volume(70));

    /* Play a 880 Hz tone for 100 ms */
    ESP_ERROR_CHECK(s3box_audio_play_tone(880, 100));

    /* Read 20 ms of 24 kHz stereo microphone samples (480 stereo frames) */
    int16_t pcm[480 * 2];
    ESP_ERROR_CHECK(s3box_audio_read_mic(pcm, sizeof(pcm)));
}
```

> **Note:** On the ESP32-S3-BOX, the top physical Mute button cuts power to the `ES7210` microphone ADC while leaving the `ES8311` speaker active. Call `s3box_audio_set_follow_hw_mute(true)` if you also want speaker output suppressed while the red Mute LED is on.

## Documentation and License

For full pinout tables and shared `I2C0` initialization order with `s3box_display`, see the [esp32-s3-box-revive repository](https://github.com/tinyalg/esp32-s3-box-revive).

Licensed under the Apache License, Version 2.0.
