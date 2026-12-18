# s3box_display

Display, capacitive touch, Home button, and PWM backlight driver for the original **Espressif ESP32-S3-BOX** on ESP-IDF v5.2+ and LVGL 9.

> **Target hardware:** Original **ESP32-S3-BOX** (`ILI9342C` LCD, `TT21100` touch, `GPIO 45` backlight, active-low `GPIO 48` reset). Not compatible with `ESP32-S3-BOX-Lite` or `ESP32-S3-BOX-3` without pin and reset-polarity changes.

## Features

- **LCD (`ILI9342C`):** 320×240 RGB565 SPI display (`SPI2`, 40 MHz, DMA double-buffered) via `esp_lvgl_port`.
- **PWM backlight:** 0–100% brightness control on `GPIO 45` using LEDC (`5 kHz`, 10-bit duty). Starts at 0% to prevent boot flashes.
- **Touch and Home button (`TT21100`):** Capacitive touch input and front red-circle Home button callback over `I2C0` (`SDA=GPIO 8`, `SCL=GPIO 18`) using `driver/i2c_master.h`.
- **Hardware 180° rotation:** Flips LCD scan direction (`MADCTL`) and touch axis mirroring in hardware via `s3box_display_set_upside_down()`.
- **Shared `I2C0` support:** Exposes or accepts an `i2c_master_bus_handle_t` to share `I2C0` with `tinyalg/s3box_audio` and `tinyalg/s3box_imu`.

## Installation

Add the component to your project with IDF Component Manager:

```bash
idf.py add-dependency "tinyalg/s3box_display^0.1.0"
```

To create a standalone project from the full hardware demo (display, audio, and IMU):

```bash
idf.py create-project-from-example "tinyalg/s3box_display^0.1.0:demo"
```

## Usage

Enable 16 MB QIO Flash and 8 MB Octal PSRAM in `sdkconfig.defaults`, then initialize the display and build your LVGL UI inside `lvgl_port_lock()` / `lvgl_port_unlock()`:

```c
#include "esp_err.h"
#include "esp_lvgl_port.h"
#include "lvgl.h"
#include "s3box_display.h"

void app_main(void)
{
    s3box_display_init();

    if (lvgl_port_lock(0)) {
        lv_obj_t *label = lv_label_create(lv_screen_active());
        lv_label_set_text(label, "ESP32-S3-BOX");
        lv_obj_center(label);
        lvgl_port_unlock();
    }

    ESP_ERROR_CHECK(s3box_display_set_brightness(80));
}
```

> **Note:** When using both `s3box_audio` and `s3box_display`, call `s3box_audio_init(NULL)` first and pass `s3box_audio_get_i2c_bus()` to `s3box_display_init_with_i2c()` so `I2S0 MCLK` stabilizes `I2C0` across warm resets performed while Hardware Mute is active.

## Documentation and License

For full pinout tables and hardware notes, see the [esp32-s3-box-revive repository](https://github.com/tinyalg/esp32-s3-box-revive).

Licensed under the Apache License, Version 2.0.
