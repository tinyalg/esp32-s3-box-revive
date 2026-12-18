# esp32-s3-box-revive

[![Release](https://img.shields.io/github/v/release/tinyalg/esp32-s3-box-revive?label=release&style=plastic)](https://github.com/tinyalg/esp32-s3-box-revive/releases/latest)
[![Release Date](https://img.shields.io/github/release-date/tinyalg/esp32-s3-box-revive?style=plastic)](https://github.com/tinyalg/esp32-s3-box-revive/releases/latest)
[![License](https://img.shields.io/github/license/tinyalg/esp32-s3-box-revive?style=plastic)](https://github.com/tinyalg/esp32-s3-box-revive/blob/main/LICENSE)

Modular **ESP-IDF v5.x + LVGL 9** components for the **original Espressif ESP32-S3-BOX** — built as an alternative to the deprecated official `espressif/esp-box` BSP.

> **Target Hardware:** Original **ESP32-S3-BOX** (16 MB QIO Flash / 8 MB OPI PSRAM, `ILI9342C` LCD, `TT21100` touch, `ES8311` + `ES7210` audio, `ICM-42607-P` IMU).
> *Not directly compatible with `ESP32-S3-BOX-Lite` or `ESP32-S3-BOX-3` without pin/polarity adjustments (see [Hardware Notes](#hardware-notes)).*

## Why This Exists

The original `espressif/esp-box` BSP is officially deprecated and pulls in a monolithic dependency tree (legacy I2C driver, audio codecs, sensors, buttons) that conflicts with modern ESP-IDF v5.3+ (`driver/i2c_master.h`) and LVGL 9 (`esp_lvgl_port` v2) without local patches.

**`esp32-s3-box-revive`** splits the onboard peripherals into three independent, reusable ESP-IDF components so you can pull in **only what your project needs** directly via `idf_component.yml`:

| Component | Peripherals Covered | External Dependencies |
|---|---|---|
| **`s3box_display`** | `ILI9342C` 320×240 SPI LCD, LEDC PWM backlight (`0–100%`), `TT21100` capacitive touch, red-circle capacitive Home button, zero-overhead hardware 180° rotation | `espressif/esp_lcd_ili9341`, `espressif/esp_lcd_touch_tt21100`, `espressif/esp_lvgl_port`, `lvgl/lvgl` |
| **`s3box_audio`** | Full-duplex `I2S0` (24 kHz, 16-bit stereo), `ES8311` speaker DAC + `NS4150` PA, `ES7210` dual-mic ADC (`MIC1` + `MIC2`), automatic `ES7210` recovery after top hardware Mic-Mute power cut | `espressif/esp_codec_dev` |
| **`s3box_imu`** | Auto-detecting 6-axis IMU (`ICM-42607-P`, `ICM-42670-P`, `MPU-6050/6500`) accelerometer (`g`), gyroscope (`deg/s`), and die temperature (`°C`) | None (ESP-IDF `driver` only) |

*Tested on ESP-IDF **v5.5.6** (ESP32-S3 chip rev v0.1) with LVGL 9.2+ and `esp_lvgl_port` v2.*

---

## Repository Structure

```text
esp32-s3-box-revive/
├── LICENSE
├── README.md
├── components/
│   ├── s3box_display/
│   ├── s3box_audio/
│   └── s3box_imu/
└── examples/
    └── demo/               # Full test app (LCD, Touch, Home btn, Mic/Spk, Mute recovery, IMU 180° rotation)
```

---

## Quick Start: Using in Your Own Project

### 1. Add the Components You Need

From **ESP Component Registry** (recommended):

```bash
idf.py add-dependency "tinyalg/s3box_display^0.1.0"
# Optional: audio (ES8311 + ES7210) and 6-axis IMU (ICM-42607-P)
idf.py add-dependency "tinyalg/s3box_audio^0.1.0"
idf.py add-dependency "tinyalg/s3box_imu^0.1.0"
```

Or create a standalone project directly from the bundled full-hardware demo:

```bash
idf.py create-project-from-example "tinyalg/s3box_display^0.1.0:demo"
```

<details>
<summary>Alternative: Track the latest unreleased <code>main</code> branch via Git</summary>

Add the desired subset directly to your project's `main/idf_component.yml`:

```yaml
dependencies:
  idf: ">=5.3"
  s3box_display:
    git: "https://github.com/tinyalg/esp32-s3-box-revive.git"
    path: "components/s3box_display"
    version: "main"
  s3box_audio:
    git: "https://github.com/tinyalg/esp32-s3-box-revive.git"
    path: "components/s3box_audio"
    version: "main"
  s3box_imu:
    git: "https://github.com/tinyalg/esp32-s3-box-revive.git"
    path: "components/s3box_imu"
    version: "main"
```
</details>

### 2. Board Configuration (`sdkconfig.defaults`)

Ensure your project enables the original ESP32-S3-BOX's 16 MB QIO Flash and 8 MB Octal PSRAM:

```ini
CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ_240=y
CONFIG_ESPTOOLPY_FLASHSIZE_16MB=y
CONFIG_ESPTOOLPY_FLASHMODE_QIO=y
CONFIG_SPIRAM=y
CONFIG_SPIRAM_MODE_OCT=y
CONFIG_SPIRAM_SPEED_80M=y
CONFIG_FREERTOS_HZ=1000
```

### 3. Recommended Initialization Order (Shared `I2C0` Bus)

All three subsystems share **`I2C0`** (`SDA = GPIO 8`, `SCL = GPIO 18`) through ESP-IDF's modern thread-safe `i2c_master_bus_handle_t`.

When using **both `s3box_audio` and `s3box_display`**, initialize **`s3box_audio` first** so `I2S0 MCLK` stabilizes the shared `I2C0` bus across warm-resets performed while the top red Mute LED is ON:

```c
#include "esp_err.h"
#include "esp_lvgl_port.h"
#include "s3box_audio.h"
#include "s3box_display.h"
#include "s3box_imu.h"

void app_main(void)
{
    /* 1. Start audio first (creates I2C0 and starts I2S0 MCLK) */
    ESP_ERROR_CHECK(s3box_audio_init(NULL));
    i2c_master_bus_handle_t i2c0 = s3box_audio_get_i2c_bus();

    /* 2. Start LCD + TT21100 touch + Home button on the shared I2C0 bus */
    s3box_display_init_with_i2c(i2c0);

    /* 3. Start 6-axis IMU on the shared I2C0 bus */
    ESP_ERROR_CHECK(s3box_imu_init(i2c0));

    /* 4. Build your LVGL UI inside lvgl_port_lock / unlock */
    if (lvgl_port_lock(0)) {
        lv_obj_t *label = lv_label_create(lv_screen_active());
        lv_label_set_text(label, "Hello ESP32-S3-BOX!");
        lv_obj_center(label);
        lvgl_port_unlock();
    }

    /* 5. Turn on PWM backlight after the initial frame is ready (no white boot flash) */
    ESP_ERROR_CHECK(s3box_display_set_brightness(80));
}
```

*(If your project does not use `s3box_audio`, simply call `s3box_display_init()` and pass `s3box_display_get_i2c_bus()` to `s3box_imu_init()`.)*

---

## Building the Included Demo

`examples/demo` exercises every onboard peripheral simultaneously: live dual-mic VU meter, 3-second PSRAM recording & playback, hardware Mute power-cut & automatic `ES7210` recovery, live `ICM-42607-P` readout, and hardware 180° auto-rotation with one-tap `Calib 0 deg`.

```bash
cd examples/demo
idf.py set-target esp32s3
idf.py build
idf.py -p <SERIAL_PORT> flash monitor
```

---

## Original ESP32-S3-BOX Pinout Summary

| Subsystem | Signal | GPIO | Notes |
|---|---|---|---|
| **LCD (`ILI9342C`)** | SPI2 SCLK / MOSI | `7` / `6` | 40 MHz SPI, DMA double-buffered |
| | DC / CS | `4` / `5` | |
| | Shared Reset (`RST`) | `48` | **Active-LOW** on original BOX; shared with `TT21100` |
| **Backlight** | LEDC PWM (`BL`) | `45` | Active-HIGH, 5 kHz, 10-bit resolution (`LEDC_LOW_SPEED_MODE`) |
| **Shared `I2C0`** | SDA / SCL | `8` / `18` | 100 kHz (`ES8311`: `0x18`, `TT21100`: `0x24`, `ES7210`: `0x40`, `ICM-42607-P`: `0x68`) |
| **Touch (`TT21100`)** | INT | `3` | Intentionally unused (`GPIO_NUM_NC`); LVGL timer polling avoids level-INT latch |
| **Audio (`I2S0`)** | MCLK / BCLK / LRCK | `2` / `17` / `47` | Full-duplex 24 kHz, 16-bit stereo (`MCLK = 256 * fs`) |
| | DOUT (`ES8311` DAC) | `15` | ESP32-S3 TX → Speaker DAC |
| | DIN (`ES7210` ADC) | `16` | Dual-Mic ADC (`MIC1` + `MIC2`) → ESP32-S3 RX (gated by `MUTE_DATA`) |
| | PA Enable (`NS4150`) | `46` | Active-HIGH Class-D speaker amplifier enable |
| **Privacy Switch** | Top Mute Status | `1` | `LOW` = top red LED ON (`ES7210` power & `GPIO 16` physically cut) |

---

## Hardware Notes

Key hardware behaviors on the original ESP32-S3-BOX:

1. **Reset Pin (`GPIO 48`) Polarity — Original BOX vs. BOX-3:**
   `ESP32-S3-BOX-3` adds an external inverter MOSFET on `GPIO 48` (Active-HIGH reset). On the **original ESP32-S3-BOX**, `GPIO 48` uses a **standard Active-LOW reset** (runs when `HIGH`). Setting `reset_active_high = 1` holds the LCD in reset and results in a white screen.
2. **Custom `ILI9342C` Init Sequence & Color Inversion:**
   The original panel is a 320×240 landscape `ILI9342C`. Default `st7789` or portrait `esp_lcd_ili9341` initialization sequences leave the charge pump disabled. Passing the `ILI9342C` vendor table (`0xC8: FF 93 42` unlock, power/VCOM, 240 gate lines) via `ili9341_vendor_config_t` with `esp_lcd_panel_invert_color(panel, false)` configures the panel properly.
3. **Shared Reset (`GPIO 48`) Between LCD and `TT21100`:**
   `esp_lcd_panel_reset()` resets both chips simultaneously. `TT21100` is configured with `rst_gpio_num = GPIO_NUM_NC` so touch initialization does not reset the LCD.
4. **Original BOX `GPIO 45` vs. `GPIO 47`:**
   Unlike `BOX-3` (which swaps these two pins), the original `ESP32-S3-BOX` routes **LCD Backlight to `GPIO 45`** and **I2S `LRCK` to `GPIO 47`**.
5. **Red Circle Capacitive Home Button:**
   The red circle below the screen connects to `TT21100` capacitive Button Channel 0 (`report_id = 0x03`). `s3box_display` reads the cached button state inside an LVGL timer (`esp_lcd_touch_get_button_state`) to avoid issuing duplicate I2C reads alongside `esp_lvgl_port`.
6. **Top Physical "Mute" Button Cuts `ES7210` Mic Power Only:**
   The top Mute button + red LED is a **microphone privacy switch** (`GPIO 1 == LOW`) that cuts `ES7210` power (`MUTE_PWR`) and `GPIO 16` (`MUTE_DATA`) while leaving the `ES8311` speaker active (use `s3box_audio_set_follow_hw_mute(true)` to mute the speaker as well). Because `ES7210` loses register state while unpowered, `s3box_audio` defers I2C setup if booted muted and restores `ES7210` registers + discards 80 ms of settling samples when unmuted.
7. **`ICM-42607-P` Register Map:**
   `ICM-42607-P` (`WHO_AM_I = 0x60`) uses `PWR_MGMT0 = 0x1F` and `TEMP_DATA1 = 0x09`, which differ from `ICM-42688-P` (`0x4E` / `0x1D`). Its `INT1`/`INT2` pins are not connected to ESP32-S3 GPIOs on the BOX PCB.

---

## Background & References

This repository provides clean, modular ESP-IDF v5.x + LVGL 9 components created as a modern replacement for the deprecated official BSP (`espressif/esp-box`).

Hardware pin mappings and `ILI9342C` panel initialization parameters are based on the official ESP32-S3-BOX hardware schematics and reference materials published by Espressif Systems:
- [espressif/esp-box](https://github.com/espressif/esp-box) (Apache-2.0)
- [espressif/esp-bsp](https://github.com/espressif/esp-bsp) (Apache-2.0)

*Note: This is an independent community project and is not officially affiliated with or endorsed by Espressif Systems.*

## License

Licensed under the [Apache License, Version 2.0](LICENSE).