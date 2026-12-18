# ESP32-S3-BOX Hardware Demo

This example demonstrates `s3box_audio`, `s3box_display`, and `s3box_imu` running together on the original **Espressif ESP32-S3-BOX** with ESP-IDF v5.3+ and LVGL 9.

## Features Demonstrated

- **Shared `I2C0` initialization:** Initializes `s3box_audio` first to start `I2S0 MCLK`, then shares the `I2C0` bus handle with `s3box_display` and `s3box_imu`.
- **Live dual-microphone monitor (`ES7210`):** Reads 20 ms stereo PCM chunks at 24 kHz and updates an LVGL VU bar along with `MIC1(L)` and `MIC2(R)` peak values at ~12.5 Hz.
- **3-second PSRAM recording and playback (`ES8311`):** Allocates a 3-second stereo buffer in Octal PSRAM, plays cue tones, records from both microphones, and plays the clip back through the onboard speaker.
- **Hardware Mute detection and recovery:** Tracks the top physical Mute button (`GPIO 1`). When unmuted, automatically restores `ES7210` registers and increments the `MIC #n` initialization counter on screen.
- **6-axis IMU readout and 180-degree auto-rotation (`ICM-42607-P`):** Displays 3-axis acceleration (`g`), angular rate (`deg/s`), and die temperature (`C`), and flips both the LCD scan direction and `TT21100` touch coordinates when held upside down.

## Hardware Requirements

- **Board:** Original **ESP32-S3-BOX** (16 MB QIO Flash, 8 MB Octal PSRAM)
- **USB cable:** USB-C data cable connected to the ESP32-S3-BOX USB port

## Build and Flash

Run the following commands from this directory (`examples/demo`):

```bash
idf.py set-target esp32s3
idf.py build
idf.py -p <SERIAL_PORT> flash monitor
```

Replace `<SERIAL_PORT>` with your device port (for example, `/dev/cu.usbmodem1101` on macOS or `/dev/ttyACM0` on Linux).

## On-Screen Controls and Indicators

| UI Element / Control | Description |
|---|---|
| **Status badge (top)** | Green (`MIC #<count> \| <IMU> \| <0/180> deg`) when the microphone is active; red (`MUTED \| <IMU> \| <0/180> deg`) when the top Hardware Mute LED is on. |
| **IMU readout** | Live X/Y/Z acceleration in `g`, X/Y/Z gyroscope angular rate in `deg/s`, and IMU die temperature in `C`. |
| **VU bar & `MIC1(L)` / `MIC2(R)`** | Real-time stereo microphone peak levels (0–32767 raw 16-bit amplitude). Drops to `0` while Hardware Mute is active. |
| **`Record 3s` button** | Plays an 880 Hz cue tone, records 3 seconds of stereo audio into PSRAM, plays a two-tone cue, and plays back the recording. |
| **Red-circle Home button** | Touching the capacitive red circle on the front bezel below the LCD triggers the same 3-second recording and playback action. |
| **`Calib 0 deg` button** | Captures the current in-plane gravity vector as the 0-degree upright reference and resets display orientation to `0 deg`. |
| **Top physical Mute button** | Cuts power and I2S data to `ES7210` when the red LED is on. Press again to restore power and trigger automatic `ES7210` reinitialization. |

## Calibrating Auto-Rotation

1. Hold the ESP32-S3-BOX upright in your normal viewing posture (tilted at least ~20 degrees from flat so in-plane gravity exceeds `0.35 g`).
2. Tap **`Calib 0 deg`**. A confirmation tone plays, and the serial monitor logs the measured unit vector:
   ```text
   I (...) app_main: Calibrated 0-deg upright vector: DEFAULT_UP_GX=..., DEFAULT_UP_GY=...
   ```
3. Turn the device upside down (180 degrees). After ~320 ms of sustained tilt, the display and touch coordinates flip to `180 deg`. Placing the device flat on a desk (`< 0.40 g` in-plane gravity) locks the current orientation to prevent unwanted flips.

To make your calibrated orientation permanent across reboots, copy the logged `DEFAULT_UP_GX` and `DEFAULT_UP_GY` values into `main/main.c`.
