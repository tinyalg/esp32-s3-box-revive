# s3box_imu

6-axis IMU (accelerometer, gyroscope, and die temperature) driver for the original **Espressif ESP32-S3-BOX** on ESP-IDF v5.2+.

## Features

- **Automatic chip detection:** Probes `I2C0` (`0x68` and `0x69`) and checks `WHO_AM_I` (`0x75`) to configure `ICM-42607-P` (standard on the original ESP32-S3-BOX), `ICM-42670-P`, or `MPU-6050` / `MPU-6500`.
- **Scaled physical units:** Reads all 14 sensor bytes in a single I2C burst (`±2 g` accelerometer, `±500 dps` gyroscope, `100 Hz` low-noise mode) and outputs acceleration in `g`, angular rate in `deg/s`, and die temperature in `°C`.
- **No external dependencies:** Uses ESP-IDF's built-in `driver/i2c_master.h` and shares `I2C0` (`SDA=GPIO 8`, `SCL=GPIO 18`) with `tinyalg/s3box_display` and `tinyalg/s3box_audio`.

## Installation

```bash
idf.py add-dependency "tinyalg/s3box_imu^0.1.0"
```

## Usage

Pass an existing `I2C0` bus handle (from `s3box_audio_get_i2c_bus()` or `s3box_display_get_i2c_bus()`), or pass `NULL` to initialize `I2C0` standalone:

```c
#include "esp_err.h"
#include "esp_log.h"
#include "s3box_imu.h"

void app_main(void)
{
    ESP_ERROR_CHECK(s3box_imu_init(NULL));

    s3box_imu_data_t data;
    if (s3box_imu_read(&data) == ESP_OK) {
        ESP_LOGI("imu", "%s: Acc=(%.2f, %.2f, %.2f) g, Gyr=(%.1f, %.1f, %.1f) dps, Temp=%.1f C",
                 s3box_imu_get_chip_name(),
                 data.accel_x_g, data.accel_y_g, data.accel_z_g,
                 data.gyro_x_dps, data.gyro_y_dps, data.gyro_z_dps,
                 data.temp_c);
    }
}
```

## Documentation and License

For full pinout tables and hardware notes, see the [esp32-s3-box-revive repository](https://github.com/tinyalg/esp32-s3-box-revive).

Licensed under the Apache License, Version 2.0.
