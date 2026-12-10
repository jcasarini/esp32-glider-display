# ESP32 Glider Display

A six-screen instrument display for a Seeed Studio XIAO ESP32S3 Plus and a 240 × 240 round GC9A01 TFT. The firmware uses **LVGL 9.6.0** and LovyanGFX. The project is a hobby prototype for bench testing and model aircraft.
Based on https://abidcg.blogspot.com/2026/11/attitude-indicator-esp32.html

## Screens

| Screen | What it shows |
| --- | --- |
| Artificial horizon | Pitch and roll from the MPU6050, with startup zeroing and on-screen recalibration |
| Compass | Tilt-compensated magnetic heading from the QMC5883P and MPU6050, with calibration prompts in Latin American Spanish |
| Altimeter | BMP280 altitude relative to the current zero, with meters as the main readout and feet below |
| BARO VARIO | BMP280-only climb or sink rate in m/s |
| FUSED VARIO | IMU-assisted vertical speed. **Corregida** indicates fusion is active. **Baro** indicates barometric fallback. |
| SOUND VARIO | Vertical speed with a passive piezo output. Climb beeps start at **+0.2 m/s**. A continuous sink tone starts at **−2.5 m/s** and drops in pitch as sink increases. |

The fused and sound variometers estimate vertical speed. Total-energy compensation would require airspeed or a total-energy pressure source.

## Hardware and wiring

Use a XIAO ESP32S3 Plus, an MPU6050, a QMC5883P, a BMP280, a GC9A01 SPI display, and a momentary pushbutton. The passive piezo or buzzer driver is optional. The **D** labels in the table are the markings on the XIAO. Keep all grounds common. [Seeed XIAO pinout](https://wiki.seeedstudio.com/xiao_esp32s3_getting_started/)

| Device | Signal | XIAO pin | ESP32 GPIO |
| --- | --- | --- | --- |
| MPU6050, QMC5883P, BMP280 | I²C SDA | D4 | 5 |
| MPU6050, QMC5883P, BMP280 | I²C SCL | D5 | 6 |
| GC9A01 | SPI clock (SCLK or SCL) | D8 | 7 |
| GC9A01 | SPI data in (MOSI or SDA) | D10 | 9 |
| GC9A01 | DC | D3 | 4 |
| GC9A01 | CS | D6 | 43 |
| GC9A01 | RST or RES | D7 | 44 |
| Momentary pushbutton | Switch to GND | D9 | 8 |
| Passive piezo or buzzer driver | PWM signal | D0 | 1 |
| Sensors and display | VCC for 3.3 V-compatible modules | 3V3 | — |
| All peripherals | GND or return | GND | — |

The sensors share a **100 kHz** I²C bus. This wiring requires one **4.7 kΩ** pull-up resistor from SDA to **3V3** and one **4.7 kΩ** pull-up resistor from SCL to **3V3**. Use one pair for the shared bus and account for any pull-ups already fitted on the sensor breakouts. The screen button uses the XIAO’s internal pull-up. D9 is the button input in this firmware, so keep any display backlight connection off D9. Use a suitable driver if the buzzer needs more voltage or current than the GPIO can supply.

## Build and upload

1. Download the `main` branch or clone it into a folder named `fpv-dash`. Keep the sketch, driver, and generated UI files together.

   ```sh
   git clone --branch main https://github.com/jcasarini/esp32-glider-display.git fpv-dash
   ```

2. Install the **esp32 by Espressif Systems** Arduino board package. Select **XIAO_ESP32S3_PLUS** and enable **USB CDC On Boot**. The display uses the XIAO's UART pins for CS and RST, so use USB for Serial Monitor. [Seeed Arduino setup](https://wiki.seeedstudio.com/xiao_esp32s3_getting_started/)
3. Install **lvgl 9.6.0**, **LovyanGFX**, **Adafruit MPU6050**, and **Adafruit BMP280 Library** from Library Manager. Accept their dependency prompts. Install **Adafruit QMC5883P** from its upstream repository if Library Manager doesn’t list it. [Adafruit QMC5883P library](https://github.com/adafruit/Adafruit_QMC5883P)
4. Copy [`lv_conf.h`](lv_conf.h) into your Arduino sketchbook’s `libraries` directory, beside the `lvgl` folder. Use this branch’s configuration so the build has the correct RGB565 settings and the 32 px readout font.
5. Open [`fpv-dash.ino`](fpv-dash.ino), click **Verify**, then **Upload**. Serial Monitor runs at **115200 baud**.

## Controls and calibration

- **Cycle screens.** Briefly press and release the external button wired between **D9** and **GND**. A hold of about 1.2 seconds starts calibration on the horizon, compass, or altimeter screen.
- **Zero the horizon.** On the horizon screen, hold the button for about 1.2 seconds and release it when **Suelta el pulsador** appears. Keep the assembly still at the desired zero. After release, the firmware lets the unit settle, filters out small sensor fluctuations, and waits for a steady sample window. **Horizonte calibrado** confirms the new pitch and roll zero and disappears after two seconds.
- **Calibrate the compass.** On the compass screen, hold the button for about 1.2 seconds. Slowly turn the whole assembly around its vertical axis, tumble it forward and back, then roll it like a steering wheel. Keep the compass and IMU fixed relative to each other. The bar and percentage show elapsed time in the 30-second calibration. **Ajuste guardado** confirms the calibration passed and was saved to flash. Hold the button again to cancel. The firmware detects relative sensor alignment in 90° increments.
- **Zero the altimeter.** On the altimeter screen, hold the button for about 1.2 seconds at the desired reference elevation. Wait at that elevation while the firmware averages the pressure. **Altitud en cero** confirms the new **0 m / 0 ft** reference and disappears after two seconds.
- **Check sound.** The passive piezo on **D0** plays a short four-note chime once after startup. Enter **SOUND VARIO** to hear the climb and sink tones. Those tones stop when you leave the screen or pressure data goes stale.

Horizon and altimeter references are set again at power-on. A successful compass calibration is saved across restarts.

## XCSoar on Android

The experimental Bluetooth feed is on the `xcsoar-sync` branch. If you cloned `main`, run `git switch xcsoar-sync` before building. This feature uses the BLE library bundled with **Arduino-ESP32 3.3.12**. If the default app partition is too small, select **Tools → Partition Scheme → 16M Flash (3MB APP/9.9MB FATFS)**.

1. Upload the firmware and turn on Bluetooth on the phone. Grant XCSoar Nearby Devices permission if Android asks.
2. In **XCSoar 7.45 or later**, open its device settings, select a **BLE serial** port, and choose **Glider Vario**. Set the driver to **Generic**. Connect from XCSoar. [XCSoar BLE and LK8EX1 release notes](https://github.com/XCSoar/XCSoar/discussions/2566)
3. Check that XCSoar receives barometric altitude and climb or sink rate. Use the phone GPS for position and ground speed.

The XIAO sends fresh BMP280 pressure in pascals and vertical speed in cm/s at up to **5 Hz**, using `$LK8EX1` over Nordic UART BLE. The vario field uses the same BMP280 + MPU6050 estimate as **FUSED VARIO** and falls back to barometric vertical speed when fusion is unavailable. Zeroing the local altimeter does not change the pressure or vario stream. The feed runs on every screen and stops sending readings when pressure is stale. Bluetooth is for live telemetry. There is no flight-log or settings exchange.

## Troubleshooting

| Symptom | Check |
| --- | --- |
| `lvgl.h: No such file or directory` | Install LVGL 9.6.0 and check that Arduino IDE is using the correct sketchbook. |
| LVGL API or image-type compile errors | Verify that the sketch and assets come from this branch and that Arduino selected LVGL 9.6.0. |
| `Attitude unavailable` | Check the MPU6050 wiring and Serial Monitor. The standard chip ID is `0x68`. The `0x72` path is experimental bench support. |
| Horizon shows **Reintenta sin moverlo** | After releasing the button, let the unit rest on a stable support until calibration finishes. |
| Compass shows **Intenta de nuevo** | Repeat the calibration more slowly and cover all three axes, including sideways and upside-down poses. |
| Compass shows `---` when upright | Verify that the horizon is receiving IMU data, then run the three-axis compass calibration. |
| Vario shows `--.-` | Check the BMP280 and its wiring. The firmware accepts BMP280 addresses `0x76` and `0x77`. |
| Button does nothing | Briefly jumper XIAO **D9** directly to **GND** and release it. Look for `D9: pressed` and `D9: released` in Serial Monitor. |
| USB upload times out | Disconnect peripherals, hold **BOOT** while plugging in a USB data cable, then reselect the COM port. [Seeed bootloader guide](https://wiki.seeedstudio.com/xiao_esp32s3_getting_started/#bootloader-mode) |

The original dashboard and SquareLine artwork are credited to **LazyDays Creation** in the sketch.
