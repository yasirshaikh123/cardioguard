# CardioGuard (Demo v2)

A NodeMCU (ESP8266)-based heart rate and SpO2 screening prototype using the MAX30102 optical sensor, a 16x2 I2C LCD, and a local Wi-Fi web dashboard.

> **Disclaimer:** This project is a screening prototype only and is **not** intended for medical diagnosis.

## Hardware

- **Board:** NodeMCU 1.0 (ESP-12E Module / ESP8266)
- **Sensor:** MAX30102 Pulse Oximeter and Heart-Rate Sensor
- **Display:** 16x2 I2C LCD (`0x27` or `0x3F`, auto-detected at startup)

### Wiring

The MAX30102 and 16x2 LCD share the same I2C bus:

| Signal | NodeMCU Pin |
| ------ | ----------- |
| SDA    | `D2` (GPIO 4) |
| SCL    | `D1` (GPIO 5) |

## Features

- **Custom Beat Detector (`BeatDetector`):**
  - Samples IR data at `100 samples/s` using a sample counter rather than `millis()`.
  - Applies 2nd-order Butterworth band-pass filtering (`0.6 Hz` high-pass, `4 Hz` low-pass) to remove drift and noise.
  - Uses median-based interval filtering to reject outliers and tolerates brief finger slips (`< 1.5 s`) without resetting HR.
- **SpO2 Estimation:** Averages every 4 samples (`25 samples/s`) into `spo2_algorithm.h`.
- **LED Auto-Gain (`autoGain`):** Dynamically adjusts Red/IR LED power to avoid signal saturation or weak readings.
- **Screening Risk Level:** Computes `LOW`, `MODERATE`, or `HIGH` from heart rate, SpO2, and `USER_AGE`.
- **Local Web Dashboard:** Starts an ESP8266 Wi-Fi Access Point and serves a live-updating UI (`/` and `/data` JSON endpoint).

## Setup & Usage

1. Install the required Arduino libraries:
   - **SparkFun MAX3010x Pulse and Proximity Sensor Library**
   - **LiquidCrystal I2C** (Frank de Brabander)
2. Open `cardioguard_demo_v2.ino` in the Arduino IDE, select **NodeMCU 1.0 (ESP-12E Module)**, and flash the board.
3. Connect to the Wi-Fi network:
   - **SSID:** `CardioGuard`
   - **Password:** `12345678`
4. Open `http://192.168.4.1` in your browser and place your finger on the MAX30102 sensor.
