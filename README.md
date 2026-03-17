# Raspberry Pi Pico Flight Controller Base

A high-performance, dual-core flight controller telemetry and sensor fusion system built for the RP2040 (Raspberry Pi Pico). This repository serves as the foundation for a custom quadcopter, taking full advantage of the Pico's hardware capabilities to separate flight-critical math from user interface and secondary sensor polling.

## 🚀 Features

* **Dual-Core Processing**: Complete isolation of the 250Hz flight loop from the 5Hz UI loop.
* **Sensor Fusion**: Custom 1D Kalman Filters for accurate Roll and Pitch angle estimation using an MPU9250.
* **Auto-Calibration**: IMU gyro and accelerometer resting biases are calculated automatically upon startup.
* **Relative Altitude**: BMP280 barometer implementation using standard Bosch compensation equations, modified to zero out altitude at ground level automatically.
* **Headless/OLED Support**: Real-time telemetry is streamed via Serial (10Hz) and to an onboard 1.3" OLED via a secondary I2C bus.

## 🛠 Hardware Architecture & Wiring

The system uses two independent I2C buses to prevent slow sensors or UI drawing from blocking the primary IMU polling.

### Primary Bus (I2C0) - Flight Critical
* **SDA:** GP4 (Physical Pin 6)
* **SCL:** GP5 (Physical Pin 7)
* **Devices Attached:** 
  * `MPU9250` (Address: `0x68`) - Polls raw accelerometer and gyro data at 250Hz.
  * `BMP280` (Address: `0x76` or `0x77`) - Hum/Pressure/Temp compensated readings for altitude.

### Secondary Bus (I2C1) - User Interface
* **SDA:** GP6 (Physical Pin 9)
* **SCL:** GP7 (Physical Pin 10)
* **Devices Attached:**
  * `1.3" SH1106 OLED` (Address: `0x3C`) - Draws Roll, Pitch, Yaw, Altitude, and Pressure at 5Hz.

## 🧠 Dual-Core Software Splitting

The RP2040 allows us to run entirely distinct setups and loops across its two ARM Cortex-M0+ cores.

### **Core 0 (Flight Core)** `setup()` & `loop()`
1. **Priorities**: Strict 4000µs (250Hz) interval loop.
2. **Tasks**:
   * Reads raw bytes from the MPU9250.
   * Feeds the data into the Kalman Filter for orientation mapping.
   * Computes PID errors (prepared for motor mixing).
   * Shares volatile orientation variables (`shared_roll`, `shared_pitch`, `shared_yaw`) into global memory.

### **Core 1 (UI & Secondary Core)** `setup1()` & `loop1()`
1. **Priorities**: Non-blocking, best-effort timing (5Hz).
2. **Tasks**:
   * Delays startup for 8 seconds to allow Core 0 to complete hardware calibration.
   * Polls the BMP280 over I2C0, calculates exact compensated Pascals/hPa using factory data blocks.
   * Reads volatile orientation data from Core 0.
   * Paints the customized telemetry dashboard onto the SH1106 OLED.

## ⚙️ Compilation & Flashing

This project is built using PlatformIO.

**Important Core Requirement**: This code relies on the **Earle Philhower** `arduino-pico` core for proper dual-core (`setup1`/`loop1`) and custom I2C pin routing (`Wire.setSDA`). 

**Libraries Required:**
* `Adafruit GFX Library`
* `Adafruit SH110X`

### Flashing Instructions:
1. Open the project in VS Code with the PlatformIO extension.
2. Connect your Raspberry Pi Pico.
3. Build and Upload.
4. **Keep the sensor perfectly flat and still for the first 5 seconds after power-on** to allow the software to capture gravity offsets and ground pressure!

## 🔭 Next Steps
* PWM allocation for ESCs / Motor mixing.
* Integration of RC Receiver (SBUS/IBUS) using PIO state machines to avoid interrupts.
* Full 6-axis PID tuning.
