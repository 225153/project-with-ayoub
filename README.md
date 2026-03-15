# 🚁 Pico Flight Controller Base (MPU9250 + Kalman Filter + PID)

This branch contains the foundational flight controller code for a Raspberry Pi Pico (RP2040) using the MPU9250 9-DOF IMU sensor. 

## 🛠️ Features Included
* **Hardware Target**: Raspberry Pi Pico & MPU9250 IMU communicating over I2C.
* **Architecture**: PlatformIO + Arduino Framework Core (`mbed_rp2040`).
* **Optimized Sensor Reading**: I2C burst reads at 400kHz to quickly capture 14 bytes (Accel + Gyro) in a single transaction.
* **Auto-Calibration Strategy**: A 500-sample automatic zero-bias calibration runs on startup. Ensure the board is perfectly flat and motionless during boot.
* **Sensor Fusion (Kalman Filter)**: Implemented 1D Kalman tracking filters for **Roll** and **Pitch** to actively eliminate accelerometer high-frequency vibration noise and gyroscope long-term drift.
* **Stabilized Control Loop**: A strictly enforced *250Hz (4ms)* timing loop guarantees that the delta-time ($dt$) remains perfectly accurate for math algorithms.
* **PID Controllers**: Independent Proportional-Integral-Derivative controllers are structurally initialized for Roll and Pitch axes (currently set at $P=1.2$, $I=0.04$, $D=0.08$).

## 🔌 Hardware Wiring (Pico to MPU9250)
| MPU9250 Pin | Raspberry Pi Pico Pin | Logic Type |
| :---: | :--- | :--- |
| **SDA** | **GP4** (Physical Pin 6) | I2C0 SDA |
| **SCL** | **GP5** (Physical Pin 7) | I2C0 SCL |
| **VCC** | **3.3V** (Physical Pin 36) | Power |
| **GND** | **GND** (Any Ground Pin)  | Ground |

## 🚀 Getting Started
1. Clone this repository and ensure you are on this specific branch.
2. Open the project map in **PlatformIO** (VS Code).
3. Connect your Raspberry Pi Pico over USB. 
4. Build and click **Upload**.
5. Once uploaded, open the **Serial Monitor** at `115200` baud.
6. Look for `MPU9250 initialized` and wait for the brief `.calibrateIMU()` process to calculate offsets. It will immediately output:
   `Roll: x.xx  Pitch: x.xx  YawRate: x.xx`

## 🔮 Next Steps
The loop currently structures `rollOutput` and `pitchOutput` from the active PID models. The final implementation requires taking these stable control variables and mixing them down to individual Motor PWM signals (e.g., using analogWrite or DShot to ESCs).
