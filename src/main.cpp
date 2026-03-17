#include <Arduino.h>
#include <Wire.h>
#include "kalman.h"
#include "pid.h"
#include "lcd.h"

// ============================================================
// HARDWARE ADDRESSES
// ============================================================
#define MPU_ADDR     0x68   // MPU9250 I2C address (AD0 pin LOW)
#define PWR_MGMT_1   0x6B   // Register: wakes up the sensor
#define ACCEL_XOUT_H 0x3B   // Register: first byte of accel data
                            // (14 bytes follow: Ax,Ay,Az,Temp,Gx,Gy,Gz)

// ============================================================
// LOOP TIMING — 250Hz
// 250 Hz = one loop every 4000 microseconds (4 ms)
// This must stay consistent — the Kalman and PID math
// depends on DT being accurate.
// ============================================================
#define LOOP_US  4000           // microseconds per loop
const float DT = 0.004f;       // seconds per loop (= 4ms)
unsigned long lastLoopTime = 0;

// ============================================================
// CALIBRATION OFFSETS
// Calculated automatically at startup.
// DO NOT hardcode — let the sensor measure itself.
// ============================================================
float ax_bias = 0.0f, ay_bias = 0.0f, az_bias = 0.0f;
float gx_bias = 0.0f, gy_bias = 0.0f, gz_bias = 0.0f;

// ============================================================
// SHARED VARIABLES BETWEEN CORE 0 AND CORE 1
// volatile tells the compiler these can change at any time
// from either core so it never caches the value.
// Core 0 writes these, Core 1 reads them for the display.
// ============================================================
volatile float shared_roll  = 0.0f;
volatile float shared_pitch = 0.0f;
volatile float shared_yaw   = 0.0f;

// ============================================================
// KALMAN FILTER INSTANCES
// One per axis that needs angle estimation.
// No Yaw Kalman — without magnetometer only rate is reliable.
// ============================================================
Kalman kalmanRoll;
Kalman kalmanPitch;

// ============================================================
// PID CONTROLLER INSTANCES
// Values below are STARTING POINTS — needs tuning on test rig.
//
// Tuning guide:
//   1. Set I and D to 0. Increase P until it oscillates.
//   2. Halve P. Slowly increase D to stop the bounce.
//   3. Slowly increase I to remove any remaining steady tilt.
// ============================================================
PIDController rollPID (1.2f, 0.04f, 0.08f, 400.0f);
PIDController pitchPID(1.2f, 0.04f, 0.08f, 400.0f);

// ============================================================
// FUNCTION DECLARATIONS
// ============================================================
void initMPU();
void calibrateIMU();
void readMPU(int16_t &ax, int16_t &ay, int16_t &az,
             int16_t &gx, int16_t &gy, int16_t &gz);

// ============================================================
// SETUP — runs on Core 0
// ============================================================
void setup() {
    Serial.begin(115200);
    while (!Serial && millis() < 3000) {}

    // I2C0 for IMU — GP4/GP5
    Wire.setSDA(4);
    Wire.setSCL(5);
    Wire.begin();
    Wire.setClock(400000);

    initMPU();
    calibrateIMU();

    // Seed Kalman with first real angle reading
    // so it does not snap from 0 to real angle on first loop
    int16_t ax0, ay0, az0, gx0, gy0, gz0;
    readMPU(ax0, ay0, az0, gx0, gy0, gz0);

    float initRoll  = atan2f((float)ay0, (float)az0) * 180.0f / PI;
    float initPitch = atan2f(-(float)ax0,
                             sqrtf((float)ay0*(float)ay0 +
                                   (float)az0*(float)az0)) * 180.0f / PI;
    kalmanRoll.setAngle(initRoll);
    kalmanPitch.setAngle(initPitch);

    Serial.println("System ready. Starting main loop...");
    lastLoopTime = micros();
}

// ============================================================
// MAIN LOOP — runs on Core 0 at 250Hz
// Handles all time-critical work:
// IMU reading, Kalman filter, PID calculation.
// ============================================================
void loop() {
    // ---- 1. TIMING CONTROL ----
    // Block here until exactly 4ms have passed.
    // This makes DT accurate so Kalman and PID math is correct.
    while (micros() - lastLoopTime < LOOP_US);
    lastLoopTime = micros();

    // ---- 2. READ RAW SENSOR DATA ----
    int16_t rax, ray, raz, rgx, rgy, rgz;
    readMPU(rax, ray, raz, rgx, rgy, rgz);

    // ---- 3. APPLY CALIBRATION + SCALE TO REAL UNITS ----
    // Accelerometer: divide by 16384 to get units of 'g'
    // Correct for default ±2g range.
    float AccX = ((float)rax / 16384.0f) - ax_bias;
    float AccY = ((float)ray / 16384.0f) - ay_bias;
    float AccZ = ((float)raz / 16384.0f) - az_bias;

    // Gyroscope: divide by 131 to get degrees per second
    // Correct for default ±250 deg/s range.
    float GyroX = ((float)rgx / 131.0f) - gx_bias;
    float GyroY = ((float)rgy / 131.0f) - gy_bias;
    float GyroZ = ((float)rgz / 131.0f) - gz_bias;

    // ---- 4. CALCULATE ACCELEROMETER ANGLES ----
    // Trigonometry to find tilt from gravity direction.
    // Noisy when vibrating — that is why we use Kalman.
    float accRoll  = atan2f(AccY, AccZ) * 180.0f / PI;
    float accPitch = atan2f(-AccX, sqrtf(AccY*AccY + AccZ*AccZ)) * 180.0f / PI;

    // ---- 5. KALMAN FILTER ----
    // Fuses noisy accelerometer angle with drifty gyro rate.
    // Output is a clean stable angle in degrees.
    float rollAngle  = kalmanRoll.getAngle (accRoll,  GyroX, DT);
    float pitchAngle = kalmanPitch.getAngle(accPitch, GyroY, DT);

    // ---- 6. PID CALCULATION ----
    // Setpoint = 0 means stay level / hover.
    // Output is correction power to apply to motors.
    float rollOutput  = rollPID.calculate (0.0f, rollAngle,  DT);
    float pitchOutput = pitchPID.calculate(0.0f, pitchAngle, DT);

    // ---- 7. UPDATE SHARED VARIABLES FOR CORE 1 ----
    // Core 1 reads these to update the LCD display.
    // Writing floats is not atomic but at 10Hz display refresh
    // vs 250Hz IMU loop the risk of a torn read is acceptable
    // for a display — it will never affect flight stability.
    shared_roll  = rollAngle;
    shared_pitch = pitchAngle;
    shared_yaw   = GyroZ;

    // ---- 8. SERIAL OUTPUT FOR TESTING ----
    // Open Serial Monitor at 115200 baud to see this.
    // Remove or comment out later to save CPU time.
    Serial.print("Roll:");    Serial.print(rollAngle,  2);
    Serial.print("\tPitch:"); Serial.print(pitchAngle, 2);
    Serial.print("\tYawRate:"); Serial.println(GyroZ,  2);


    
}

// ============================================================
// FUNCTION: initMPU
// Wakes MPU9250 from sleep then waits 2 seconds for the
// gyroscope to fully stabilize before calibration begins.
// The chip powers on in sleep — must do this or reads zeros.
// ============================================================
void initMPU() {
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(PWR_MGMT_1);
    Wire.write(0x00);           // 0x00 = wake up, use internal clock
    Wire.endTransmission(true);

    Serial.println("MPU9250 waking up...");
    delay(2000);                // Wait for gyro to stabilize
    Serial.println("MPU9250 ready.");
}

// ============================================================
// FUNCTION: calibrateIMU
//
// HOW IT WORKS:
//   1. Counts down 5 seconds — place sensor flat and still.
//   2. Collects 2000 raw samples.
//   3. Averages them to find the sensor resting error (bias).
//   4. Subtracts bias from every future reading.
//
// GRAVITY ON Z AXIS:
//   When flat, accelerometer sees gravity as +1g on Z.
//   Subtracting 1.0f from az_bias corrects for this.
//   This is a physical fact not an assumption — the drone
//   will always be flat during calibration at startup.
// ============================================================
void calibrateIMU() {
    Serial.println("============================================");
    Serial.println("CALIBRATING in 5 seconds — place sensor flat!");
    Serial.println("============================================");

    for (int i = 5; i > 0; i--) {
        Serial.print("Starting in: ");
        Serial.print(i);
        Serial.println(" seconds...");
        delay(1000);
    }

    Serial.println("Calibrating NOW — do not touch!");

    const int SAMPLES = 2000;
    long sum_ax = 0, sum_ay = 0, sum_az = 0;
    long sum_gx = 0, sum_gy = 0, sum_gz = 0;

    for (int i = 0; i < SAMPLES; i++) {
        int16_t ax, ay, az, gx, gy, gz;
        readMPU(ax, ay, az, gx, gy, gz);
        sum_ax += ax; sum_ay += ay; sum_az += az;
        sum_gx += gx; sum_gy += gy; sum_gz += gz;
        delay(1);
    }

    // Accelerometer biases
    // -1.0f on Z because gravity = +1g when flat
    ax_bias = (float)sum_ax / SAMPLES / 16384.0f;
    ay_bias = (float)sum_ay / SAMPLES / 16384.0f;
    az_bias = ((float)sum_az / SAMPLES / 16384.0f) - 1.0f;

    // Gyro biases — simply average noise to zero
    gx_bias = (float)sum_gx / SAMPLES / 131.0f;
    gy_bias = (float)sum_gy / SAMPLES / 131.0f;
    gz_bias = (float)sum_gz / SAMPLES / 131.0f;

    Serial.println("Calibration complete! Offsets found:");
    Serial.print("  ax_bias="); Serial.print(ax_bias, 4);
    Serial.print("  ay_bias="); Serial.print(ay_bias, 4);
    Serial.print("  az_bias="); Serial.println(az_bias, 4);
    Serial.print("  gx_bias="); Serial.print(gx_bias, 4);
    Serial.print("  gy_bias="); Serial.print(gy_bias, 4);
    Serial.print("  gz_bias="); Serial.println(gz_bias, 4);
    Serial.println("============================================");
}

// ============================================================
// FUNCTION: readMPU
// Reads 14 bytes in one I2C transaction (fastest method):
//   Bytes  1-6  : Accelerometer X, Y, Z (2 bytes each)
//   Bytes  7-8  : Temperature (skipped)
//   Bytes  9-14 : Gyroscope X, Y, Z (2 bytes each)
// Each value is two bytes combined with bit shifting into
// a signed 16-bit integer.
// ============================================================
void readMPU(int16_t &ax, int16_t &ay, int16_t &az,
             int16_t &gx, int16_t &gy, int16_t &gz) {
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(ACCEL_XOUT_H);
    Wire.endTransmission(false);
    Wire.requestFrom(MPU_ADDR, 14, true);

    ax = (Wire.read() << 8) | Wire.read();
    ay = (Wire.read() << 8) | Wire.read();
    az = (Wire.read() << 8) | Wire.read();
    Wire.read(); Wire.read();       // Skip temperature registers
    gx = (Wire.read() << 8) | Wire.read();
    gy = (Wire.read() << 8) | Wire.read();
    gz = (Wire.read() << 8) | Wire.read();
}

// ============================================================
// CORE 1 SETUP
// Runs once on the second core at startup.
// Initializes the LCD display on I2C1 (GP6/GP7).
// The 3 second delay lets Core 0 finish its setup first
// so Serial is ready before we print anything from Core 1.
// ============================================================
void setup1() {
    delay(10000);

    initDisplay();
}

// ============================================================
// CORE 1 LOOP
// Runs forever on the second core.
// Displays Hello World at 2Hz (every 500ms) for testing.
// Core 0 IMU loop at 250Hz is completely unaffected.
// Once Hello World is confirmed working, replace
// displayHelloWorld() with the full flight data display.
// ============================================================
void loop1() {
    displayHelloWorld();
    delay(500);        
}
