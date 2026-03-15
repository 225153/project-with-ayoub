#include <Arduino.h>
#include <Wire.h>
#include "kalman.h"
#include "pid.h"

// ============================================================
// HARDWARE ADDRESSES
// ============================================================
#define MPU_ADDR     0x68   // MPU9250 I2C address (AD0 pin LOW)
#define PWR_MGMT_1   0x6B   // Register: wakes up the sensor
#define ACCEL_XOUT_H 0x3B   // Register: first byte of accel data
                            // (14 bytes follow: Ax,Ay,Az,Temp,Gx,Gy,Gz)

// ============================================================
// LOOP TIMING
// 250 Hz = one loop every 4000 microseconds (4 ms)
// This must stay consistent — the Kalman and PID math
// depends on DT being accurate.
// ============================================================
#define LOOP_US  4000           // microseconds per loop
const float DT = 0.004f;       // seconds per loop (= 4ms)
unsigned long lastLoopTime = 0;

// ============================================================
// CALIBRATION OFFSETS
// These are calculated automatically at startup.
// DO NOT hardcode these — let the sensor measure itself.
// ============================================================
float ax_bias = 0.0f, ay_bias = 0.0f, az_bias = 0.0f;
float gx_bias = 0.0f, gy_bias = 0.0f, gz_bias = 0.0f;

// ============================================================
// KALMAN FILTER INSTANCES
// One per axis that needs angle estimation.
// We don't need one for Yaw because without a magnetometer,
// yaw angle cannot be reliably estimated — only yaw RATE.
// ============================================================
Kalman kalmanRoll;
Kalman kalmanPitch;

// ============================================================
// PID CONTROLLER INSTANCES
// Values below are STARTING POINTS — you will need to tune
// these once the drone is on a test rig with motors running.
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
void     initMPU();
void     calibrateIMU();
void     readMPU(int16_t &ax, int16_t &ay, int16_t &az,
                 int16_t &gx, int16_t &gy, int16_t &gz);

// ============================================================
// SETUP
// ============================================================
void setup() {
    Serial.begin(115200);
    while (!Serial && millis() < 3000) {}  // Wait for Serial Monitor

    // Configure I2C pins for Raspberry Pi Pico
    // SDA = GP4 (Pin 6), SCL = GP5 (Pin 7)
    Wire.begin();
    Wire.setClock(400000);  // 400 kHz fast mode

    // Wake up the MPU9250
    initMPU();

    // ---- CALIBRATION ----
    // The sensor will collect 500 readings while stationary,
    // average them, and store the error as bias offsets.
    // These offsets are then subtracted from every future reading.
    calibrateIMU();

    // Seed the Kalman filters with the first real angle reading
    // so they don't start at 0 and "snap" to the real angle.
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
// MAIN LOOP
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
    // Accelerometer: divide by 16384 to get units of 'g' (gravity)
    // This is correct for the default ±2g range.
    float AccX = ((float)rax / 16384.0f) - ax_bias;
    float AccY = ((float)ray / 16384.0f) - ay_bias;
    float AccZ = ((float)raz / 16384.0f) - az_bias;

    // Gyroscope: divide by 131 to get degrees per second
    // This is correct for the default ±250 deg/s range.
    float GyroX = ((float)rgx / 131.0f) - gx_bias;
    float GyroY = ((float)rgy / 131.0f) - gy_bias;
    float GyroZ = ((float)rgz / 131.0f) - gz_bias;

    // ---- 4. CALCULATE ACCELEROMETER ANGLES ----
    // These use trigonometry (from your course slides) to
    // figure out tilt from gravity direction.
    // Noisy when vibrating — that's why we use Kalman.
    float accRoll  = atan2f(AccY, AccZ) * 180.0f / PI;
    float accPitch = atan2f(-AccX, sqrtf(AccY*AccY + AccZ*AccZ)) * 180.0f / PI;

    // ---- 5. KALMAN FILTER ----
    // Feed the noisy accel angle AND the drifty gyro rate.
    // Output is a clean, stable angle in degrees.
    float rollAngle  = kalmanRoll.getAngle (accRoll,  GyroX, DT);
    float pitchAngle = kalmanPitch.getAngle(accPitch, GyroY, DT);

    // ---- 6. PID CALCULATION ----
    // Setpoint = 0 means "stay level / hover"
    // Output is the correction power to apply to the motors.
    float rollOutput  = rollPID.calculate (0.0f, rollAngle,  DT);
    float pitchOutput = pitchPID.calculate(0.0f, pitchAngle, DT);

    // ---- 7. SERIAL OUTPUT FOR TESTING ----
    // Open Serial Monitor at 115200 baud to see this.
    // Later you will replace this with motor mixing code.
    Serial.print("Roll:");    Serial.print(rollAngle,  2);
    Serial.print("\tPitch:"); Serial.print(pitchAngle, 2);
    Serial.print("\tYawRate:"); Serial.println(GyroZ,  2);
}

// ============================================================
// FUNCTION: initMPU
// Wakes the MPU9250 from sleep mode.
// The chip powers on in sleep — you MUST do this or you
// will only ever read zeros.
// ============================================================
void initMPU() {
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(PWR_MGMT_1);
    Wire.write(0x00);           // 0x00 = wake up, use internal clock
    Wire.endTransmission(true);
    delay(100);                 // Give sensor time to wake up
    Serial.println("MPU9250 initialized.");
}

// ============================================================
// FUNCTION: calibrateIMU
//
// HOW IT WORKS:
//   1. Collects 500 raw samples while the sensor is still.
//   2. Averages them to find the sensor's "resting error" (bias).
//   3. Stores bias in global variables.
//   4. From this point on, every reading subtracts the bias.
//
// WHY 500 SAMPLES:
//   Random electrical noise averages out over many readings.
//   500 samples at 2ms each = ~1 second of calibration time.
//
// GRAVITY ON Z-AXIS:
//   When flat, the accelerometer sees gravity as +1g on Z.
//   We subtract 1.0 from az_bias so that "flat" reads az = 1.0
//   instead of being zeroed out.
// ============================================================
void calibrateIMU() {
    Serial.println("============================================");
    Serial.println("CALIBRATING — Keep sensor FLAT and STILL...");
    Serial.println("============================================");

    const int SAMPLES = 2000;
    long sum_ax = 0, sum_ay = 0, sum_az = 0;
    long sum_gx = 0, sum_gy = 0, sum_gz = 0;

    for (int i = 0; i < SAMPLES; i++) {
        int16_t ax, ay, az, gx, gy, gz;
        readMPU(ax, ay, az, gx, gy, gz);
        sum_ax += ax;
        sum_ay += ay;
        sum_az += az;
        sum_gx += gx;
        sum_gy += gy;
        sum_gz += gz;
        delay(1);  // 1ms between samples = ~2 second total
    }

    // Convert raw sums to averaged, scaled biases
    ax_bias = (float)sum_ax / SAMPLES / 16384.0f;
    ay_bias = (float)sum_ay / SAMPLES / 16384.0f;
    az_bias = ((float)sum_az / SAMPLES / 16384.0f) - 1.0f; // subtract gravity

    gx_bias = (float)sum_gx / SAMPLES / 131.0f;
    gy_bias = (float)sum_gy / SAMPLES / 131.0f;
    gz_bias = (float)sum_gz / SAMPLES / 131.0f;

    // Print the calculated offsets so you can see them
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
// Each value is two bytes (high byte first) combined with
// bit-shifting into a signed 16-bit integer.
// ============================================================
void readMPU(int16_t &ax, int16_t &ay, int16_t &az,
             int16_t &gx, int16_t &gy, int16_t &gz) {
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(ACCEL_XOUT_H);      // Start at first accel register
    Wire.endTransmission(false);   // false = keep connection open
    Wire.requestFrom(MPU_ADDR, 14, true); // Request 14 bytes

    ax = (Wire.read() << 8) | Wire.read();
    ay = (Wire.read() << 8) | Wire.read();
    az = (Wire.read() << 8) | Wire.read();
    Wire.read(); Wire.read();       // Skip temperature registers
    gx = (Wire.read() << 8) | Wire.read();
    gy = (Wire.read() << 8) | Wire.read();
    gz = (Wire.read() << 8) | Wire.read();
}




