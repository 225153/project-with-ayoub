#ifndef KALMAN_H
#define KALMAN_H

// ============================================================
// Kalman Filter — 1D Scalar version (sufficient for a drone)
// Fuses noisy Accelerometer angles with drifty Gyroscope rates
// to produce a clean, stable angle estimate.
//
// State vector: [angle, gyro_bias]
// ============================================================

class Kalman {
public:
    Kalman() {
        // Q_angle   : How much we trust the gyroscope prediction.
        //             Lower = smoother but slower to react.
        Q_angle   = 0.001f;

        // Q_bias    : How fast we expect the gyro bias to change.
        //             Usually kept small (bias changes slowly).
        Q_bias    = 0.003f;

        // R_measure : How much we trust the accelerometer measurement.
        //             Higher = we trust it less (more filtering).
        R_measure = 0.03f;

        angle = 0.0f;
        bias  = 0.0f;

        // Error covariance matrix — starts at zero (no uncertainty yet)
        P[0][0] = 0.0f;
        P[0][1] = 0.0f;
        P[1][0] = 0.0f;
        P[1][1] = 0.0f;
    }

    // Call this every loop iteration.
    // newAngle : angle from accelerometer (degrees)
    // newRate  : angular rate from gyroscope (degrees/sec)
    // dt       : time since last call (seconds) — must be consistent!
    float getAngle(float newAngle, float newRate, float dt) {

        // ---- STEP 1: PREDICT ----
        // Use gyroscope to predict where we are now.
        // We subtract the bias because the gyro drifts over time.
        rate   = newRate - bias;
        angle += dt * rate;

        // Update the error covariance matrix (uncertainty grows over time
        // because gyro integration accumulates error)
        P[0][0] += dt * (dt * P[1][1] - P[0][1] - P[1][0] + Q_angle);
        P[0][1] -= dt * P[1][1];
        P[1][0] -= dt * P[1][1];
        P[1][1] += Q_bias * dt;

        // ---- STEP 2: UPDATE (CORRECT) ----
        // Now check the accelerometer to see how wrong our prediction was.

        // S = total uncertainty (covariance + measurement noise)
        float S    = P[0][0] + R_measure;

        // Kalman gain: how much do we trust the accelerometer vs our prediction?
        // K[0] close to 1 = trust accelerometer more
        // K[0] close to 0 = trust gyroscope more
        float K[2];
        K[0] = P[0][0] / S;
        K[1] = P[1][0] / S;

        // Innovation: difference between accelerometer angle and our prediction
        float y = newAngle - angle;

        // Correct the angle and the bias estimate
        angle += K[0] * y;
        bias  += K[1] * y;

        // Update the covariance matrix (uncertainty decreases after correction)
        float P00_temp = P[0][0];
        float P01_temp = P[0][1];
        P[0][0] -= K[0] * P00_temp;
        P[0][1] -= K[0] * P01_temp;
        P[1][0] -= K[1] * P00_temp;
        P[1][1] -= K[1] * P01_temp;

        return angle;
    }

    // Call this to force-set the starting angle (useful after calibration)
    void setAngle(float a) { angle = a; }

private:
    float Q_angle, Q_bias, R_measure;
    float angle, bias, rate;
    float P[2][2];
};

#endif