#ifndef PID_H
#define PID_H

// ============================================================
// PID Controller
//
// P (Proportional): Reacts to current error.
//                   Too high = oscillates wildly.
// I (Integral)    : Fixes steady-state error over time.
//                   Too high = slow oscillation / windup.
// D (Derivative)  : Dampens the correction (shock absorber).
//                   Too high = reacts to noise, gets twitchy.
//
// limit: caps the integral to prevent "windup" — a situation
// where the drone is tilted for a long time and the integral
// accumulates so much that the motors go full power when
// it finally levels out.
// ============================================================

class PIDController {
public:
    PIDController(float p, float i, float d, float lim)
        : kp(p), ki(i), kd(d), limit(lim),
          integral(0.0f), lastError(0.0f) {}

    // setpoint : what we WANT (e.g. 0 degrees for hover)
    // measured : what we HAVE (Kalman angle)
    // dt       : time step in seconds (must match your loop rate)
    float calculate(float setpoint, float measured, float dt) {
        // How far are we from the target?
        float error = setpoint - measured;

        // Accumulate error over time
        integral += error * dt;

        // Anti-windup clamp
        if (integral >  limit) integral =  limit;
        if (integral < -limit) integral = -limit;

        // Rate of change of error (how fast is the tilt growing?)
        float derivative = (error - lastError) / dt;
        lastError = error;

        // Final output: sum of all three terms
        return (kp * error) + (ki * integral) + (kd * derivative);
    }

    // Reset the integrator (call this when switching modes or arming)
    void reset() {
        integral  = 0.0f;
        lastError = 0.0f;
    }

private:
    float kp, ki, kd, limit;
    float integral, lastError;
};

#endif