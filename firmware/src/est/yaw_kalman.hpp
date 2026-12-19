// 1D yaw Kalman filter. State: yaw (deg) and gyro bias (deg/s).
// The gyro drives the prediction. The servo model (commanded angle through a
// lag) is the measurement, since the MG995 has no position feedback.
#pragma once

namespace fb {

class YawKalman {
public:
    void reset(float yawDeg, float biasDps);
    void predict(float gyroZDps, float dt);  // yaw += (gyro - bias) * dt
    void correct(float servoModelDeg);       // pull toward the servo's expected angle

    float yaw() const { return yaw_; }
    float bias() const { return bias_; }
    float rate() const { return rate_; }     // gyro minus bias

private:
    float yaw_ = 0.f;
    float bias_ = 0.f;
    float rate_ = 0.f;
    float P_[2][2] = {{1.f, 0.f}, {0.f, 1.f}};  // covariance

    // TODO: tune on the bench.
    float qYaw_ = 0.01f;   // process noise on yaw
    float qBias_ = 1e-6f;  // bias drifts very slowly
    float rServo_ = 4.f;   // servo model is rough, so trust it loosely
};

// First-order lag model of the servo: where it probably is, given commands.
class ServoModel {
public:
    float step(float commandDeg, float dt);  // returns the modeled angle
    float angle() const { return angle_; }

private:
    float angle_ = 0.f;
};

}  // namespace fb
