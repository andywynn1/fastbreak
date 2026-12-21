// 1D yaw Kalman filter. State: yaw (deg) and gyro bias (deg/s).
// The gyro drives the prediction. The servo model (commanded angle through a
// lag) is the measurement, since the MG995 has no position feedback.
// Short term the gyro wins. Long term the servo model wins, so yaw can't drift.
// Tunables are in config.hpp. Tested on the laptop in host/tests/test_yaw_kalman.cpp.
#pragma once

namespace fb {

class YawKalman {
public:
    void reset(float yawDeg, float biasDps);
    void predict(float gyroZDps, float dt);  // yaw += (gyro - bias) * dt. Skips bad input
    void correct(float servoModelDeg);       // pull toward the servo's expected angle
    float yawVar() const { return P_[0][0]; }   // deg^2, for tests and tuning
    float biasVar() const { return P_[1][1]; }  // (deg/s)^2

    float yaw() const { return yaw_; }
    float bias() const { return bias_; }
    float rate() const { return rate_; }     // gyro minus bias

private:
    float yaw_ = 0.f;
    float bias_ = 0.f;
    float rate_ = 0.f;
    float P_[2][2] = {{1.f, 0.f}, {0.f, 1.f}};  // covariance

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
