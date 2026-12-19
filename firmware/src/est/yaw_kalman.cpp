#include "est/yaw_kalman.hpp"

#include "config.hpp"

namespace fb {

void YawKalman::reset(float yawDeg, float biasDps) {
    yaw_ = yawDeg;
    bias_ = biasDps;
    rate_ = 0.f;
    P_[0][0] = 1.f; P_[0][1] = 0.f;
    P_[1][0] = 0.f; P_[1][1] = 1.f;
}

void YawKalman::predict(float gyroZDps, float dt) {
    rate_ = gyroZDps - bias_;
    yaw_ += rate_ * dt;

    // P = F P F' + Q, with F = [[1, -dt], [0, 1]]
    const float p00 = P_[0][0] - dt * (P_[1][0] + P_[0][1]) + dt * dt * P_[1][1] + qYaw_;
    const float p01 = P_[0][1] - dt * P_[1][1];
    const float p10 = P_[1][0] - dt * P_[1][1];
    const float p11 = P_[1][1] + qBias_;
    P_[0][0] = p00; P_[0][1] = p01;
    P_[1][0] = p10; P_[1][1] = p11;
}

void YawKalman::correct(float servoModelDeg) {
    // Measurement z = yaw, so H = [1, 0].
    const float s = P_[0][0] + rServo_;
    const float k0 = P_[0][0] / s;
    const float k1 = P_[1][0] / s;
    const float err = servoModelDeg - yaw_;
    yaw_ += k0 * err;
    bias_ += k1 * err;

    const float p00 = (1.f - k0) * P_[0][0];
    const float p01 = (1.f - k0) * P_[0][1];
    const float p10 = P_[1][0] - k1 * P_[0][0];
    const float p11 = P_[1][1] - k1 * P_[0][1];
    P_[0][0] = p00; P_[0][1] = p01;
    P_[1][0] = p10; P_[1][1] = p11;
}

float ServoModel::step(float commandDeg, float dt) {
    // TODO: the MG995 also has a top speed. Add a rate cap once measured.
    const float alpha = dt / (cfg::kServoLagS + dt);
    angle_ += alpha * (commandDeg - angle_);
    return angle_;
}

}  // namespace fb
