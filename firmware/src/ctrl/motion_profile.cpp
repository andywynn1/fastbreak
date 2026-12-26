#include "ctrl/motion_profile.hpp"

#include "config.hpp"

#include <algorithm>
#include <cmath>

namespace fb {

void MotionProfile::setCaps(float maxVelDps, float maxAccDps2) {
    maxVel_ = maxVelDps;
    maxAcc_ = maxAccDps2;
}

void MotionProfile::setTarget(float deg) {
    if (std::isfinite(deg)) target_ = deg;
}

void MotionProfile::reset(float deg) {
    if (!std::isfinite(deg)) return;
    target_ = pos_ = deg;
    vel_ = 0.f;
}

float MotionProfile::step(float dt) {
    if (!(dt > 0.f)) return pos_;
    // Trapezoid: speed up, cruise, then slow down in time to stop on target.
    // The fastest speed that can still stop in the distance left is
    // sqrt(2 * acc * dist). The half terms correct for moving in ticks of dt:
    // without them the setpoint brakes a tick late and runs past the target.
    const float err = target_ - pos_;
    const float dist = std::fabs(err);
    const float maxDv = maxAcc_ * dt;
    const float half = 0.5f * maxDv;
    float speed = std::sqrt(half * half + 2.f * maxAcc_ * dist) - half;
    speed = std::min({speed, maxVel_, dist / dt});  // dist / dt lands on target
    const float desired = std::copysign(speed, err);

    const float before = vel_;
    vel_ += std::clamp(desired - vel_, -maxDv, maxDv);
    pos_ += vel_ * dt;

    // Snap when close and slow, so it doesn't hunt around the target. Checking
    // the speed before this tick keeps the stop itself inside the accel cap.
    if (std::fabs(target_ - pos_) < 0.05f && std::fabs(before) <= maxDv) {
        pos_ = target_;
        vel_ = 0.f;
    }
    return pos_;
}

float dampedCommand(float setpointDeg, float plannedDps, float measuredDps) {
    if (!std::isfinite(measuredDps)) return setpointDeg;
    return setpointDeg - cfg::kDampGain * (measuredDps - plannedDps);
}

}  // namespace fb
