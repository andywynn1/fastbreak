#include "ctrl/motion_profile.hpp"

#include "config.hpp"

#include <cmath>

namespace fb {

void MotionProfile::reset(float deg) {
    target_ = pos_ = deg;
    vel_ = 0.f;
}

float MotionProfile::step(float dt) {
    // Trapezoid: speed up, cruise, then slow down in time to stop on target.
    const float err = target_ - pos_;
    const float stopDist = vel_ * vel_ / (2.f * cfg::kMaxAccDps2);
    float desired = 0.f;
    if (std::fabs(err) > stopDist) desired = (err > 0.f ? 1.f : -1.f) * cfg::kMaxVelDps;

    const float maxDv = cfg::kMaxAccDps2 * dt;
    float dv = desired - vel_;
    if (dv > maxDv) dv = maxDv;
    if (dv < -maxDv) dv = -maxDv;
    vel_ += dv;
    pos_ += vel_ * dt;

    // Snap when close and slow, so it doesn't hunt around the target.
    if (std::fabs(target_ - pos_) < 0.05f && std::fabs(vel_) < maxDv) {
        pos_ = target_;
        vel_ = 0.f;
    }
    return pos_;
}

float dampedCommand(float setpointDeg, float plannedDps, float measuredDps) {
    return setpointDeg - cfg::kDampGain * (measuredDps - plannedDps);
}

}  // namespace fb
