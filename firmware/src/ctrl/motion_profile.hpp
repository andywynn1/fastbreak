// Stage 2: moves a setpoint toward the target with capped speed and acceleration.
// Tunables are in config.hpp. Tested on the laptop in host/tests/test_motion_profile.cpp.
#pragma once

#include "config.hpp"

namespace fb {

class MotionProfile {
public:
    void setCaps(float maxVelDps, float maxAccDps2);  // keeps the current speed
    void reset(float deg);         // jump to deg, speed 0
    void setTarget(float deg);     // can change mid-move. Skips NaN
    float step(float dt);          // next setpoint
    float target() const { return target_; }
    float position() const { return pos_; }
    float velocity() const { return vel_; }  // planned speed right now

private:
    float target_ = 0.f;
    float pos_ = 0.f;
    float vel_ = 0.f;
    float maxVel_ = cfg::kMaxVelDps;
    float maxAcc_ = cfg::kMaxAccDps2;
};

// command = setpoint - kDampGain * (measured rate - planned rate)
// With no working gyro, pass the planned rate as measured: that turns damping off.
float dampedCommand(float setpointDeg, float plannedDps, float measuredDps);

}  // namespace fb
