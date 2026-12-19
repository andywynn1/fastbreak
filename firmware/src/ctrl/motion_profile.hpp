// Stage 2: moves a setpoint toward the target with capped speed and acceleration.
#pragma once

namespace fb {

class MotionProfile {
public:
    void reset(float deg);         // jump to deg, speed 0
    void setTarget(float deg) { target_ = deg; }
    float step(float dt);          // next setpoint
    float position() const { return pos_; }
    float velocity() const { return vel_; }  // planned speed right now

private:
    float target_ = 0.f;
    float pos_ = 0.f;
    float vel_ = 0.f;
};

// command = setpoint - kDampGain * (measured rate - planned rate)
float dampedCommand(float setpointDeg, float plannedDps, float measuredDps);

}  // namespace fb
