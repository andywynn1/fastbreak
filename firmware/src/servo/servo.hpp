// MG995 on a 50 Hz PWM pin. Angle in degrees, 0 is center, right is positive.
#pragma once

namespace fb {

class Servo {
public:
    void init(int pin);            // 50 Hz PWM, starts at center
    void setAngle(float deg);      // clamps to +-cfg::kLimitDeg
    float commanded() const { return commanded_; }

private:
    int pin_ = -1;
    float commanded_ = 0.f;
};

}  // namespace fb
