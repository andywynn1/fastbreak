// Waiting, Tracking, Lost, Return, Link lost. See docs/architecture.md.
// No Pico SDK headers here, so host/tests can build and test it on the Mac.
#pragma once

#include <cstdint>

namespace fb {

enum class State { Waiting, Tracking, Lost, Return, LinkLost };

const char* stateName(State s);  // "waiting", "tracking", "lost", "return", "linklost"

class StateMachine {
public:
    // currentDeg is where the camera is now (yaw estimate or servo command).
    void onAngle(float offsetDeg, float currentDeg, uint32_t nowMs);  // relative mode
    void onTarget(float yawDeg, uint32_t nowMs);                      // absolute mode
    void onNone(uint32_t nowMs);
    // Call once per control loop, after the messages. Runs the timers and moves
    // the goal back to center in Return and Waiting.
    void tick(float currentDeg, float dt, uint32_t nowMs);

    State state() const { return state_; }
    float goalDeg() const { return goal_; }  // where the camera should head now, within +-kLimitDeg
    bool changed();                          // true once after each state change

private:
    void enter(State s);
    void heardFromLaptop(uint32_t nowMs);
    void setGoal(float deg);
    void driftToCenter(float dt);

    State state_ = State::Waiting;
    float goal_ = 0.f;
    uint32_t lastMsgMs_ = 0;
    uint32_t lostSinceMs_ = 0;
    bool changed_ = true;  // send the first status at startup
};

}  // namespace fb
