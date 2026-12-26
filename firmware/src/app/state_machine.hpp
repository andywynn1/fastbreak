// Waiting, Tracking, Lost, Search, Link lost. See docs/architecture.md.
// No Pico SDK headers here, so host/tests can build and test it on the Mac.
#pragma once

#include "config.hpp"
#include "ctrl/motion_profile.hpp"

#include <cstdint>

namespace fb {

enum class State { Waiting, Tracking, Lost, Search, LinkLost };

const char* stateName(State s);  // "waiting", "tracking", "lost", "search", "linklost"

class StateMachine {
public:
    // currentDeg is where the camera is now (yaw estimate or servo command).
    void onAngle(float offsetDeg, float currentDeg, uint32_t nowMs);  // relative mode
    void onTarget(float yawDeg, uint32_t nowMs);                      // absolute mode
    void onNone(uint32_t nowMs);
    // Call once per control loop, after the messages. Runs the timers and moves
    // the goal: the pan in Search, back to center in Waiting.
    void tick(float currentDeg, float dt, uint32_t nowMs);

    // The two ends of the search pan, in any order. Clamped to +-kLimitDeg.
    void setSearchRange(float aDeg, float bDeg);

    State state() const { return state_; }
    float goalDeg() const { return goal_; }  // where the camera should head now, within +-kLimitDeg
    bool changed();                          // true once after each state change

private:
    void enter(State s);
    void heardFromLaptop(uint32_t nowMs);
    void setGoal(float deg);
    void driftToCenter(float dt);
    void aimAt(float deg);
    void startSearch();
    void aimAtSearchEnd();

    State state_ = State::Waiting;
    float goal_ = 0.f;
    uint32_t lastMsgMs_ = 0;
    uint32_t lostSinceMs_ = 0;  // first "none" in Lost or Waiting
    bool waitTimed_ = false;    // that timer is running in Waiting
    float searchMin_ = cfg::kSearchMinDeg;
    float searchMax_ = cfg::kSearchMaxDeg;
    bool searchRight_ = true;   // which end the pan is heading for
    bool catchingUp_ = false;   // easing from the search to the players it found
    MotionProfile easer_;       // moves the goal in Search and while catching up
    bool changed_ = true;  // send the first status at startup
};

}  // namespace fb
