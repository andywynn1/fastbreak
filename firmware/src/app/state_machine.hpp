// Stopped, Waiting, Tracking, Lost, Search, Link lost. See docs/architecture.md.
// No Pico SDK headers here, so host/tests can build and test it on the Mac.
#pragma once

#include "config.hpp"
#include "ctrl/motion_profile.hpp"
#include "protocol.hpp"  // shared/protocol.hpp

#include <cstdint>

namespace fb {

enum class State { Waiting, Tracking, Lost, Search, LinkLost, Stopped };

const char* stateName(State s);  // "waiting", "tracking", "lost", "search", "linklost", "stopped"

class StateMachine {
public:
    // Hands a message from the laptop to the right function below.
    void onMessage(const proto::Message& m, float currentDeg, uint32_t nowMs);

    // currentDeg is where the camera is now (yaw estimate or servo command).
    void onAngle(float offsetDeg, float currentDeg, uint32_t nowMs);  // relative mode
    void onTarget(float yawDeg, uint32_t nowMs);                      // absolute mode
    void onNone(uint32_t nowMs);
    void onStop(uint32_t nowMs);                // hold still until the next angle, target or none
    void onTurn(float deg, uint32_t nowMs);     // turn by this much. Only while stopped
    // Call once per control loop, after the messages. Runs the timers and moves
    // the goal: the pan in Search, back to center in Waiting.
    void tick(float currentDeg, float dt, uint32_t nowMs);

    // The two ends the user set, in any order. Following and searching stay
    // between them. Turning by hand while stopped can go past them, so the user
    // can set wider ones.
    void setLimits(float aDeg, float bDeg);
    void clearLimits();  // back to +-kLimitDeg and the default search range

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
    float min_ = -cfg::kLimitDeg;  // the ends the user set
    float max_ = cfg::kLimitDeg;
    float searchMin_ = cfg::kSearchMinDeg;
    float searchMax_ = cfg::kSearchMaxDeg;
    bool searchRight_ = true;   // which end the pan is heading for
    bool catchingUp_ = false;   // easing to the players after a search or a stop
    MotionProfile easer_;       // moves the goal in Stopped, Search and while catching up
    bool changed_ = true;  // send the first status at startup
};

}  // namespace fb
