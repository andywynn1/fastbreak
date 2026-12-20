#include "app/state_machine.hpp"

#include "config.hpp"

#include <cmath>

namespace fb {

const char* stateName(State s) {
    switch (s) {
        case State::Waiting:  return "waiting";
        case State::Tracking: return "tracking";
        case State::Lost:     return "lost";
        case State::Return:   return "return";
        case State::LinkLost: return "linklost";
    }
    return "unknown";
}

void StateMachine::enter(State s) {
    if (s != state_) changed_ = true;
    state_ = s;
}

bool StateMachine::changed() {
    const bool c = changed_;
    changed_ = false;
    return c;
}

// Every goal goes through here, so it never leaves the +-80 degree range.
void StateMachine::setGoal(float deg) {
    if (!std::isfinite(deg)) return;
    if (deg > cfg::kLimitDeg) deg = cfg::kLimitDeg;
    if (deg < -cfg::kLimitDeg) deg = -cfg::kLimitDeg;
    goal_ = deg;
}

// Moves the goal toward 0 at kReturnDps and stops exactly at 0.
void StateMachine::driftToCenter(float dt) {
    if (dt <= 0.f) return;
    const float step = cfg::kReturnDps * dt;
    if (std::fabs(goal_) <= step) {
        goal_ = 0.f;
    } else {
        goal_ -= (goal_ > 0.f ? step : -step);
    }
}

void StateMachine::heardFromLaptop(uint32_t nowMs) {
    lastMsgMs_ = nowMs;
    if (state_ == State::LinkLost) enter(State::Waiting);
}

void StateMachine::onAngle(float offsetDeg, float currentDeg, uint32_t nowMs) {
    heardFromLaptop(nowMs);
    if (!std::isfinite(offsetDeg) || !std::isfinite(currentDeg)) return;
    enter(State::Tracking);
    // The offset is stale by the time it arrives, so only apply part of it.
    // Small offsets are jitter near the center: keep the old goal.
    if (std::fabs(offsetDeg) >= cfg::kDeadbandDeg) {
        setGoal(currentDeg + cfg::kRelGain * offsetDeg);
    }
}

void StateMachine::onTarget(float yawDeg, uint32_t nowMs) {
    heardFromLaptop(nowMs);
    if (!std::isfinite(yawDeg)) return;
    enter(State::Tracking);
    setGoal(yawDeg);
}

void StateMachine::onNone(uint32_t nowMs) {
    heardFromLaptop(nowMs);
    if (state_ == State::Tracking) {
        enter(State::Lost);
        lostSinceMs_ = nowMs;
    }
    // Lost keeps its timer. Return and Waiting keep doing what they do.
}

void StateMachine::tick(float currentDeg, float dt, uint32_t nowMs) {
    // Unsigned subtraction, so this still works when the ms counter wraps.
    if (state_ != State::LinkLost && nowMs - lastMsgMs_ > cfg::kLinkTimeoutMs) {
        enter(State::LinkLost);
        setGoal(currentDeg);  // hold still where the camera is
        return;
    }
    switch (state_) {
        case State::Waiting:
            // Already 0 in normal use. After a link loss the goal may be off
            // center, so ease back instead of jumping there at full servo speed.
            driftToCenter(dt);
            break;
        case State::Lost:
            if (nowMs - lostSinceMs_ >= cfg::kLostToReturnMs) enter(State::Return);
            break;
        case State::Return:
            driftToCenter(dt);
            if (goal_ == 0.f) enter(State::Waiting);
            break;
        case State::Tracking:
        case State::LinkLost:
            break;
    }
}

}  // namespace fb
