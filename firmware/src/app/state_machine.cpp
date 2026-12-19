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

void StateMachine::heardFromLaptop(uint32_t nowMs) {
    lastMsgMs_ = nowMs;
    if (state_ == State::LinkLost) enter(State::Waiting);
}

void StateMachine::onAngle(float offsetDeg, float currentDeg, uint32_t nowMs) {
    heardFromLaptop(nowMs);
    enter(State::Tracking);
    // The offset is stale by the time it arrives, so only apply part of it.
    if (std::fabs(offsetDeg) >= cfg::kDeadbandDeg) {
        goal_ = currentDeg + cfg::kRelGain * offsetDeg;
    }
}

void StateMachine::onTarget(float yawDeg, uint32_t nowMs) {
    heardFromLaptop(nowMs);
    enter(State::Tracking);
    goal_ = yawDeg;
}

void StateMachine::onNone(uint32_t nowMs) {
    heardFromLaptop(nowMs);
    if (state_ == State::Tracking) {
        enter(State::Lost);
        lostSinceMs_ = nowMs;
    }
    // Lost holds the last goal. Return and Waiting keep doing what they do.
}

void StateMachine::tick(float currentDeg, float dt, uint32_t nowMs) {
    if (state_ != State::LinkLost && nowMs - lastMsgMs_ > cfg::kLinkTimeoutMs) {
        enter(State::LinkLost);
        goal_ = currentDeg;  // hold still
        return;
    }
    switch (state_) {
        case State::Waiting:
            goal_ = 0.f;
            break;
        case State::Lost:
            if (nowMs - lostSinceMs_ >= cfg::kLostToReturnMs) enter(State::Return);
            break;
        case State::Return: {
            const float step = cfg::kReturnDps * dt;
            if (std::fabs(goal_) <= step) {
                goal_ = 0.f;
                enter(State::Waiting);
            } else {
                goal_ -= (goal_ > 0.f ? step : -step);
            }
            break;
        }
        case State::Tracking:
        case State::LinkLost:
            break;
    }
}

}  // namespace fb
