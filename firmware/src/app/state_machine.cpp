#include "app/state_machine.hpp"

#include "config.hpp"

#include <algorithm>
#include <cmath>

namespace fb {

const char* stateName(State s) {
    switch (s) {
        case State::Waiting:  return "waiting";
        case State::Tracking: return "tracking";
        case State::Lost:     return "lost";
        case State::Search:   return "search";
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

void StateMachine::setSearchRange(float aDeg, float bDeg) {
    if (!std::isfinite(aDeg) || !std::isfinite(bDeg)) return;
    searchMin_ = std::clamp(std::min(aDeg, bDeg), -cfg::kLimitDeg, cfg::kLimitDeg);
    searchMax_ = std::clamp(std::max(aDeg, bDeg), -cfg::kLimitDeg, cfg::kLimitDeg);
    if (state_ == State::Search) aimAtSearchEnd();
}

void StateMachine::aimAtSearchEnd() {
    easer_.setTarget(searchRight_ ? searchMax_ : searchMin_);
}

// Starts from rest at the held angle, toward the side the players were last on.
void StateMachine::startSearch() {
    enter(State::Search);
    catchingUp_ = false;
    easer_.reset(goal_);
    easer_.setCaps(cfg::kSearchDps, cfg::kSearchAccDps2);
    aimAtSearchEnd();
}

// Players at deg. The goal goes straight there, except right after a search:
// then it eases over, because the players can be far from where the pan is.
void StateMachine::aimAt(float deg) {
    if (state_ == State::Search) {
        catchingUp_ = true;
        easer_.setCaps(cfg::kCatchUpDps, cfg::kCatchUpAccDps2);
    }
    enter(State::Tracking);
    if (catchingUp_) {
        easer_.setTarget(std::clamp(deg, -cfg::kLimitDeg, cfg::kLimitDeg));
    } else {
        setGoal(deg);
    }
}

void StateMachine::heardFromLaptop(uint32_t nowMs) {
    lastMsgMs_ = nowMs;
    if (state_ == State::LinkLost) {
        enter(State::Waiting);
        waitTimed_ = false;
    }
}

void StateMachine::onAngle(float offsetDeg, float currentDeg, uint32_t nowMs) {
    heardFromLaptop(nowMs);
    if (!std::isfinite(offsetDeg) || !std::isfinite(currentDeg)) return;
    // The offset is stale by the time it arrives, so only apply part of it.
    // Small offsets are jitter near the center: keep the old goal.
    if (std::fabs(offsetDeg) >= cfg::kDeadbandDeg) {
        searchRight_ = offsetDeg > 0.f;
        aimAt(currentDeg + cfg::kRelGain * offsetDeg);
    } else {
        aimAt(goal_);
    }
}

void StateMachine::onTarget(float yawDeg, uint32_t nowMs) {
    heardFromLaptop(nowMs);
    if (!std::isfinite(yawDeg)) return;
    if (yawDeg != goal_) searchRight_ = yawDeg > goal_;
    aimAt(yawDeg);
}

void StateMachine::onNone(uint32_t nowMs) {
    heardFromLaptop(nowMs);
    if (state_ == State::Tracking) {
        enter(State::Lost);
        lostSinceMs_ = nowMs;
    } else if (state_ == State::Waiting && !waitTimed_) {
        waitTimed_ = true;
        lostSinceMs_ = nowMs;
    }
    // After the first "none" the timer keeps running. Search keeps panning.
}

void StateMachine::tick(float currentDeg, float dt, uint32_t nowMs) {
    // Unsigned subtraction, so this still works when the ms counter wraps.
    if (state_ != State::LinkLost && nowMs - lastMsgMs_ > cfg::kLinkTimeoutMs) {
        enter(State::LinkLost);
        catchingUp_ = false;
        setGoal(currentDeg);  // hold still where the camera is
        return;
    }
    switch (state_) {
        case State::Waiting:
            // Already 0 in normal use. After a link loss the goal may be off
            // center, so ease back instead of jumping there at full servo speed.
            driftToCenter(dt);
            // The laptop sees nobody: go look. The drift is done well before this.
            if (waitTimed_ && nowMs - lostSinceMs_ >= cfg::kLostToSearchMs) startSearch();
            break;
        case State::Search:
            setGoal(easer_.step(dt));
            if (easer_.position() == easer_.target()) {  // at an end: turn around
                searchRight_ = !searchRight_;
                aimAtSearchEnd();
            }
            break;
        case State::Lost:
            if (nowMs - lostSinceMs_ >= cfg::kLostToSearchMs) {
                startSearch();
                break;
            }
            [[fallthrough]];  // finish catching up if they vanished on the way
        case State::Tracking:
            if (catchingUp_) {
                setGoal(easer_.step(dt));
                if (std::fabs(easer_.target() - goal_) < cfg::kDeadbandDeg) {
                    catchingUp_ = false;
                    setGoal(easer_.target());
                }
            }
            break;
        case State::LinkLost:
            break;
    }
}

}  // namespace fb
