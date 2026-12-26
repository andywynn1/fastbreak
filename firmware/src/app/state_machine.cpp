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
        case State::Stopped:  return "stopped";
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

// Moves the goal toward center at kReturnDps and stops exactly there. If the
// user's limits leave center out, it goes to the nearer end instead.
void StateMachine::driftToCenter(float dt) {
    if (dt <= 0.f) return;
    const float step = cfg::kReturnDps * dt;
    const float home = std::clamp(0.f, min_, max_);
    if (std::fabs(goal_ - home) <= step) {
        goal_ = home;
    } else {
        goal_ -= (goal_ > home ? step : -step);
    }
}

void StateMachine::onMessage(const proto::Message& m, float currentDeg, uint32_t nowMs) {
    switch (m.type) {
        case proto::Type::Angle:     onAngle(m.value, currentDeg, nowMs); break;
        case proto::Type::Target:    onTarget(m.value, nowMs); break;
        case proto::Type::None:      onNone(nowMs); break;
        case proto::Type::Stop:      onStop(nowMs); break;
        case proto::Type::Turn:      onTurn(m.value, nowMs); break;
        case proto::Type::Limits:    setLimits(m.value, m.value2); break;
        case proto::Type::LimitsOff: clearLimits(); break;
        default: break;
    }
}

void StateMachine::setLimits(float aDeg, float bDeg) {
    if (!std::isfinite(aDeg) || !std::isfinite(bDeg)) return;
    min_ = std::clamp(std::min(aDeg, bDeg), -cfg::kLimitDeg, cfg::kLimitDeg);
    max_ = std::clamp(std::max(aDeg, bDeg), -cfg::kLimitDeg, cfg::kLimitDeg);
    setSearchRange(min_, max_);
}

void StateMachine::clearLimits() {
    min_ = -cfg::kLimitDeg;
    max_ = cfg::kLimitDeg;
    setSearchRange(cfg::kSearchMinDeg, cfg::kSearchMaxDeg);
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

// Players at deg. The goal goes straight there, except after a search or a stop,
// or from outside the limits: then it eases over, because it can be a long way.
void StateMachine::aimAt(float deg) {
    deg = std::clamp(deg, min_, max_);
    const bool outside = goal_ < min_ || goal_ > max_;
    if (state_ == State::Search || state_ == State::Stopped || (outside && !catchingUp_)) {
        if (state_ != State::Search) easer_.reset(goal_);
        catchingUp_ = true;
        easer_.setCaps(cfg::kCatchUpDps, cfg::kCatchUpAccDps2);
    }
    enter(State::Tracking);
    if (catchingUp_) {
        easer_.setTarget(deg);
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
    if (state_ == State::Tracking || state_ == State::Stopped) {
        enter(State::Lost);
        lostSinceMs_ = nowMs;
    } else if (state_ == State::Waiting && !waitTimed_) {
        waitTimed_ = true;
        lostSinceMs_ = nowMs;
    }
    // After the first "none" the timer keeps running. Search keeps panning.
}

void StateMachine::onStop(uint32_t nowMs) {
    heardFromLaptop(nowMs);
    if (state_ == State::Stopped) return;  // comes every frame while stopped
    enter(State::Stopped);
    catchingUp_ = false;
    easer_.reset(goal_);
    easer_.setTarget(goal_);
    easer_.setCaps(cfg::kTurnDps, cfg::kTurnAccDps2);
}

void StateMachine::onTurn(float deg, uint32_t nowMs) {
    heardFromLaptop(nowMs);
    if (state_ != State::Stopped || !std::isfinite(deg)) return;
    // From the last target, so quick presses add up.
    easer_.setTarget(std::clamp(easer_.target() + deg, -cfg::kLimitDeg, cfg::kLimitDeg));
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
        case State::Stopped:
            setGoal(easer_.step(dt));
            break;
        case State::LinkLost:
            break;
    }
}

}  // namespace fb
