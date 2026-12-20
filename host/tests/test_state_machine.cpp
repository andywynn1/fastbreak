// Checks firmware/src/app/state_machine.cpp on the laptop, no Pico needed.
// Run with: ctest --test-dir build --output-on-failure
#include "app/state_machine.hpp"
#include "config.hpp"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>

static int failures = 0;
static int checks = 0;

#define CHECK(cond)                                                     \
    do {                                                                \
        ++checks;                                                       \
        if (!(cond)) {                                                  \
            std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
            ++failures;                                                 \
        }                                                               \
    } while (0)

using fb::State;
using fb::StateMachine;

static bool near(float a, float b) { return std::fabs(a - b) < 1e-3f; }

constexpr float kDt = 1.f / cfg::kLoopHz;
constexpr uint32_t kStepMs = 1000 / cfg::kLoopHz;  // 5 ms

// Runs the control loop for ms milliseconds with no messages.
// Returns the time at the end.
static uint32_t run(StateMachine& sm, uint32_t nowMs, uint32_t ms, float currentDeg = 0.f) {
    for (uint32_t t = 0; t < ms; t += kStepMs) {
        nowMs += kStepMs;
        sm.tick(currentDeg, kDt, nowMs);
    }
    return nowMs;
}

// Same as run(), but the laptop sends "none" every step, so the link stays up.
static uint32_t runNone(StateMachine& sm, uint32_t nowMs, uint32_t ms) {
    for (uint32_t t = 0; t < ms; t += kStepMs) {
        nowMs += kStepMs;
        sm.onNone(nowMs);
        sm.tick(0.f, kDt, nowMs);
    }
    return nowMs;
}

static void names() {
    CHECK(std::strcmp(fb::stateName(State::Waiting), "waiting") == 0);
    CHECK(std::strcmp(fb::stateName(State::Tracking), "tracking") == 0);
    CHECK(std::strcmp(fb::stateName(State::Lost), "lost") == 0);
    CHECK(std::strcmp(fb::stateName(State::Return), "return") == 0);
    CHECK(std::strcmp(fb::stateName(State::LinkLost), "linklost") == 0);
}

static void startup() {
    StateMachine sm;
    CHECK(sm.state() == State::Waiting);
    CHECK(near(sm.goalDeg(), 0.f));
    CHECK(sm.changed());   // first status goes out at boot
    CHECK(!sm.changed());  // only once
}

static void relativeAngle() {
    StateMachine sm;
    sm.changed();
    sm.onAngle(10.f, 5.f, 10);
    CHECK(sm.state() == State::Tracking);
    CHECK(sm.changed());
    CHECK(near(sm.goalDeg(), 5.f + cfg::kRelGain * 10.f));

    // Same state again: no new status.
    sm.onAngle(-20.f, 10.f, 20);
    CHECK(!sm.changed());
    CHECK(near(sm.goalDeg(), 10.f - cfg::kRelGain * 20.f));

    // Inside the deadband: goal stays put.
    const float before = sm.goalDeg();
    sm.onAngle(cfg::kDeadbandDeg * 0.5f, 30.f, 30);
    CHECK(near(sm.goalDeg(), before));
    sm.onAngle(-cfg::kDeadbandDeg * 0.5f, 30.f, 40);
    CHECK(near(sm.goalDeg(), before));
    // Right at the deadband counts.
    sm.onAngle(cfg::kDeadbandDeg, 0.f, 50);
    CHECK(near(sm.goalDeg(), cfg::kRelGain * cfg::kDeadbandDeg));

    // A tiny offset still starts tracking from Waiting.
    StateMachine sm2;
    sm2.onAngle(0.1f, 0.f, 10);
    CHECK(sm2.state() == State::Tracking);
    CHECK(near(sm2.goalDeg(), 0.f));
}

static void absoluteTarget() {
    StateMachine sm;
    sm.onTarget(30.f, 10);
    CHECK(sm.state() == State::Tracking);
    CHECK(near(sm.goalDeg(), 30.f));
    sm.onTarget(-12.5f, 20);
    CHECK(near(sm.goalDeg(), -12.5f));
}

static void limits() {
    StateMachine sm;
    sm.onTarget(200.f, 10);
    CHECK(near(sm.goalDeg(), cfg::kLimitDeg));
    sm.onTarget(-200.f, 20);
    CHECK(near(sm.goalDeg(), -cfg::kLimitDeg));
    sm.onAngle(100.f, 75.f, 30);
    CHECK(near(sm.goalDeg(), cfg::kLimitDeg));
    sm.onAngle(-100.f, -75.f, 40);
    CHECK(near(sm.goalDeg(), -cfg::kLimitDeg));

    // Link lost while the camera reads past the limit: hold at the limit.
    StateMachine sm2;
    run(sm2, 0, cfg::kLinkTimeoutMs + 10, 95.f);
    CHECK(sm2.state() == State::LinkLost);
    CHECK(near(sm2.goalDeg(), cfg::kLimitDeg));
}

static void badNumbers() {
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const float inf = std::numeric_limits<float>::infinity();

    StateMachine sm;
    sm.onTarget(20.f, 10);
    sm.onTarget(nan, 20);
    CHECK(near(sm.goalDeg(), 20.f));
    sm.onAngle(inf, 0.f, 30);
    CHECK(near(sm.goalDeg(), 20.f));
    sm.onAngle(5.f, nan, 40);
    CHECK(near(sm.goalDeg(), 20.f));

    // A bad number in Waiting does not start tracking, but it does keep the link up.
    StateMachine sm2;
    sm2.onTarget(nan, 400);
    CHECK(sm2.state() == State::Waiting);
    sm2.tick(0.f, kDt, 800);  // 400 ms after the message, under the timeout
    CHECK(sm2.state() == State::Waiting);
}

static void lostAndReturn() {
    StateMachine sm;
    uint32_t now = 0;
    sm.onTarget(30.f, now);
    sm.changed();

    now += kStepMs;
    sm.onNone(now);
    CHECK(sm.state() == State::Lost);
    CHECK(sm.changed());
    CHECK(near(sm.goalDeg(), 30.f));  // Lost holds the last angle

    // More "none" lines do not restart the 5 s timer.
    now = runNone(sm, now, cfg::kLostToReturnMs - kStepMs);
    CHECK(sm.state() == State::Lost);
    CHECK(near(sm.goalDeg(), 30.f));
    now = runNone(sm, now, kStepMs);
    CHECK(sm.state() == State::Return);
    CHECK(sm.changed());

    // Return drifts at kReturnDps. Check after 1 s.
    const float start = sm.goalDeg();
    now = runNone(sm, now, 1000);
    CHECK(sm.state() == State::Return);
    CHECK(near(start - sm.goalDeg(), cfg::kReturnDps));

    // It stops exactly at center and goes to Waiting.
    const uint32_t needMs = static_cast<uint32_t>(sm.goalDeg() / cfg::kReturnDps * 1000.f) + 50;
    now = runNone(sm, now, needMs);
    CHECK(sm.state() == State::Waiting);
    CHECK(sm.goalDeg() == 0.f);
    CHECK(sm.changed());

    // "none" in Waiting stays in Waiting.
    runNone(sm, now, 100);
    CHECK(sm.state() == State::Waiting);
    CHECK(!sm.changed());
}

static void returnFromNegativeSide() {
    StateMachine sm;
    uint32_t now = 0;
    sm.onTarget(-10.f, now);
    sm.onNone(++now);
    now = runNone(sm, now, cfg::kLostToReturnMs);
    CHECK(sm.state() == State::Return);
    now = runNone(sm, now, 250);
    CHECK(sm.goalDeg() < 0.f && sm.goalDeg() > -10.f);
    runNone(sm, now, 1000);
    CHECK(sm.state() == State::Waiting);
    CHECK(sm.goalDeg() == 0.f);
}

static void reacquire() {
    // Lost -> Tracking.
    StateMachine sm;
    sm.onTarget(30.f, 0);
    sm.onNone(5);
    sm.onAngle(4.f, 30.f, 10);
    CHECK(sm.state() == State::Tracking);
    CHECK(near(sm.goalDeg(), 30.f + cfg::kRelGain * 4.f));

    // Return -> Tracking, from wherever Return had got to.
    StateMachine sm2;
    uint32_t now = 0;
    sm2.onTarget(40.f, now);
    sm2.onNone(++now);
    now = runNone(sm2, now, cfg::kLostToReturnMs + 500);
    CHECK(sm2.state() == State::Return);
    sm2.onTarget(-5.f, now + 1);
    CHECK(sm2.state() == State::Tracking);
    CHECK(near(sm2.goalDeg(), -5.f));
}

static void linkTimeout() {
    StateMachine sm;
    sm.onTarget(20.f, 1000);
    sm.changed();

    sm.tick(20.f, kDt, 1000 + cfg::kLinkTimeoutMs);  // exactly 0.5 s: still fine
    CHECK(sm.state() == State::Tracking);
    sm.tick(18.f, kDt, 1000 + cfg::kLinkTimeoutMs + 1);
    CHECK(sm.state() == State::LinkLost);
    CHECK(sm.changed());
    CHECK(near(sm.goalDeg(), 18.f));  // holds where the camera is, not the old goal

    // Holds still while the link stays down, even if the camera reading moves.
    run(sm, 1000 + cfg::kLinkTimeoutMs + 1, 2000, -40.f);
    CHECK(sm.state() == State::LinkLost);
    CHECK(near(sm.goalDeg(), 18.f));
    CHECK(!sm.changed());
}

static void linkTimeoutFromEveryState() {
    // Waiting, at boot with no laptop.
    StateMachine w;
    run(w, 0, cfg::kLinkTimeoutMs + kStepMs);
    CHECK(w.state() == State::LinkLost);

    // Lost.
    StateMachine l;
    l.onTarget(10.f, 0);
    l.onNone(1);
    run(l, 1, cfg::kLinkTimeoutMs + kStepMs, 10.f);
    CHECK(l.state() == State::LinkLost);

    // Return.
    StateMachine r;
    uint32_t now = 0;
    r.onTarget(60.f, now);
    r.onNone(++now);
    now = runNone(r, now, cfg::kLostToReturnMs + 100);
    CHECK(r.state() == State::Return);
    run(r, now, cfg::kLinkTimeoutMs + kStepMs, 50.f);
    CHECK(r.state() == State::LinkLost);
    CHECK(near(r.goalDeg(), 50.f));
}

static void linkBack() {
    // "none" brings it back to Waiting, which eases to center at kReturnDps.
    StateMachine sm;
    uint32_t now = run(sm, 0, cfg::kLinkTimeoutMs + kStepMs, 30.f);
    CHECK(sm.state() == State::LinkLost);
    sm.changed();
    sm.onNone(now);
    CHECK(sm.state() == State::Waiting);
    CHECK(sm.changed());
    CHECK(near(sm.goalDeg(), 30.f));  // no jump on the same step
    now = runNone(sm, now, 1000);
    CHECK(sm.state() == State::Waiting);
    CHECK(near(sm.goalDeg(), 30.f - cfg::kReturnDps));
    runNone(sm, now, 2000);
    CHECK(sm.goalDeg() == 0.f);

    // "angle" goes straight to Tracking. One status change, not two.
    StateMachine sm2;
    now = run(sm2, 0, cfg::kLinkTimeoutMs + kStepMs, 30.f);
    sm2.changed();
    sm2.onAngle(10.f, 30.f, now);
    CHECK(sm2.state() == State::Tracking);
    CHECK(sm2.changed());
    CHECK(!sm2.changed());
    CHECK(near(sm2.goalDeg(), 30.f + cfg::kRelGain * 10.f));
}

static void clockWrap() {
    // The Pico ms counter wraps after about 49 days.
    StateMachine sm;
    const uint32_t nearEnd = 0xFFFFFFFFu - 100;
    sm.onTarget(10.f, nearEnd);
    sm.tick(10.f, kDt, nearEnd + 300);  // wraps to a small number
    CHECK(sm.state() == State::Tracking);
    sm.tick(10.f, kDt, nearEnd + cfg::kLinkTimeoutMs + 1);
    CHECK(sm.state() == State::LinkLost);

    StateMachine sm2;
    sm2.onTarget(10.f, nearEnd);
    sm2.onNone(nearEnd);
    runNone(sm2, nearEnd, cfg::kLostToReturnMs);
    CHECK(sm2.state() == State::Return);
}

static void zeroDt() {
    // A zero or negative dt must not move the goal.
    StateMachine sm;
    sm.onTarget(30.f, 0);
    sm.onNone(1);
    runNone(sm, 1, cfg::kLostToReturnMs);
    CHECK(sm.state() == State::Return);
    const float g = sm.goalDeg();
    sm.onNone(cfg::kLostToReturnMs + 2);
    sm.tick(0.f, 0.f, cfg::kLostToReturnMs + 2);
    sm.tick(0.f, -1.f, cfg::kLostToReturnMs + 3);
    CHECK(near(sm.goalDeg(), g));
}

int main() {
    names();
    startup();
    relativeAngle();
    absoluteTarget();
    limits();
    badNumbers();
    lostAndReturn();
    returnFromNegativeSide();
    reacquire();
    linkTimeout();
    linkTimeoutFromEveryState();
    linkBack();
    clockWrap();
    zeroDt();

    if (failures == 0) {
        std::printf("All %d state machine checks passed\n", checks);
        return 0;
    }
    std::printf("%d of %d checks failed\n", failures, checks);
    return 1;
}
