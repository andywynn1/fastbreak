// Checks firmware/src/app/state_machine.cpp on the laptop, no Pico needed.
// Run with: ctest --test-dir build --output-on-failure
#include "app/state_machine.hpp"
#include "config.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <deque>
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

using fb::MotionProfile;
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
    CHECK(std::strcmp(fb::stateName(State::Search), "search") == 0);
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

// Brings sm to the start of Search with the goal held at deg.
static uint32_t startSearch(StateMachine& sm, float deg) {
    uint32_t now = 0;
    sm.onTarget(deg, now);
    now += kStepMs;
    sm.onNone(now);
    now = runNone(sm, now, cfg::kLostToSearchMs);
    CHECK(sm.state() == State::Search);
    return now;
}

static void lostThenSearch() {
    StateMachine sm;
    uint32_t now = 0;
    sm.onTarget(30.f, now);
    sm.changed();

    now += kStepMs;
    sm.onNone(now);
    CHECK(sm.state() == State::Lost);
    CHECK(sm.changed());
    CHECK(near(sm.goalDeg(), 30.f));  // Lost holds the last angle

    // More "none" lines do not restart the timer.
    now = runNone(sm, now, cfg::kLostToSearchMs - kStepMs);
    CHECK(sm.state() == State::Lost);
    CHECK(near(sm.goalDeg(), 30.f));
    now = runNone(sm, now, kStepMs);
    CHECK(sm.state() == State::Search);
    CHECK(sm.changed());

    // Keeps searching for as long as nobody shows up. One status, not many.
    runNone(sm, now, 60000);
    CHECK(sm.state() == State::Search);
    CHECK(!sm.changed());
}

static void searchFromWaiting() {
    // Startup with the laptop connected and nobody in view.
    StateMachine sm;
    uint32_t now = runNone(sm, 0, cfg::kLostToSearchMs);
    CHECK(sm.state() == State::Waiting);
    CHECK(sm.goalDeg() == 0.f);
    now = runNone(sm, now, 1000);
    CHECK(sm.state() == State::Search);
    CHECK(sm.goalDeg() > 5.f);

    // USB drops during the search: hold still for as long as it is down.
    now = run(sm, now, cfg::kLinkTimeoutMs + 20000, 70.f);
    CHECK(sm.state() == State::LinkLost);
    CHECK(near(sm.goalDeg(), 70.f));

    // Back, still nobody: center first, a fresh 5 s, then search from rest.
    now = runNone(sm, now, cfg::kLostToSearchMs - 100);
    CHECK(sm.state() == State::Waiting);
    CHECK(sm.goalDeg() == 0.f);
    now = runNone(sm, now, 200);
    CHECK(sm.state() == State::Search);
    CHECK(std::fabs(sm.goalDeg()) < 1.f);

    // Someone shows up while waiting: track right away.
    StateMachine sm2;
    now = runNone(sm2, 0, 1000);
    sm2.onTarget(10.f, now);
    CHECK(sm2.state() == State::Tracking);

    // No laptop at all: never searches.
    StateMachine sm3;
    run(sm3, 0, 20000);
    CHECK(sm3.state() == State::LinkLost);
    CHECK(sm3.goalDeg() == 0.f);
}

struct Sweep {
    float lo = 1e9f, hi = -1e9f, maxVel = 0.f, maxAcc = 0.f;
    int turns = 0;
};

// Records two minutes of searching: ends, speed, acceleration and turns.
static Sweep recordSearch(StateMachine& sm, uint32_t now) {
    Sweep s;
    float pos = sm.goalDeg(), vel = 0.f, dir = 0.f;
    for (int i = 0; i < 120 * cfg::kLoopHz; ++i) {
        now = runNone(sm, now, kStepMs);
        const float v = (sm.goalDeg() - pos) / kDt;
        s.maxVel = std::fmax(s.maxVel, std::fabs(v));
        if (i > 0) s.maxAcc = std::fmax(s.maxAcc, std::fabs(v - vel) / kDt);  // may start mid-pan
        if (std::fabs(v) > 1.f) {
            if (v * dir < 0.f) ++s.turns;
            dir = v;
        }
        pos = sm.goalDeg();
        vel = v;
        // The ends once it is inside the range.
        if (s.turns > 0) {
            s.lo = std::fmin(s.lo, pos);
            s.hi = std::fmax(s.hi, pos);
        }
    }
    return s;
}

static void searchSweep() {
    // From the middle, from an end, and from outside the range.
    for (float start : {0.f, 30.f, cfg::kSearchMaxDeg, -78.f, 80.f}) {
        StateMachine sm;
        const uint32_t now = startSearch(sm, start);
        const Sweep s = recordSearch(sm, now);
        CHECK(near(s.lo, cfg::kSearchMinDeg) || start < cfg::kSearchMinDeg);
        CHECK(near(s.hi, cfg::kSearchMaxDeg) || start > cfg::kSearchMaxDeg);
        CHECK(s.turns >= 15);
        CHECK(s.maxVel < cfg::kSearchDps * 1.01f);
        // Float rounding in goal positions adds a little noise here.
        CHECK(s.maxAcc < cfg::kSearchAccDps2 * 1.1f);
    }
}

static void searchStartsTowardPlayers() {
    // They ran off the left side: look left first, even from right of center.
    StateMachine sm;
    sm.onTarget(20.f, 0);
    sm.onAngle(-30.f, 20.f, 5);
    const float held = sm.goalDeg();
    sm.onNone(10);
    uint32_t now = runNone(sm, 10, cfg::kLostToSearchMs + 1000);
    CHECK(sm.state() == State::Search);
    CHECK(sm.goalDeg() < held - 5.f);

    StateMachine sm2;
    now = startSearch(sm2, 20.f);  // last moved right
    runNone(sm2, now, 1000);
    CHECK(sm2.goalDeg() > 25.f);
}

static void searchRange() {
    // New ends in the wrong order, one past the limit, set in the middle of a search.
    StateMachine sm;
    uint32_t now = startSearch(sm, 10.f);
    sm.setSearchRange(200.f, -15.f);
    now = runNone(sm, now, 20000);  // let it get inside the new range
    Sweep s = recordSearch(sm, now);
    CHECK(near(s.lo, -15.f));
    CHECK(near(s.hi, cfg::kLimitDeg));
    CHECK(s.maxAcc < cfg::kSearchAccDps2 * 1.1f);

    // A bad number keeps the old range.
    sm.setSearchRange(std::numeric_limits<float>::quiet_NaN(), 5.f);
    s = recordSearch(sm, now);
    CHECK(near(s.lo, -15.f));

    // Both ends the same: go there and stay.
    StateMachine sm2;
    now = startSearch(sm2, 0.f);
    sm2.setSearchRange(12.f, 12.f);
    runNone(sm2, now, 5000);
    CHECK(near(sm2.goalDeg(), 12.f));
}

static void stopAndTurn() {
    StateMachine sm;
    sm.onStop(0);
    CHECK(sm.state() == State::Stopped);
    CHECK(std::strcmp(fb::stateName(sm.state()), "stopped") == 0);
    uint32_t now = 0;
    auto stopped = [&](uint32_t ms) {
        for (uint32_t t = 0; t < ms; t += kStepMs) {
            now += kStepMs;
            sm.onStop(now);
            sm.tick(0.f, kDt, now);
        }
    };
    stopped(20000);
    CHECK(sm.state() == State::Stopped && near(sm.goalDeg(), 0.f));  // no search, no drift
    sm.onTurn(-5.f, now);
    sm.onTurn(-5.f, now);
    stopped(1000);
    CHECK(near(sm.goalDeg(), -10.f));
    sm.onTurn(-500.f, now);
    stopped(5000);
    CHECK(near(sm.goalDeg(), -cfg::kLimitDeg));
    sm.onTurn(std::numeric_limits<float>::quiet_NaN(), now);
    stopped(100);
    CHECK(near(sm.goalDeg(), -cfg::kLimitDeg));

    // Started with nobody in view: hold, then search. Turning does nothing now.
    sm.onNone(now);
    CHECK(sm.state() == State::Lost);
    sm.onTurn(20.f, now);
    CHECK(near(sm.goalDeg(), -cfg::kLimitDeg));
    now = runNone(sm, now, cfg::kLostToSearchMs + 10);
    CHECK(sm.state() == State::Search);

    // The app goes away while stopped, then comes back still stopped.
    StateMachine sm2;
    sm2.onStop(0);
    run(sm2, 0, cfg::kLinkTimeoutMs + 10, 12.f);
    CHECK(sm2.state() == State::LinkLost);
    sm2.onStop(1000);
    CHECK(sm2.state() == State::Stopped && near(sm2.goalDeg(), 12.f));
}

static void userLimits() {
    StateMachine sm;
    sm.setLimits(40.f, -20.f);  // any order
    sm.onTarget(70.f, 0);
    CHECK(near(sm.goalDeg(), 40.f));
    sm.onTarget(-70.f, 5);
    CHECK(near(sm.goalDeg(), -20.f));
    sm.setLimits(std::numeric_limits<float>::quiet_NaN(), 0.f);  // ignored
    sm.onTarget(70.f, 10);
    CHECK(near(sm.goalDeg(), 40.f));

    // Ends that leave the center out: Waiting goes to the nearer end.
    StateMachine sm2;
    sm2.setLimits(20.f, 60.f);
    uint32_t now = runNone(sm2, 0, 3000);
    CHECK(sm2.state() == State::Waiting && near(sm2.goalDeg(), 20.f));
    now = runNone(sm2, now, 20000);
    const Sweep s = recordSearch(sm2, now);
    CHECK(near(s.lo, 20.f) && near(s.hi, 60.f));

    // Tighter ends in the middle of a game: ease in, no jump.
    StateMachine sm3;
    sm3.onTarget(70.f, 0);
    sm3.setLimits(-30.f, 30.f);
    now = 0;
    float last = sm3.goalDeg(), biggest = 0.f;
    for (int i = 0; i < 3 * cfg::kLoopHz; ++i) {
        now += kStepMs;
        sm3.onTarget(70.f, now);
        sm3.tick(0.f, kDt, now);
        biggest = std::fmax(biggest, std::fabs(sm3.goalDeg() - last));
        last = sm3.goalDeg();
    }
    CHECK(near(last, 30.f));
    CHECK(biggest < cfg::kDeadbandDeg + 0.1f);  // the last degree goes in one step

    sm3.clearLimits();
    sm3.onTarget(70.f, now);
    CHECK(near(sm3.goalDeg(), 70.f));
}

static void reacquire() {
    // Lost -> Tracking.
    StateMachine sm;
    sm.onTarget(30.f, 0);
    sm.onNone(5);
    sm.onAngle(4.f, 30.f, 10);
    CHECK(sm.state() == State::Tracking);
    CHECK(near(sm.goalDeg(), 30.f + cfg::kRelGain * 4.f));

    // Search -> Tracking eases over from wherever the pan had got to.
    StateMachine sm2;
    uint32_t now = startSearch(sm2, 40.f);
    now = runNone(sm2, now, 500);
    const float at = sm2.goalDeg();
    sm2.onTarget(-5.f, now + 1);
    CHECK(sm2.state() == State::Tracking);
    CHECK(near(sm2.goalDeg(), at));  // no jump
    sm2.tick(at, kDt, now + kStepMs);
    CHECK(std::fabs(sm2.goalDeg() - at) < 0.2f);
    for (int i = 0; i < 2 * cfg::kLoopHz; ++i) {
        now += kStepMs;
        sm2.onTarget(-5.f, now);
        sm2.tick(0.f, kDt, now);
    }
    CHECK(near(sm2.goalDeg(), -5.f));
    // Once caught up, tracking is direct again.
    sm2.onTarget(15.f, now);
    CHECK(near(sm2.goalDeg(), 15.f));

    // Gone again on the way there: finish the move, then hold.
    StateMachine sm3;
    now = startSearch(sm3, 40.f);
    sm3.onTarget(-5.f, now);
    sm3.onNone(now);
    CHECK(sm3.state() == State::Lost);
    runNone(sm3, now, 3000);
    CHECK(sm3.state() == State::Lost);
    CHECK(near(sm3.goalDeg(), -5.f));
}

// The whole loop on a pretend mount: a laggy servo, a 78 degree camera at 30 fps
// and a laptop that answers 60 ms late. Above 30 deg/s the picture is too blurry
// to see anyone, which is harsher than measured on footage. One player stands at playerDeg, or runs.
// The servo numbers are guesses until the real mount is measured.
struct SimResult {
    float foundS = -1.f;
    float finalError = 0.f;
    float maxRate = 0.f;       // camera speed from found to settled
    float maxOvershoot = 0.f;  // how far past the player it swings
    float searchHi = -1e9f, searchLo = 1e9f;
};

static SimResult simulate(float playerDeg, float playerDps, bool useProfile, float startDeg) {
    StateMachine sm;
    MotionProfile profile;
    uint32_t now = startSearch(sm, startDeg);
    profile.reset(startDeg);
    float yaw = startDeg, rate = 0.f, held = startDeg;
    struct Msg { uint32_t dueMs; bool seen; float offset; };
    std::deque<Msg> inFlight;
    SimResult r;
    float side = 0.f;
    for (int i = 0; i < 40 * cfg::kLoopHz; ++i) {
        now += kStepMs;
        const float offset = playerDeg - yaw;
        if (i % (cfg::kLoopHz / 30) == 0) {
            inFlight.push_back({now + 60, std::fabs(offset) < 37.f && std::fabs(rate) < 30.f, offset});
        }
        while (!inFlight.empty() && inFlight.front().dueMs <= now) {
            const Msg m = inFlight.front();
            inFlight.pop_front();
            if (m.seen) sm.onAngle(m.offset, yaw, now);
            else sm.onNone(now);
        }
        sm.tick(yaw, kDt, now);

        float cmd = sm.goalDeg();
        if (useProfile) {
            profile.setTarget(cmd);
            cmd = profile.step(kDt);
        }
        if (i % (cfg::kLoopHz / 50) == 0) held = cmd;  // 50 Hz PWM
        // Springy servo, 0.25 deg deadband, 300 deg/s at most.
        const float h = kDt / 10.f;
        for (int k = 0; k < 10; ++k) {
            float err = held - yaw;
            if (std::fabs(err) < 0.25f) err = 0.f;
            rate = std::clamp(rate + (225.f * err - 2.f * 0.6f * 15.f * rate) * h, -300.f, 300.f);
            yaw += rate * h;
        }

        if (r.foundS < 0.f) {
            r.searchHi = std::fmax(r.searchHi, sm.goalDeg());
            r.searchLo = std::fmin(r.searchLo, sm.goalDeg());
            if (sm.state() == State::Tracking) {
                r.foundS = i * kDt;
                side = playerDeg > yaw ? 1.f : -1.f;
            }
        } else {
            playerDeg = std::clamp(playerDeg + playerDps * kDt, -70.f, 70.f);
            r.maxRate = std::fmax(r.maxRate, std::fabs(rate));
            r.maxOvershoot = std::fmax(r.maxOvershoot, side * (yaw - playerDeg));
        }
    }
    CHECK(sm.state() == State::Tracking);
    r.finalError = std::fabs(playerDeg - yaw);
    return r;
}

static void findsPlayersOnMount() {
    for (bool useProfile : {false, true}) {
        SimResult worst;
        for (float start : {-70.f, 0.f, 55.f}) {
            for (float player : {-75.f, -45.f, 45.f, 75.f}) {
                if (std::fabs(player - start) < 40.f) continue;  // already in view
                for (float dps : {0.f, 15.f, -15.f}) {
                    const SimResult r = simulate(player, dps, useProfile, start);
                    CHECK(r.foundS >= 0.f && r.foundS < 15.f);
                    CHECK(r.searchHi <= cfg::kLimitDeg && r.searchLo >= -cfg::kLimitDeg);
                    CHECK(r.finalError < 3.f);
                    CHECK(r.maxRate < 100.f);
                    if (dps == 0.f) CHECK(r.maxOvershoot < 5.f);
                    worst.foundS = std::fmax(worst.foundS, r.foundS);
                    worst.finalError = std::fmax(worst.finalError, r.finalError);
                    worst.maxRate = std::fmax(worst.maxRate, r.maxRate);
                    if (dps == 0.f) worst.maxOvershoot = std::fmax(worst.maxOvershoot, r.maxOvershoot);
                }
            }
        }
        std::printf("search on mount, profile %s, worst: found after %.1f s, top speed %.0f deg/s, "
                    "overshoot %.1f deg, final error %.1f deg\n",
                    useProfile ? "on" : "off", worst.foundS, worst.maxRate, worst.maxOvershoot,
                    worst.finalError);
    }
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

    // Search. Holds where the camera is and stops panning.
    StateMachine r;
    uint32_t now = startSearch(r, 40.f);
    now = runNone(r, now, 500);
    run(r, now, cfg::kLinkTimeoutMs + 3000, 50.f);
    CHECK(r.state() == State::LinkLost);
    CHECK(near(r.goalDeg(), 50.f));

    // While catching up after a search.
    StateMachine c;
    now = startSearch(c, 40.f);
    c.onTarget(-40.f, now);
    run(c, now, cfg::kLinkTimeoutMs + 3000, 25.f);
    CHECK(c.state() == State::LinkLost);
    CHECK(near(c.goalDeg(), 25.f));
    c.onTarget(-10.f, now + cfg::kLinkTimeoutMs + 3010);
    CHECK(near(c.goalDeg(), -10.f));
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
    runNone(sm2, nearEnd, cfg::kLostToSearchMs);
    CHECK(sm2.state() == State::Search);
}

static void zeroDt() {
    // A zero or negative dt must not move the goal.
    StateMachine sm;
    sm.onTarget(30.f, 0);
    sm.onNone(1);
    runNone(sm, 1, cfg::kLostToSearchMs);
    CHECK(sm.state() == State::Search);
    const float g = sm.goalDeg();
    sm.onNone(cfg::kLostToSearchMs + 2);
    sm.tick(0.f, 0.f, cfg::kLostToSearchMs + 2);
    sm.tick(0.f, -1.f, cfg::kLostToSearchMs + 3);
    CHECK(near(sm.goalDeg(), g));
}

int main() {
    names();
    startup();
    relativeAngle();
    absoluteTarget();
    limits();
    badNumbers();
    lostThenSearch();
    searchFromWaiting();
    searchSweep();
    searchStartsTowardPlayers();
    searchRange();
    stopAndTurn();
    userLimits();
    reacquire();
    findsPlayersOnMount();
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
