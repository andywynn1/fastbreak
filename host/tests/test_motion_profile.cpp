// Checks firmware/src/ctrl/motion_profile.cpp on the laptop with a simulated servo.
// Run with: ctest --test-dir build --output-on-failure
#include "config.hpp"
#include "ctrl/motion_profile.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <random>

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

using fb::dampedCommand;
using fb::MotionProfile;

constexpr float kDt = 1.f / cfg::kLoopHz;

// Steps a profile and records the worst speed, acceleration and position.
struct Run {
    MotionProfile p;
    float maxVel = 0.f;
    float maxAcc = 0.f;
    float hi = -1e9f;
    float lo = 1e9f;

    void tick() {
        const float before = p.velocity();
        const float pos = p.step(kDt);
        maxVel = std::fmax(maxVel, std::fabs(p.velocity()));
        maxAcc = std::fmax(maxAcc, std::fabs(p.velocity() - before) / kDt);
        hi = std::fmax(hi, pos);
        lo = std::fmin(lo, pos);
    }
    void run(float seconds) {
        for (int i = 0; i < static_cast<int>(seconds * cfg::kLoopHz); ++i) tick();
    }
    bool capsHeld() const {
        return maxVel <= cfg::kMaxVelDps * 1.001f && maxAcc <= cfg::kMaxAccDps2 * 1.01f;
    }
};

static void stopsOnTarget() {
    // Big, small and negative moves all land exactly, inside the caps.
    for (float goal : {80.f, 40.f, 10.f, 1.f, 0.1f, -0.1f, -5.f, -80.f}) {
        Run r;
        r.p.setTarget(goal);
        r.run(3.f);
        CHECK(r.p.position() == goal);
        CHECK(r.p.velocity() == 0.f);
        CHECK(r.capsHeld());
        const float past = goal > 0.f ? r.hi - goal : goal - r.lo;
        CHECK(past < 0.1f);
    }
}

static void moveTimeIsRight() {
    // 40 deg: 0.2 s speeding up, 0.2 s braking, and the other 16 deg at 120 deg/s.
    const float ideal = 40.f / cfg::kMaxVelDps + cfg::kMaxVelDps / cfg::kMaxAccDps2;
    MotionProfile p;
    p.setTarget(40.f);
    int ticks = 0;
    while (p.position() != 40.f && ticks < 1000) { p.step(kDt); ++ticks; }
    CHECK(ticks * kDt > ideal - 0.02f);
    CHECK(ticks * kDt < ideal + 0.05f);
}

static void goalReversesMidMove() {
    // Must brake first, then turn around. No jump in speed.
    Run r;
    r.p.setTarget(60.f);
    r.run(0.3f);
    CHECK(r.p.velocity() > 100.f);
    r.p.setTarget(-60.f);
    r.run(3.f);
    CHECK(r.p.position() == -60.f);
    CHECK(r.capsHeld());
}

static void followsSlowGoalSmoothly() {
    // After a link loss the goal drifts to center at kReturnDps. The planned speed
    // should match it with no wobble.
    Run r;
    r.p.reset(60.f);
    float goal = 60.f, lo = 1e9f, hi = -1e9f;
    for (int i = 0; i < 2 * cfg::kLoopHz; ++i) {
        goal -= cfg::kReturnDps * kDt;
        r.p.setTarget(goal);
        r.tick();
        if (i > cfg::kLoopHz / 2) {
            lo = std::fmin(lo, r.p.velocity());
            hi = std::fmax(hi, r.p.velocity());
        }
    }
    CHECK(hi - lo < 0.5f);
    CHECK(std::fabs(lo + cfg::kReturnDps) < 0.5f);
    CHECK(std::fabs(r.p.position() - goal) < 1.f);
}

static void randomGoalsKeepCaps() {
    // New goal at random times for ten minutes, like a real game.
    std::mt19937 rng(7);
    std::uniform_real_distribution<float> goal(-cfg::kLimitDeg, cfg::kLimitDeg);
    std::uniform_real_distribution<float> wait(0.03f, 1.f);
    Run r;
    for (float t = 0.f; t < 600.f;) {
        const float w = wait(rng);
        r.p.setTarget(goal(rng));
        r.run(w);
        t += w;
    }
    CHECK(r.capsHeld());
    CHECK(std::isfinite(r.p.position()));
    r.p.setTarget(0.f);
    r.run(3.f);
    CHECK(r.p.position() == 0.f);
}

static void badInputIgnored() {
    const float nan = std::numeric_limits<float>::quiet_NaN();
    MotionProfile p;
    p.reset(5.f);
    p.setTarget(nan);
    p.reset(nan);
    CHECK(p.step(kDt) == 5.f);
    p.setTarget(40.f);
    CHECK(p.step(0.f) == 5.f);
    CHECK(p.step(-kDt) == 5.f);
    CHECK(p.step(nan) == 5.f);
    CHECK(p.velocity() == 0.f);
}

static void dampingFormula() {
    CHECK(dampedCommand(10.f, 50.f, 50.f) == 10.f);  // on plan (or gyro dead): no change
    CHECK(dampedCommand(10.f, 50.f, 80.f) < 10.f);   // too fast: back off
    CHECK(dampedCommand(10.f, 50.f, 20.f) > 10.f);   // too slow: push
    CHECK(dampedCommand(10.f, 50.f, std::numeric_limits<float>::quiet_NaN()) == 10.f);
}

// Fake servo and camera: a springy second-order system with a top speed that
// reads a new command every 20 ms (50 Hz PWM) and ignores errors under 0.25 deg.
// These numbers are guesses until the real mount is measured (FW-9).
struct Mount {
    float wn;    // stiffness, rad/s
    float zeta;  // the servo's own damping. Lower = more wobble
    float yaw = 0.f;
    float rate = 0.f;
    float held = 0.f;
    int tick = 0;

    void step(float cmd) {
        if (tick++ % (cfg::kLoopHz / 50) == 0) held = cmd;
        const float h = kDt / 10.f;
        for (int i = 0; i < 10; ++i) {
            float err = held - yaw;
            if (std::fabs(err) < 0.25f) err = 0.f;
            rate += (wn * wn * err - 2.f * zeta * wn * rate) * h;
            rate = std::clamp(rate, -300.f, 300.f);
            yaw += rate * h;
        }
    }
};

enum class Mode { Direct, ProfileOnly, Damped };

static float overshoot(Mode mode, float wn, float zeta) {  // 40 deg move, 4 s
    Mount m{wn, zeta};
    MotionProfile p;
    p.setTarget(40.f);
    std::mt19937 rng{42};
    std::normal_distribution<float> noise(0.f, 0.2f);
    float peak = 0.f;
    for (int i = 0; i < 4 * cfg::kLoopHz; ++i) {
        float cmd = 40.f;
        if (mode != Mode::Direct) cmd = p.step(kDt);
        if (mode == Mode::Damped) cmd = dampedCommand(cmd, p.velocity(), m.rate + noise(rng));
        m.step(cmd);
        peak = std::fmax(peak, m.yaw);
    }
    CHECK(std::fabs(m.yaw - 40.f) < 1.f);  // settled on target
    return peak - 40.f;
}

static void lessOvershootOnMount() {
    for (float zeta : {0.3f, 0.6f}) {
        for (float wn : {12.f, 20.f}) {
            const float direct = overshoot(Mode::Direct, wn, zeta);
            const float profile = overshoot(Mode::ProfileOnly, wn, zeta);
            const float damped = overshoot(Mode::Damped, wn, zeta);
            std::printf("servo wn=%.0f zeta=%.1f overshoot deg: direct %.1f, profile %.1f, damped %.1f\n",
                        wn, zeta, direct, profile, damped);
            CHECK(profile < 0.6f * direct);
            CHECK(damped < 0.6f * profile);
            CHECK(damped < 3.f);
        }
    }
}

int main() {
    stopsOnTarget();
    moveTimeIsRight();
    goalReversesMidMove();
    followsSlowGoalSmoothly();
    randomGoalsKeepCaps();
    badInputIgnored();
    dampingFormula();
    lessOvershootOnMount();

    if (failures == 0) {
        std::printf("All %d motion profile checks passed\n", checks);
        return 0;
    }
    std::printf("%d of %d checks failed\n", failures, checks);
    return 1;
}
