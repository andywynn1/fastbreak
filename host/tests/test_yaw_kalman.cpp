// Checks firmware/src/est/yaw_kalman.cpp on the laptop with a simulated mount.
// Run with: ctest --test-dir build --output-on-failure
#include "config.hpp"
#include "est/yaw_kalman.hpp"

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

using fb::ServoModel;
using fb::YawKalman;

constexpr float kDt = 1.f / cfg::kLoopHz;

// Fake mount: a servo that is slower than the model thinks, with a top speed,
// and a gyro with a constant bias and white noise. Fixed seed, so runs repeat.
struct Mount {
    float lagS = 0.25f;       // real servo lag (the model assumes cfg::kServoLagS)
    float maxDps = 300.f;     // MG995 top speed, roughly
    float biasDps = 0.f;      // true gyro bias
    float noiseDps = 0.2f;    // gyro noise, std per sample
    float yaw = 0.f;          // true camera yaw
    float rate = 0.f;         // true yaw rate
    std::mt19937 rng{42};

    float step(float cmdDeg) {  // moves the mount one tick, returns the gyro reading
        rate = (cmdDeg - yaw) / lagS;
        if (rate > maxDps) rate = maxDps;
        if (rate < -maxDps) rate = -maxDps;
        yaw += rate * kDt;
        std::normal_distribution<float> noise(0.f, noiseDps);
        return rate + biasDps + noise(rng);
    }
};

// One control loop tick, wired the same way as main.cpp.
struct Sim {
    Mount mount;
    YawKalman kf;
    ServoModel model;
    float maxErr = 0.f;       // worst |estimate - truth| since the last clear
    float maxModelErr = 0.f;  // worst |servo model - truth|, for comparison

    explicit Sim(float startBias = 0.f) { kf.reset(0.f, startBias); }

    void tick(float cmdDeg) {
        kf.predict(mount.step(cmdDeg), kDt);
        const float m = model.step(cmdDeg, kDt);
        kf.correct(m);
        maxErr = std::fmax(maxErr, std::fabs(kf.yaw() - mount.yaw));
        maxModelErr = std::fmax(maxModelErr, std::fabs(m - mount.yaw));
    }
    void hold(float cmdDeg, float seconds) {
        for (int i = 0; i < static_cast<int>(seconds * cfg::kLoopHz); ++i) tick(cmdDeg);
    }
    void clear() { maxErr = maxModelErr = 0.f; }
};

static void restKnownBias() {
    // Still mount, bias measured right at startup. Yaw must not drift.
    Sim s(0.3f);
    s.mount.biasDps = 0.3f;
    s.hold(0.f, 60.f);
    CHECK(s.maxErr < 0.2f);
    CHECK(std::fabs(s.kf.bias() - 0.3f) < 0.02f);
}

static void restLearnsBias() {
    // Startup calibration missed the bias by 0.5 deg/s. Raw gyro integration
    // would be 30 deg off after a minute. The filter learns the bias instead.
    Sim s(0.f);
    s.mount.biasDps = 0.5f;
    s.hold(0.f, 10.f);
    CHECK(std::fabs(s.kf.bias() - 0.5f) < 0.05f);
    s.hold(0.f, 50.f);
    CHECK(s.maxErr < 0.2f);
    CHECK(std::fabs(s.kf.bias() - 0.5f) < 0.02f);
}

static void panBeatsServoModel() {
    // Swing 40 deg left and right every 2 s. The real servo lags more than the
    // model and has a top speed, so the model alone is off by many degrees.
    // The gyro sees the real motion, so the estimate stays close.
    Sim s(0.f);
    s.mount.biasDps = 0.5f;
    s.hold(0.f, 10.f);  // learn the bias first
    s.clear();
    for (int i = 0; i < 10; ++i) s.hold(i % 2 ? 40.f : -40.f, 2.f);
    CHECK(s.maxModelErr > 10.f);  // the test really is hard for the model
    CHECK(s.maxErr < 3.f);
    CHECK(s.maxErr < 0.25f * s.maxModelErr);
    CHECK(std::fabs(s.kf.bias() - 0.5f) < 0.1f);  // moving doesn't wreck the bias

    s.hold(0.f, 5.f);  // settle back at center
    CHECK(std::fabs(s.kf.yaw() - s.mount.yaw) < 0.2f);
}

static void rateIsGyroMinusBias() {
    YawKalman kf;
    kf.reset(0.f, 1.5f);
    kf.predict(11.5f, kDt);
    CHECK(std::fabs(kf.rate() - 10.f) < 1e-4f);
    CHECK(std::fabs(kf.yaw() - 10.f * kDt) < 1e-4f);
}

static void badInputIgnored() {
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const float inf = std::numeric_limits<float>::infinity();
    YawKalman kf;
    kf.reset(5.f, 0.1f);
    const float var = kf.yawVar();
    kf.predict(nan, kDt);
    kf.predict(inf, kDt);
    kf.predict(10.f, 0.f);
    kf.predict(10.f, -kDt);
    kf.correct(nan);
    CHECK(kf.yaw() == 5.f);
    CHECK(kf.bias() == 0.1f);
    CHECK(kf.yawVar() == var);

    ServoModel m;
    CHECK(m.step(40.f, 0.f) == 0.f);
    CHECK(m.step(40.f, -kDt) == 0.f);
}

static void servoModelSettles() {
    // After 5 time constants the model is within 1% of the command.
    ServoModel m;
    for (int i = 0; i < static_cast<int>(5.f * cfg::kServoLagS * cfg::kLoopHz); ++i) m.step(40.f, kDt);
    CHECK(std::fabs(m.angle() - 40.f) < 0.4f);
    for (int i = 0; i < 2000; ++i) m.step(40.f, kDt);
    CHECK(std::fabs(m.angle() - 40.f) < 1e-3f);
}

static void tenMinutesStable() {
    // Long run of random pans. Numbers stay finite, variances stay positive
    // and bounded, and the bias estimate stays put.
    Sim s(0.f);
    s.mount.biasDps = -0.4f;
    std::mt19937 rng(7);
    std::uniform_real_distribution<float> goal(-cfg::kLimitDeg, cfg::kLimitDeg);
    for (int i = 0; i < 300; ++i) s.hold(goal(rng), 2.f);
    s.hold(0.f, 5.f);
    CHECK(std::isfinite(s.kf.yaw()) && std::isfinite(s.kf.bias()));
    CHECK(s.kf.yawVar() > 0.f && s.kf.yawVar() < 1.f);
    CHECK(s.kf.biasVar() > 0.f && s.kf.biasVar() < 0.01f);
    CHECK(std::fabs(s.kf.bias() + 0.4f) < 0.1f);
    CHECK(std::fabs(s.kf.yaw() - s.mount.yaw) < 0.3f);
}

int main() {
    restKnownBias();
    restLearnsBias();
    panBeatsServoModel();
    rateIsGyroMinusBias();
    badInputIgnored();
    servoModelSettles();
    tenMinutesStable();

    if (failures == 0) {
        std::printf("All %d yaw Kalman checks passed\n", checks);
        return 0;
    }
    std::printf("%d of %d checks failed\n", failures, checks);
    return 1;
}
