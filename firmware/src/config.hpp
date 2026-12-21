// All firmware tunables in one place. Pins are suggested; Electrical finalizes them.
#pragma once

#include <cstdint>

namespace cfg {

constexpr int kLoopHz = 200;
constexpr float kLimitDeg = 80.f;  // each side of center

// Pins (suggested)
constexpr int kServoPin = 15;
constexpr int kImuSdaPin = 4;
constexpr int kImuSclPin = 5;
constexpr uint8_t kImuAddr = 0x6A;

// Servo, calibrate on the bench
constexpr int kServoCenterUs = 1500;
constexpr float kUsPerDeg = 10.f;

// Relative mode
constexpr float kRelGain = 0.5f;      // share of each offset applied
constexpr float kDeadbandDeg = 1.f;   // ignore offsets smaller than this

// State machine timers
constexpr uint32_t kLostToReturnMs = 5000;
constexpr uint32_t kLinkTimeoutMs = 500;
constexpr float kReturnDps = 20.f;    // drift speed back to center

// Stage 2 motion
constexpr bool kUseMotionProfile = false;  // stage 1 = false
constexpr float kMaxVelDps = 120.f;
constexpr float kMaxAccDps2 = 600.f;
constexpr float kDampGain = 0.04f;    // seconds. Picked in simulation (host/tests), retune on the mount

// Yaw estimator. Noise values are variances per second, so they don't
// change if kLoopHz changes. Tuned in simulation (host/tests), retune on the mount.
constexpr float kServoLagS = 0.15f;   // servo model time constant, measure it
constexpr float kYawQ = 0.02f;        // deg^2/s: how fast the gyro-integrated yaw goes stale
constexpr float kBiasQ = 2e-5f;       // (deg/s)^2/s: how fast the gyro bias wanders
constexpr float kServoR = 25.f;       // deg^2: servo model is rough, about 5 deg std

// Absolute mode
constexpr bool kSendPose = false;     // turn on once the estimator works
constexpr int kPoseHz = 100;

}  // namespace cfg
