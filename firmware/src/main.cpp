// Fastbreak firmware for the Pico 2.
// Core 0: 200 Hz control loop. Core 1: USB link. See docs/architecture.md.

#include "app/state_machine.hpp"
#include "config.hpp"
#include "ctrl/motion_profile.hpp"
#include "est/yaw_kalman.hpp"
#include "imu/imu.hpp"
#include "link/usb_link.hpp"
#include "servo/servo.hpp"

#include "pico/multicore.h"
#include "pico/stdlib.h"

using namespace fb;

int main() {
    usbLinkInit();
    multicore_launch_core1(usbLinkCore1Main);

    Servo servo;
    servo.init(cfg::kServoPin);

    Imu imu;
    bool imuOk = imu.init() && imu.calibrateBias(300);  // about 1 s, keep the mount still
    if (!imuOk) usbLinkSend(proto::makeFault("imu"));

    YawKalman yaw;
    yaw.reset(0.f, imu.bias());
    ServoModel servoModel;
    MotionProfile profile;
    profile.reset(0.f);
    StateMachine sm;

    constexpr float dt = 1.f / cfg::kLoopHz;
    constexpr uint32_t periodUs = 1000000 / cfg::kLoopHz;
    constexpr int poseEvery = cfg::kLoopHz / cfg::kPoseHz;
    absolute_time_t next = get_absolute_time();
    uint32_t tick = 0;

    for (;;) {
        const uint32_t nowMs = to_ms_since_boot(get_absolute_time());

        // 1. Estimate where the camera points.
        float gyro = 0.f;
        if (imuOk && imu.readGyroZ(gyro)) {
            yaw.predict(gyro, dt);
        } else if (imuOk && imu.faulted()) {
            imuOk = false;
            usbLinkSend(proto::makeFault("imu"));
        }
        yaw.correct(servoModel.step(servo.commanded(), dt));
        const float current = imuOk ? yaw.yaw() : servo.commanded();

        // 2. Handle messages from the laptop.
        proto::Message m;
        while (usbLinkPopCommand(m)) {
            switch (m.type) {
                case proto::Type::Angle:  sm.onAngle(m.value, current, nowMs); break;
                case proto::Type::Target: sm.onTarget(m.value, nowMs); break;
                case proto::Type::None:   sm.onNone(nowMs); break;
                default: break;
            }
        }
        sm.tick(current, dt, nowMs);
        if (sm.changed()) usbLinkSend(proto::makeStatus(stateName(sm.state())));

        // 3. Move the servo.
        if (cfg::kUseMotionProfile) {
            profile.setTarget(sm.goalDeg());
            const float setpoint = profile.step(dt);
            // A dead gyro leaves yaw.rate() stuck at its last value, so stop damping.
            const float measured = imuOk ? yaw.rate() : profile.velocity();
            servo.setAngle(dampedCommand(setpoint, profile.velocity(), measured));
        } else {
            servo.setAngle(sm.goalDeg());  // stage 1: straight to the goal
        }

        // 4. Pose for absolute mode.
        if (cfg::kSendPose && imuOk && tick % poseEvery == 0) {
            usbLinkSend(proto::makePose(yaw.yaw(), time_us_32()));
        }

        ++tick;
        next = delayed_by_us(next, periodUs);
        sleep_until(next);  // fixed schedule, so the loop stays at 200 Hz
    }
}
