// The serial thread. Sends one message per new target and reads the Pico's
// status, fault, at and pose lines. Reconnects if the port drops.
#pragma once

#include "config.hpp"
#include "core/latest_value.hpp"
#include "core/stage_timer.hpp"
#include "core/types.hpp"
#include "link/pose_history.hpp"
#include "link/serial_port.hpp"
#include "protocol.hpp"  // shared/protocol.hpp

#include <atomic>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <utility>

namespace fb {

class LinkThread {
public:
    LinkThread(std::string port, AimMode mode, LatestValue<Target>& targets);
    ~LinkThread();

    void start();
    void stop();

    // For the start and stop bar. These can be called from any thread.
    void setFollowing(bool on) { following_ = on; }  // off = tell the mount to hold still
    void turn(float deg);                       // turn by this much, only works while stopped
    void setLimits(float leftDeg, float rightDeg);
    void clearLimits();
    std::optional<float> mountDeg() const;  // where the mount points, empty when not connected

    std::string picoStatus() const;  // last status or fault, for the debug view

    // From the frame coming off the camera to its message being handed to USB.
    const StageTimer& latency() const { return latency_; }
    StageTimer& latency() { return latency_; }
    const PoseHistory& poses() const { return poses_; }

private:
    void run();
    void setStatus(const std::string& status);
    void handleLine(const std::string& line);
    bool send(const proto::Message& msg);  // false = port closed, reconnect
    bool sendControls();                   // turns, and the limits once a second

    std::string portPath_;
    AimMode mode_;
    LatestValue<Target>& targets_;
    SerialPort port_;
    PoseHistory poses_;
    std::thread thread_;
    std::atomic<bool> running_{false};
    std::atomic<bool> following_{true};
    mutable std::mutex mutex_;  // guards the next four
    std::string status_ = kNotConnected;
    std::optional<float> mountDeg_;
    float turnDeg_ = 0.f;  // asked for and not sent yet
    std::optional<std::pair<float, float>> limits_;
    std::atomic<TimeUs> limitsSentUs_{0};  // 0 = send now
    StageTimer latency_;

    static constexpr const char* kNotConnected = "not connected";
};

}  // namespace fb
