// The serial thread. Sends one message per new target and reads the Pico's
// status, fault and pose lines. Reconnects if the port drops.
#pragma once

#include "config.hpp"
#include "core/latest_value.hpp"
#include "core/types.hpp"
#include "link/pose_history.hpp"
#include "link/serial_port.hpp"

#include <atomic>
#include <string>
#include <thread>

namespace fb {

class LinkThread {
public:
    LinkThread(std::string port, AimMode mode, LatestValue<Target>& targets);
    ~LinkThread();

    void start();
    void stop();

    std::string picoStatus() const;  // last status line, for the debug view
    const PoseHistory& poses() const { return poses_; }

private:
    void run();
    void handleLine(const std::string& line);

    std::string portPath_;
    AimMode mode_;
    LatestValue<Target>& targets_;
    SerialPort port_;
    PoseHistory poses_;
    std::thread thread_;
    std::atomic<bool> running_{false};
    mutable std::mutex statusMutex_;
    std::string status_ = "none";
};

}  // namespace fb
