#include "link/link_thread.hpp"

#include "protocol.hpp"  // shared/protocol.hpp

#include <chrono>

namespace fb {

LinkThread::LinkThread(std::string port, AimMode mode, LatestValue<Target>& targets)
    : portPath_(std::move(port)), mode_(mode), targets_(targets) {}

LinkThread::~LinkThread() { stop(); }

void LinkThread::start() {
    running_ = true;
    thread_ = std::thread(&LinkThread::run, this);
}

void LinkThread::stop() {
    running_ = false;
    targets_.close();
    if (thread_.joinable()) thread_.join();
}

std::string LinkThread::picoStatus() const {
    std::lock_guard<std::mutex> lock(statusMutex_);
    return status_;
}

void LinkThread::run() {
    while (running_) {
        if (!port_.isOpen() && !port_.open(portPath_)) {
            std::this_thread::sleep_for(std::chrono::seconds(1));  // retry every second
            continue;
        }

        // TODO: read lines and wait for targets without one blocking the other.
        // Simple version: short timeouts on both.
        std::string line;
        while (port_.readLine(line, 1)) handleLine(line);

        Target t;
        if (!targets_.waitNew(t, 10)) continue;

        proto::Message msg;
        if (!t.hasPlayers) {
            msg = proto::makeNone();
        } else if (mode_ == AimMode::Relative) {
            msg = proto::makeAngle(t.offsetDeg);
        } else {
            auto yaw = poses_.yawAt(t.captureUs);
            if (!yaw) continue;  // no pose for that time yet
            msg = proto::makeTarget(*yaw + t.offsetDeg);
        }

        char buf[proto::kMaxLine + 2];
        if (proto::format(msg, buf, sizeof(buf)) > 0 && !port_.writeLine(buf)) {
            port_.close();  // reconnect next loop
        }
    }
    port_.close();
}

void LinkThread::handleLine(const std::string& line) {
    const proto::Message m = proto::parse(line.c_str());
    switch (m.type) {
        case proto::Type::Status: {
            std::lock_guard<std::mutex> lock(statusMutex_);
            status_ = m.text;
            break;
        }
        case proto::Type::Fault:
            // TODO: show in the debug view.
            break;
        case proto::Type::Pose:
            if (mode_ == AimMode::Absolute) poses_.add(m.tUs, nowUs(), m.value);
            break;
        default:
            break;  // ignore anything else
    }
}

}  // namespace fb
