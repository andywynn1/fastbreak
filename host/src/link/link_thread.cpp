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

void LinkThread::setStatus(const std::string& status) {
    std::lock_guard<std::mutex> lock(statusMutex_);
    status_ = status;
}

void LinkThread::run() {
    while (running_) {
        if (!port_.isOpen()) {
            setStatus(kNotConnected);
            if (!port_.open(portPath_)) {
                // Retry every second, in small sleeps so stop() does not have to wait.
                for (int i = 0; i < 20 && running_; ++i) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(50));
                }
                continue;
            }
            setStatus("connected");
        }

        // Short waits on both, so neither reading nor sending holds up the other.
        // A target waits 1 ms at most, and a line from the Pico 10 ms.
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
        if (proto::format(msg, buf, sizeof(buf)) <= 0) continue;
        if (port_.writeLine(buf)) {
            latency_.add(nowUs() - t.captureUs);
        } else {
            port_.close();  // reconnect next loop
        }
    }
    port_.close();
}

void LinkThread::handleLine(const std::string& line) {
    const proto::Message m = proto::parse(line.c_str());
    switch (m.type) {
        case proto::Type::Status:
            setStatus(m.text);
            break;
        case proto::Type::Fault:
            setStatus(std::string("fault ") + m.text);
            break;
        case proto::Type::Pose:
            if (mode_ == AimMode::Absolute) poses_.add(m.tUs, nowUs(), m.value);
            break;
        default:
            break;  // ignore anything else
    }
}

}  // namespace fb
