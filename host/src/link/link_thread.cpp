#include "link/link_thread.hpp"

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
    std::lock_guard<std::mutex> lock(mutex_);
    return status_;
}

void LinkThread::setStatus(const std::string& status) {
    std::lock_guard<std::mutex> lock(mutex_);
    status_ = status;
}

void LinkThread::turn(float deg) {
    std::lock_guard<std::mutex> lock(mutex_);
    turnDeg_ += deg;
}

void LinkThread::setLimits(float leftDeg, float rightDeg) {
    std::lock_guard<std::mutex> lock(mutex_);
    limits_ = {leftDeg, rightDeg};
    limitsSentUs_ = 0;
}

void LinkThread::clearLimits() {
    std::lock_guard<std::mutex> lock(mutex_);
    limits_.reset();
    limitsSentUs_ = 0;
}

std::optional<float> LinkThread::mountDeg() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return mountDeg_;
}

bool LinkThread::send(const proto::Message& msg) {
    char buf[proto::kMaxLine + 2];
    if (proto::format(msg, buf, sizeof(buf)) <= 0) return true;  // nothing worth sending
    if (port_.writeLine(buf)) return true;
    port_.close();
    return false;
}

// The limits go out again every second. The Pico forgets them if it restarts,
// and it may still have old ones if only the app was restarted.
bool LinkThread::sendControls() {
    float turnDeg = 0.f;
    std::optional<proto::Message> limits;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        std::swap(turnDeg, turnDeg_);
        if (nowUs() - limitsSentUs_ > 1000000) {
            limits = limits_ ? proto::makeLimits(limits_->first, limits_->second)
                             : proto::makeLimitsOff();
            limitsSentUs_ = nowUs();
        }
    }
    if (limits && !send(*limits)) return false;
    return turnDeg == 0.f || send(proto::makeTurn(turnDeg));
}

void LinkThread::run() {
    while (running_) {
        if (!port_.isOpen()) {
            {
                std::lock_guard<std::mutex> lock(mutex_);
                status_ = kNotConnected;
                mountDeg_.reset();
            }
            if (!port_.open(portPath_)) {
                // Retry every second, in small sleeps so stop() does not have to wait.
                for (int i = 0; i < 20 && running_; ++i) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(50));
                }
                continue;
            }
            std::lock_guard<std::mutex> lock(mutex_);
            status_ = "connected";
            turnDeg_ = 0.f;  // presses from before the Pico was there
            limitsSentUs_ = 0;
        }

        // Short waits on both, so neither reading nor sending holds up the other.
        // A target waits 1 ms at most, and a line from the Pico 10 ms.
        std::string line;
        while (port_.readLine(line, 1)) handleLine(line);
        // Read before the controls go out, so limits set just before start arrive first.
        const bool started = following_;
        if (!sendControls()) continue;

        Target t;
        if (!targets_.waitNew(t, 10)) continue;

        proto::Message msg;
        const bool following = started && following_;  // stop counts at once
        if (!following) {
            msg = proto::makeStop();  // every frame, so the Pico knows the link is alive
        } else if (!t.hasPlayers) {
            msg = proto::makeNone();
        } else if (mode_ == AimMode::Relative) {
            msg = proto::makeAngle(t.offsetDeg);
        } else {
            auto yaw = poses_.yawAt(t.captureUs);
            if (!yaw) continue;  // no pose for that time yet
            msg = proto::makeTarget(*yaw + t.offsetDeg);
        }

        if (send(msg) && following) latency_.add(nowUs() - t.captureUs);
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
        case proto::Type::At: {
            std::lock_guard<std::mutex> lock(mutex_);
            mountDeg_ = m.value;
            break;
        }
        case proto::Type::Pose:
            if (mode_ == AimMode::Absolute) poses_.add(m.tUs, nowUs(), m.value);
            break;
        default:
            break;  // ignore anything else
    }
}

}  // namespace fb
