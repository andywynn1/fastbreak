// One-slot mailbox between threads. put() overwrites the old value, so the
// reader always gets the newest one and stale values never pile up.
#pragma once

#include <chrono>
#include <condition_variable>
#include <mutex>

namespace fb {

template <typename T>
class LatestValue {
public:
    void put(T value) {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            value_ = std::move(value);
            fresh_ = true;
        }
        cv_.notify_one();
    }

    // Waits up to timeoutMs for a value not yet taken. Returns false on timeout.
    bool waitNew(T& out, int timeoutMs) {
        std::unique_lock<std::mutex> lock(mutex_);
        if (!cv_.wait_for(lock, std::chrono::milliseconds(timeoutMs),
                          [this] { return fresh_ || closed_; })) {
            return false;
        }
        if (!fresh_) return false;  // closed with nothing new
        out = std::move(value_);
        fresh_ = false;
        return true;
    }

    // Wakes any waiter, used at shutdown.
    void close() {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            closed_ = true;
        }
        cv_.notify_all();
    }

private:
    std::mutex mutex_;
    std::condition_variable cv_;
    T value_{};
    bool fresh_ = false;
    bool closed_ = false;
};

}  // namespace fb
