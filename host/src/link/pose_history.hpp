// Recent camera yaw from the Pico's pose lines, in laptop time.
// Only used in absolute mode.
#pragma once

#include "core/types.hpp"

#include <deque>
#include <mutex>
#include <optional>

namespace fb {

class PoseHistory {
public:
    // picoUs is the Pico's timestamp, hostRxUs is when the laptop read the line.
    // The Pico to laptop clock offset is the smallest (hostRxUs - picoUs) seen
    // recently: the line with the least USB delay.
    void add(uint32_t picoUs, TimeUs hostRxUs, float yawDeg);

    // Yaw at a laptop time, interpolated. Empty if outside the stored window.
    std::optional<float> yawAt(TimeUs hostUs) const;

private:
    struct Sample {
        TimeUs hostUs;
        float yawDeg;
    };

    mutable std::mutex mutex_;
    std::deque<Sample> samples_;
    std::deque<TimeUs> offsets_;  // recent (hostRxUs - picoUs), to find the minimum
    static constexpr size_t kMaxSamples = 300;  // 3 s at 100 Hz
};

}  // namespace fb
