#include "link/pose_history.hpp"

#include <algorithm>

namespace fb {

void PoseHistory::add(uint32_t picoUs, TimeUs hostRxUs, float yawDeg) {
    std::lock_guard<std::mutex> lock(mutex_);
    // TODO: handle the Pico's 32-bit microsecond counter wrapping (every ~71 min).
    offsets_.push_back(hostRxUs - static_cast<TimeUs>(picoUs));
    if (offsets_.size() > kMaxSamples) offsets_.pop_front();
    const TimeUs offset = *std::min_element(offsets_.begin(), offsets_.end());

    samples_.push_back({static_cast<TimeUs>(picoUs) + offset, yawDeg});
    if (samples_.size() > kMaxSamples) samples_.pop_front();
}

std::optional<float> PoseHistory::yawAt(TimeUs hostUs) const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (samples_.size() < 2) return std::nullopt;
    if (hostUs < samples_.front().hostUs || hostUs > samples_.back().hostUs) return std::nullopt;

    auto it = std::lower_bound(samples_.begin(), samples_.end(), hostUs,
                               [](const Sample& s, TimeUs t) { return s.hostUs < t; });
    if (it == samples_.begin()) return it->yawDeg;
    const Sample& b = *it;
    const Sample& a = *(it - 1);
    if (b.hostUs == a.hostUs) return b.yawDeg;
    const float k = static_cast<float>(hostUs - a.hostUs) / static_cast<float>(b.hostUs - a.hostUs);
    return a.yawDeg + k * (b.yawDeg - a.yawDeg);
}

}  // namespace fb
