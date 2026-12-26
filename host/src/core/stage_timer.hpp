// Collects how long each stage takes. One window for the once-a-second line, and
// everything since the start for the summary at the end. Safe across threads.
#pragma once

#include "core/types.hpp"

#include <algorithm>
#include <mutex>
#include <vector>

namespace fb {

class StageTimer {
public:
    void add(TimeUs us) {
        std::lock_guard<std::mutex> lock(mutex_);
        windowSum_ += us;
        ++windowCount_;
        all_.push_back(static_cast<float>(us) / 1000.f);
    }

    // Average ms since the last call, then starts a new window. 0 if nothing was added.
    double takeWindowMs() {
        std::lock_guard<std::mutex> lock(mutex_);
        const double ms = windowCount_ ? windowSum_ / 1000.0 / windowCount_ : 0.0;
        windowSum_ = 0;
        windowCount_ = 0;
        return ms;
    }

    struct Summary {
        size_t count = 0;
        double typicalMs = 0.0;  // median
        double slowMs = 0.0;     // 95 out of 100 are faster than this
        double worstMs = 0.0;
    };

    Summary summary() const {
        std::vector<float> v;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            v = all_;
        }
        if (v.empty()) return {};
        std::sort(v.begin(), v.end());
        return {v.size(), v[v.size() / 2], v[v.size() * 95 / 100], v.back()};
    }

private:
    mutable std::mutex mutex_;
    TimeUs windowSum_ = 0;
    int windowCount_ = 0;
    std::vector<float> all_;  // about 0.3 MB per hour
};

}  // namespace fb
