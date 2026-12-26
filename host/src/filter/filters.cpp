#include "filter/filters.hpp"

#include <algorithm>
#include <cmath>

namespace fb {

std::vector<Detection> filterDetections(const std::vector<Detection>& in,
                                        const FilterConfig& cfg, cv::Size frame) {
    std::vector<Detection> out;
    out.reserve(in.size());
    const float h = static_cast<float>(frame.height);
    for (const auto& d : in) {
        const float frac = d.box.height / h;
        if (d.score < cfg.minScore) continue;
        if (frac < cfg.minHeightFrac || frac > cfg.maxHeightFrac) continue;
        const float feet = (d.box.y + d.box.height) / h;
        if (feet < cfg.floorLineFrac) continue;
        out.push_back(d);
    }
    return out;
}

namespace {

float median(std::vector<float> v) {
    std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end());
    return v[v.size() / 2];
}

float centerX(const Track& t) { return t.box.x + t.box.width / 2; }

}  // namespace

void markPlayers(std::vector<Track>& tracks, const FilterConfig& cfg, cv::Size frame) {
    std::vector<Track*> seen;
    for (auto& t : tracks) {
        t.isPlayer = t.id > 0;
        if (t.isPlayer && t.missed == 0) seen.push_back(&t);
    }

    // 1. Movement.
    auto stands = [&](const Track* t) { return t->age >= cfg.judgeAge && t->travel < cfg.minTravel; };
    const int still = static_cast<int>(std::count_if(seen.begin(), seen.end(), stands));
    const int all = static_cast<int>(seen.size());
    // Many people standing means play has stopped, like at a free throw. Keep everyone.
    if (all - still >= cfg.minPlayers && still * 3 < all) {
        for (Track* t : seen) t->isPlayer = !stands(t);
        seen.erase(std::remove_if(seen.begin(), seen.end(), stands), seen.end());
    }

    // 2. Distance from the group. The median and the median distance ignore one far
    // person, where a mean and std dev would be pulled toward them.
    if (static_cast<int>(seen.size()) <= cfg.minPlayers) return;
    std::vector<float> x, dist;
    for (const Track* t : seen) x.push_back(centerX(*t));
    const float mid = median(x);
    for (float v : x) dist.push_back(std::fabs(v - mid));
    const float stdDev = 1.4826f * median(dist);  // same as the std dev for a normal spread
    const float limit = std::max(cfg.outlierSigma * stdDev, cfg.minGroupFrac * frame.width);
    for (Track* t : seen) {
        if (std::fabs(centerX(*t) - mid) > limit) t->isPlayer = false;
    }
}

}  // namespace fb
