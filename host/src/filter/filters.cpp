#include "filter/filters.hpp"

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
        out.push_back(d);
    }
    return out;
}

void markPlayers(std::vector<Track>& tracks, const FilterConfig& cfg) {
    // TODO:
    // 1. Movement: once age >= travelWindow, isPlayer = travelPx >= minTravelPx.
    // 2. Outliers: mean and std dev of player center x. Mark tracks more than
    //    outlierSigma std devs from the mean as not players. Skip with < 3 players.
    (void)cfg;
    for (auto& t : tracks) t.isPlayer = true;
}

}  // namespace fb
