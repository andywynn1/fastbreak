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
        const float feet = (d.box.y + d.box.height) / h;
        if (feet < cfg.floorLineFrac) continue;
        out.push_back(d);
    }
    return out;
}

void assignRoles(std::vector<Track>& tracks, const FilterConfig& cfg, cv::Size frame) {
    for (auto& t : tracks) {
        t.role = Role::Player;
        if (t.refShirt) t.role = Role::Ref;
        else if (t.ageS >= cfg.judgeAgeS && t.travel < cfg.minTravel) t.role = Role::Still;
        else if (t.box.y + t.box.height > cfg.feetCutFrac * frame.height) t.role = Role::Close;
    }
}

}  // namespace fb
