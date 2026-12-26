#include "aim/aim.hpp"

namespace fb {

Target computeTarget(const std::vector<Track>& tracks, cv::Size frame, TimeUs captureUs,
                     const AimConfig& cfg) {
    Target target;
    target.captureUs = captureUs;

    float sumX = 0.f;
    int count = 0;
    for (const auto& t : tracks) {
        if (!t.isPlayer || t.id < 0 || t.missed > 0) continue;
        sumX += t.box.x + t.box.width / 2;
        ++count;
    }
    if (count == 0 || frame.width <= 0) return target;

    const float width = static_cast<float>(frame.width);
    target.hasPlayers = true;
    target.xPx = sumX / count;
    target.offsetDeg = (target.xPx - width / 2) / width * cfg.hfovDeg;
    return target;
}

}  // namespace fb
