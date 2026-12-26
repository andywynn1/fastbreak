#include "aim/aim.hpp"

#include "track/camera_motion.hpp"

#include <algorithm>
#include <cmath>

namespace fb {

namespace {

bool counts(const Track& t) { return t.isPlayer && t.id > 0 && t.missed == 0; }

float offsetDeg(float x, float width, const AimConfig& cfg) {
    return (x - width / 2) / width * cfg.hfovDeg;
}

}  // namespace

Target computeTarget(const std::vector<Track>& tracks, cv::Size frame, TimeUs captureUs,
                     const AimConfig& cfg) {
    Target target;
    target.captureUs = captureUs;

    float sumX = 0.f;
    int count = 0;
    for (const auto& t : tracks) {
        if (!counts(t)) continue;
        sumX += t.box.x + t.box.width / 2;
        ++count;
    }
    if (count == 0 || frame.width <= 0) return target;

    const float width = static_cast<float>(frame.width);
    target.hasPlayers = true;
    target.xPx = sumX / count;
    target.averageXPx = target.xPx;
    target.offsetDeg = offsetDeg(target.xPx, width, cfg);
    return target;
}

Target Aimer::update(const std::vector<Track>& tracks, cv::Size frame, TimeUs captureUs,
                     const cv::Matx33d& motion) {
    Target target = computeTarget(tracks, frame, captureUs, cfg_);
    const float dt = static_cast<float>(captureUs - lastUs_) / 1e6f;
    lastUs_ = captureUs;
    if (active_) last_ = movePoint(motion, last_);
    if (!target.hasPlayers) return target;

    std::vector<int> ids;
    for (const auto& t : tracks) {
        if (counts(t)) ids.push_back(t.id);
    }
    std::sort(ids.begin(), ids.end());

    if (!active_ || captureUs - lastSeenUs_ > static_cast<TimeUs>(cfg_.forgetS * 1e6f)) {
        ease_ = 0.f;
    } else if (ids != ids_) {
        ease_ = last_.x - target.xPx;  // carry on from where the aim was
    }
    if (dt > 0.f) ease_ *= std::exp(-dt / cfg_.easeS);

    const float width = static_cast<float>(frame.width);
    target.xPx = std::clamp(target.averageXPx + ease_, 0.f, width);
    target.offsetDeg = offsetDeg(target.xPx, width, cfg_);

    ids_ = std::move(ids);
    last_ = {target.xPx, frame.height / 2.f};
    lastSeenUs_ = captureUs;
    active_ = true;
    return target;
}

}  // namespace fb
