#include "aim/aim.hpp"

#include "track/camera_motion.hpp"

#include <algorithm>
#include <cmath>

namespace fb {

namespace {

bool counts(const Track& t) { return t.role != Role::Ref && t.id > 0 && t.missed == 0; }

float offsetDeg(float x, float width, const AimConfig& cfg) {
    return (x - width / 2) / width * cfg.hfovDeg;
}

}  // namespace

Target computeTarget(const std::vector<Track>& tracks, cv::Size frame, TimeUs captureUs,
                     const AimConfig& cfg) {
    Target target;
    target.captureUs = captureUs;

    float plainSum = 0.f, plainCount = 0.f;
    float sum = 0.f, total = 0.f;
    for (const auto& t : tracks) {
        if (!counts(t)) continue;
        const float x = t.box.x + t.box.width / 2;
        const float speed = std::clamp(t.speedX, -cfg.maxSpeed, cfg.maxSpeed);
        const float base = t.role == Role::Player ? 1.f : cfg.idleWeight;
        const float weight = base + cfg.speedWeight * speed * speed;
        sum += weight * (x + cfg.leadS * speed * t.box.height);
        total += weight;
        plainSum += x;
        plainCount += 1.f;
    }
    if (total <= 0.f || frame.width <= 0) return target;

    const float width = static_cast<float>(frame.width);
    target.hasPlayers = true;
    target.averageXPx = plainSum / plainCount;
    target.xPx = std::clamp(sum / total, 0.f, width);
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

    std::vector<int> ids;  // with the role, since that changes the weight
    for (const auto& t : tracks) {
        if (counts(t)) ids.push_back(t.id * 4 + static_cast<int>(t.role));
    }
    std::sort(ids.begin(), ids.end());

    if (!active_ || captureUs - lastSeenUs_ > static_cast<TimeUs>(cfg_.forgetS * 1e6f)) {
        ease_ = 0.f;
    } else if (ids != ids_) {
        ease_ = last_.x - target.xPx;  // carry on from where the aim was
    }
    if (dt > 0.f) ease_ *= std::exp(-dt / cfg_.easeS);

    const float width = static_cast<float>(frame.width);
    target.xPx = std::clamp(target.xPx + ease_, 0.f, width);
    target.offsetDeg = offsetDeg(target.xPx, width, cfg_);

    ids_ = std::move(ids);
    last_ = {target.xPx, frame.height / 2.f};
    lastSeenUs_ = captureUs;
    active_ = true;
    return target;
}

}  // namespace fb
