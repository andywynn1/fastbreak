// Turns the tracked players into a target x and an angle offset.
#pragma once

#include "core/types.hpp"

#include <vector>

namespace fb {

struct AimConfig {
    float hfovDeg = 78.f;  // replace with the measured FOV
    float leadS = 0.5f;        // aim where people will be this much later
    float speedWeight = 1.f;   // extra weight for fast people: 1 + this * speed squared
    float maxSpeed = 4.f;      // box heights per second. Faster is a tracking glitch
    float idleWeight = 0.1f;   // for people who are still or right at the camera, next to 1 for a player
    float easeS = 0.5f;    // time constant for easing out a jump
    float forgetS = 1.f;   // with nobody seen for this long, start fresh
};

// Target x = weighted average of where people will be in leadS. Fast people count much
// more, so one player on a fast break outweighs a group that stands still. Bystanders
// and people right at the camera count a little, so when everybody stands (a free throw) the aim is still the middle.
// Refs do not count.
// Offset = (x - width / 2) / width * hfovDeg. Right is positive.
Target computeTarget(const std::vector<Track>& tracks, cv::Size frame, TimeUs captureUs,
                     const AimConfig& cfg);

// Steadies the target. It jumps when someone appears, disappears or is
// filtered out. The jump is eased out over about a second. When the same people are in
// the average, their real movement passes straight through, so the aim does not lag
// behind a fast break.
class Aimer {
public:
    explicit Aimer(AimConfig cfg = {}) : cfg_(cfg) {}

    // motion is the camera motion since the last call, see track/camera_motion.hpp.
    Target update(const std::vector<Track>& tracks, cv::Size frame, TimeUs captureUs,
                  const cv::Matx33d& motion = cv::Matx33d::eye());

private:
    AimConfig cfg_;
    std::vector<int> ids_;   // who was in the last average
    cv::Point2f last_;       // last steadied aim, moved along with the camera
    float ease_ = 0.f;       // pixels still to ease out: steadied aim minus target
    TimeUs lastUs_ = 0;      // last frame, seen or not
    TimeUs lastSeenUs_ = 0;  // last frame with players
    bool active_ = false;
};

}  // namespace fb
