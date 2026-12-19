// Turns the tracked players into a target x and an angle offset.
#pragma once

#include "core/types.hpp"

#include <vector>

namespace fb {

struct AimConfig {
    float hfovDeg = 78.f;  // replace with the measured FOV
};

// Target x = average of player box centers.
// Offset = (x - width / 2) / width * hfovDeg. Right is positive.
Target computeTarget(const std::vector<Track>& tracks, cv::Size frame, TimeUs captureUs,
                     const AimConfig& cfg);

}  // namespace fb
