// Spectator filters. Box filters run before the tracker, track filters after.
// All numbers are starting values to tune on footage.
#pragma once

#include "core/types.hpp"

#include <vector>

namespace fb {

struct FilterConfig {
    float minScore = 0.1f;       // floor, so the tracker still sees weak boxes
    float minHeightFrac = 0.08f; // box height / frame height
    float maxHeightFrac = 0.9f;
    float minTravelPx = 15.f;    // over the window below
    int travelWindow = 60;       // frames, about 2 s at 30 fps
    float outlierSigma = 2.5f;   // distance from group center, in std devs
};

// Drops boxes that are too weak, too small or too big.
std::vector<Detection> filterDetections(const std::vector<Detection>& in,
                                        const FilterConfig& cfg, cv::Size frame);

// Sets Track::isPlayer. Drops tracks that barely move over the window and
// tracks far from the group center. Young tracks are kept until they have
// enough history to judge.
void markPlayers(std::vector<Track>& tracks, const FilterConfig& cfg);

}  // namespace fb
