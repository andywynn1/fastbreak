// Spectator filters. Box filters run before the tracker, track filters after.
// All numbers are starting values to tune on footage.
#pragma once

#include "core/types.hpp"

#include <vector>

namespace fb {

struct FilterConfig {
    float minScore = 0.1f;       // floor, so the tracker still sees weak boxes
    float minHeightFrac = 0.13f; // box height / frame height. Bench people on the test clip are
                                 // about 0.12 tall, standing players 0.15 and up.
    float maxHeightFrac = 0.9f;
    float floorLineFrac = 0.f;   // far edge of the court, as a share of frame height from the
                                 // top. Feet above it are off the court. 0 turns it off.
    float judgeAgeS = 10.f;      // seconds before a track can be called still.
                                 // Players often stand still for a few seconds.
    float minTravel = 0.3f;      // box heights. Someone who never moved this much is still.
    float feetCutFrac = 0.985f;  // a box that reaches below this share of the frame height has no
                                 // feet in the picture: someone right at the camera.
};

// Drops boxes that are too weak, too small, too big, or have their feet above the floor line.
std::vector<Detection> filterDetections(const std::vector<Detection>& in,
                                        const FilterConfig& cfg, cv::Size frame);

// Sets Track::role: refs by their striped shirt, people who have barely moved, and people right
// at the camera. Still and Close people count little toward the aim, unless they run.
// Nobody is dropped for being far from the group: that is where a fast break is.
void assignRoles(std::vector<Track>& tracks, const FilterConfig& cfg, cv::Size frame);

}  // namespace fb
