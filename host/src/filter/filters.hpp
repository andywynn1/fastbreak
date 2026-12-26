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
    int judgeAge = 200;          // frames (about 10 s) before a track can be called a bystander.
                                 // Players often stand still for a few seconds.
    float minTravel = 0.5f;      // box heights. Someone who never moved this much is a bystander.
    int minPlayers = 3;          // never filter down below this many people
    float outlierSigma = 2.5f;   // distance from the group center, in std devs
    float minGroupFrac = 0.35f;  // never drop anyone closer than this share of the frame width
};

// Drops boxes that are too weak, too small, too big, or have their feet above the floor line.
std::vector<Detection> filterDetections(const std::vector<Detection>& in,
                                        const FilterConfig& cfg, cv::Size frame);

// Sets Track::isPlayer. Drops people who have barely moved in all the time we tracked
// them, then people far to the side of the group. If a third or more of the people stand
// still, play has probably stopped (a free throw), so nobody is dropped for standing.
void markPlayers(std::vector<Track>& tracks, const FilterConfig& cfg, cv::Size frame);

}  // namespace fb
