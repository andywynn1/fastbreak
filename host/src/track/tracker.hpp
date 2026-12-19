// ByteTrack-style multi-player tracker. Keeps each player's ID across frames.
#pragma once

#include "core/types.hpp"
#include "track/box_kalman.hpp"

#include <vector>

namespace fb {

struct TrackerConfig {
    float highScore = 0.5f;  // first pass, and the score a new track needs
    float lowScore = 0.1f;   // second pass picks up weak boxes
    float matchIou = 0.3f;
    int maxMissed = 30;      // frames before a lost track is deleted
};

class Tracker {
public:
    explicit Tracker(TrackerConfig cfg = {});

    // Runs one frame:
    // 1. predict every track
    // 2. match high-score boxes by IoU
    // 3. match leftover low-score boxes to leftover tracks
    // 4. start tracks from unmatched high-score boxes
    // 5. delete tracks missed for more than maxMissed frames
    const std::vector<Track>& update(const std::vector<Detection>& dets, TimeUs t);

    const std::vector<Track>& tracks() const { return tracks_; }

private:
    TrackerConfig cfg_;
    std::vector<Track> tracks_;
    std::vector<BoxKalman> filters_;  // same order as tracks_
    int nextId_ = 0;
};

// Intersection over union of two boxes, 0 to 1.
float iou(const cv::Rect2f& a, const cv::Rect2f& b);

}  // namespace fb
