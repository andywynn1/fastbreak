#include "track/tracker.hpp"

namespace fb {

float iou(const cv::Rect2f& a, const cv::Rect2f& b) {
    const float inter = (a & b).area();
    const float uni = a.area() + b.area() - inter;
    return uni > 0.f ? inter / uni : 0.f;
}

Tracker::Tracker(TrackerConfig cfg) : cfg_(cfg) {}

const std::vector<Track>& Tracker::update(const std::vector<Detection>& dets, TimeUs t) {
    // TODO: the five steps in tracker.hpp. Start with greedy IoU matching,
    // best pair first. Update travelPx from the box center history.
    // Gyro motion correction later shifts every track before step 1.
    (void)dets;
    (void)t;
    return tracks_;
}

}  // namespace fb
