// ByteTrack-style multi-player tracker. Keeps each player's ID across frames.
#pragma once

#include "core/types.hpp"
#include "track/box_kalman.hpp"

#include <deque>
#include <vector>

namespace fb {

struct TrackerConfig {
    float highScore = 0.5f;  // first pass, and the score a new track needs
    float lowScore = 0.1f;   // second pass picks up weak boxes
    float matchIou = 0.3f;
    float maxColorDiff = 45.f;  // jersey colors further apart than this never match (Lab)
    float colorWeight = 0.005f; // how much a color difference counts against the overlap
    int maxMissed = 30;      // frames before a lost track is deleted
    int confirmFrames = 3;   // a new track needs this many matches in a row to get an ID
    float speedWindowS = 0.4f; // speed is measured over this long
    float travelWindowS = 10.f; // seconds of movement history
    float refStripes = 3.f;   // shirts more striped than this belong to a ref...
    float notRefStripes = 2.f; // ...until they drop below this. Blur hides stripes for a
                               // moment when the camera pans, so do not give up at once.
    int refFrames = 5;       // frames to look at a shirt before deciding
};

class Tracker {
public:
    explicit Tracker(TrackerConfig cfg = {});

    // Runs one frame. motion says how the camera moved since the last one, see
    // camera_motion.hpp.
    // 1. undo the camera motion, then predict every track
    // 2. match high-score boxes by IoU
    // 3. match leftover low-score boxes to leftover tracks
    // 4. start tracks from unmatched high-score boxes
    // 5. delete tracks missed for more than maxMissed frames
    const std::vector<Track>& update(const std::vector<Detection>& dets,
                                     const cv::Matx33d& motion = cv::Matx33d::eye(),
                                     float dt = 0.05f);  // seconds since the last frame

    const std::vector<Track>& tracks() const { return tracks_; }

private:
    // The parts of a track the rest of the app does not need.
    struct Inner {
        BoxKalman filter;
        cv::Vec3f color;               // slow average of the jersey color
        int shirtsSeen = 1;            // how many boxes the stripes average is made of
        cv::Point2f feet;              // last seen feet, moved along with the camera
        cv::Point2f walked;            // sum of the person's own steps, camera motion removed
        std::deque<cv::Point2f> path;  // recent values of walked
        std::deque<float> pathTime;    // and when, in seconds
    };

    void match(const std::vector<Detection>& dets, const std::vector<int>& detIdx,
               const std::vector<int>& trackIdx, std::vector<bool>& detUsed,
               std::vector<bool>& trackUsed);

    TrackerConfig cfg_;
    std::vector<Track> tracks_;
    std::vector<Inner> inner_;  // same order as tracks_
    int nextId_ = 1;
    float time_ = 0.f;
};

// Fills in the shirt color and stripes of every box. Stripes counts how many more
// light and dark bands there are going across the shirt than down it. Most refs score above
// 3, most players below 1. Only works for the usual black and white ref shirt.
void describeShirts(const cv::Mat& image, std::vector<Detection>& dets);

// Intersection over union of two boxes, 0 to 1.
float iou(const cv::Rect2f& a, const cv::Rect2f& b);

}  // namespace fb
