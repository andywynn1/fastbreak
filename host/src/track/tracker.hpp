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

    // Only used when boxes come with a print from the re-ID network. The difference between
    // two prints is 0 for the same picture and about 1 for unrelated people.
    float maxPrintDiff = 0.65f; // further apart than this never match
    float printWeight = 3.f;  // how much a difference counts against the overlap

    // Player memory: a new track can get the ID of a player who went missing.
    float memoryS = 60.f;      // seconds a missing player is remembered. 0 = off
    float recallS = 1.f;       // a new track is compared with the missing players for this long
    int recallPrints = 3;      // clear prints needed before the first comparison
    float recallDiff = 0.3f;  // further apart than this is not the same player
    float recallMargin = 0.1f; // the second best player must be at least this much worse
    float recallSpeed = 4.f;   // fastest a missing player can have moved, box heights a second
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
        std::vector<float> print;      // average print, from clear boxes only
        int prints = 0;                // how many it is made of
        float since = 0.f;             // when the ID was given
        bool settled = false;          // the ID is final, stop comparing with missing players
        int shirtsSeen = 1;            // how many boxes the stripes average is made of
        cv::Point2f feet;              // last seen feet, moved along with the camera
        float seen = 0.f;              // when that was
        cv::Point2f walked;            // sum of the person's own steps, camera motion removed
        std::deque<cv::Point2f> path;  // recent values of walked
        std::deque<float> pathTime;    // and when, in seconds
    };

    // A player whose track was deleted.
    struct Missing {
        int id = 0;
        std::vector<float> print;
        cv::Point2f feet;              // last place, moved along with the camera
        float time = 0.f;              // when they were last seen
        float height = 1.f;
    };

    void remember(size_t track);
    void recall();
    void match(const std::vector<Detection>& dets, const std::vector<int>& detIdx,
               const std::vector<int>& trackIdx, std::vector<bool>& detUsed,
               std::vector<bool>& trackUsed);

    TrackerConfig cfg_;
    std::vector<Track> tracks_;
    std::vector<Inner> inner_;  // same order as tracks_
    std::vector<Missing> missing_;
    int nextId_ = 1;
    float time_ = 0.f;
};

// 0 = the same, about 1 = unrelated. 0 if either is unknown.
float printDiff(const std::vector<float>& a, const std::vector<float>& b);

// Fills in the shirt color, stripes and clear of every box. Stripes counts how many more
// light and dark bands there are going across the shirt than down it. Most refs score above
// 3, most players below 1. Only works for the usual black and white ref shirt.
void describeShirts(const cv::Mat& image, std::vector<Detection>& dets);

// Intersection over union of two boxes, 0 to 1.
float iou(const cv::Rect2f& a, const cv::Rect2f& b);

}  // namespace fb
