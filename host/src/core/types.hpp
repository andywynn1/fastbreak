// Shared data types for the host app.
#pragma once

#include <opencv2/core.hpp>

#include <cstdint>
#include <vector>

namespace fb {

using TimeUs = int64_t;  // microseconds on the laptop's steady clock

TimeUs nowUs();

struct Frame {
    cv::Mat image;
    TimeUs captureUs = 0;  // when the frame came off the camera
    uint64_t index = 0;
};

struct Detection {
    cv::Rect2f box;  // pixels, in the original frame
    float score = 0.f;
    cv::Vec3f color{0.f, 0.f, 0.f};  // average jersey color in Lab, all 0 = unknown
    float stripes = 0.f;             // see describeShirts()
    bool clear = true;               // nobody overlaps the box and the picture edge does not cut it
    std::vector<float> print{};      // what the re-ID network makes of them, length 1. Empty = not run
};

enum class Role {
    Player,
    Still,  // has barely moved in a long time: a bystander, or a player at a free throw
    Ref,
    Close,  // right at the camera with their feet out of the picture: a spectator, coach or sub
};

struct Track {
    int id = -1;           // -1 until the track is confirmed, then 1, 2, 3...
    int player = 0;        // 1 to 10 once the user says who it is, see roster.hpp
    cv::Rect2f box;        // smoothed box from the track's Kalman filter
    float score = 0.f;
    int age = 0;           // frames since the track started
    float ageS = 0.f;      // the same in seconds
    int missed = 0;        // frames since it last matched a detection
    float travel = 0.f;    // most it ever moved within 10 s, in box heights, camera motion removed
    float speedX = 0.f;    // sideways speed in box heights per second, camera motion removed.
                           // Right is positive. Walking is about 1, a sprint 3 or more
    float stripes = 0.f;   // how much the shirt looks like a ref's, see describeShirts()
    bool refShirt = false; // the tracker's decision from stripes
    Role role = Role::Player;  // set by the track filters
};

struct Target {
    bool hasPlayers = false;
    float xPx = 0.f;        // where to aim
    float averageXPx = 0.f; // plain average, only to compare in the debug view
    float offsetDeg = 0.f;  // right is positive
    TimeUs captureUs = 0;   // capture time of the frame it came from
};

}  // namespace fb
