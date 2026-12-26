// Shared data types for the host app.
#pragma once

#include <opencv2/core.hpp>

#include <cstdint>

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
};

struct Track {
    int id = -1;           // -1 until the track is confirmed, then 1, 2, 3...
    cv::Rect2f box;        // smoothed box from the track's Kalman filter
    float score = 0.f;
    int age = 0;           // frames since the track started
    int missed = 0;        // frames since it last matched a detection
    float travel = 0.f;    // most it ever moved within 10 s, in box heights, camera motion removed
    bool isPlayer = true;  // set false by the track filters
};

struct Target {
    bool hasPlayers = false;
    float xPx = 0.f;        // where to aim, steadied
    float averageXPx = 0.f; // plain average of player box centers
    float offsetDeg = 0.f;  // right is positive
    TimeUs captureUs = 0;   // capture time of the frame it came from
};

}  // namespace fb
