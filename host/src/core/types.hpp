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
};

struct Track {
    int id = -1;
    cv::Rect2f box;        // smoothed box from the track's Kalman filter
    float score = 0.f;
    int age = 0;           // frames since the track started
    int missed = 0;        // frames since it last matched a detection
    float travelPx = 0.f;  // how far it moved over the recent window
    bool isPlayer = true;  // set false by the track filters
};

struct Target {
    bool hasPlayers = false;
    float xPx = 0.f;        // average of player box centers
    float offsetDeg = 0.f;  // right is positive
    TimeUs captureUs = 0;   // capture time of the frame it came from
};

}  // namespace fb
