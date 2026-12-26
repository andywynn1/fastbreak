// Opens the camera or a video file and stamps each frame with its capture time.
#pragma once

#include "core/types.hpp"

#include <opencv2/videoio.hpp>

#include <string>

namespace fb {

class Capture {
public:
    // source is a camera index ("0") or a video file path.
    bool open(const std::string& source, int width = 640, int height = 480, int fps = 30);

    // Blocks until the next frame. Video files play at their own speed, like a camera.
    // Returns false at the end of a file or on error.
    bool read(Frame& out);

    double fps() const;

private:
    cv::VideoCapture cap_;
    uint64_t nextIndex_ = 0;
    double filePeriodUs_ = 0.0;  // time between frames of a video file, 0 for a camera
    TimeUs fileStartUs_ = 0;
};

}  // namespace fb
