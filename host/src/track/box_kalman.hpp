// Constant-velocity Kalman filter on one box: center x, center y, width, height
// and their speeds in pixels per frame.
#pragma once

#include <opencv2/core.hpp>
#include <opencv2/video/tracking.hpp>

namespace fb {

class BoxKalman {
public:
    void init(const cv::Rect2f& box);
    void moveCenter(cv::Point2f center);  // shift the box to undo camera motion
    void freezeSize();                    // stop the box growing or shrinking while unseen
    cv::Rect2f predict();                 // step forward one frame
    cv::Rect2f correct(const cv::Rect2f& box);
    cv::Rect2f box() const;

private:
    void setNoise(float boxHeight);

    cv::KalmanFilter kf_{8, 4, 0, CV_32F};  // state: cx, cy, w, h, vcx, vcy, vw, vh
};

}  // namespace fb
