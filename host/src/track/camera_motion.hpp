// Works out how the camera moved between frames by following background points.
// Without this, a pan makes everyone on the bench look like they are moving.
// Later the gyro on the mount can give the same answer.
#pragma once

#include "core/types.hpp"

#include <vector>

namespace fb {

class CameraMotion {
public:
    // Returns the homography that moves pixels of the previous frame onto this one.
    // Points inside the people boxes are left out. Identity on the first frame, or
    // when there is not enough background to tell.
    cv::Matx33d update(const cv::Mat& image, const std::vector<Detection>& people);

private:
    cv::Mat prevGray_;                    // small gray copy of the last frame
    std::vector<cv::Point2f> prevPoints_; // background points in prevGray_
};

// Where a frame pixel ends up after the camera motion.
cv::Point2f movePoint(const cv::Matx33d& motion, cv::Point2f p);

}  // namespace fb
