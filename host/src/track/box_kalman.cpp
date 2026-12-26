#include "track/box_kalman.hpp"

#include <algorithm>

namespace fb {

namespace {

// Noise as a share of the box height, like ByteTrack: a player close to the camera
// moves more pixels than one far away.
constexpr float kPosNoise = 1.f / 20.f;
constexpr float kVelNoise = 1.f / 160.f;

float sq(float v) { return v * v; }

cv::Rect2f fromState(const cv::Mat& s) {
    const float cx = s.at<float>(0), cy = s.at<float>(1);
    const float w = s.at<float>(2), h = s.at<float>(3);
    return {cx - w / 2, cy - h / 2, w, h};
}

}  // namespace

void BoxKalman::init(const cv::Rect2f& box) {
    // x' = x + v each frame.
    kf_.transitionMatrix = cv::Mat::eye(8, 8, CV_32F);
    for (int i = 0; i < 4; ++i) kf_.transitionMatrix.at<float>(i, i + 4) = 1.f;
    kf_.measurementMatrix = cv::Mat::eye(4, 8, CV_32F);
    setNoise(box.height);
    // Start sure of the position and unsure of the speed.
    kf_.errorCovPost = cv::Mat::zeros(8, 8, CV_32F);
    for (int i = 0; i < 4; ++i) {
        kf_.errorCovPost.at<float>(i, i) = sq(2 * kPosNoise * box.height);
        kf_.errorCovPost.at<float>(i + 4, i + 4) = sq(10 * kVelNoise * box.height);
    }

    kf_.statePost = cv::Mat::zeros(8, 1, CV_32F);
    kf_.statePost.at<float>(0) = box.x + box.width / 2;
    kf_.statePost.at<float>(1) = box.y + box.height / 2;
    kf_.statePost.at<float>(2) = box.width;
    kf_.statePost.at<float>(3) = box.height;
}

void BoxKalman::setNoise(float boxHeight) {
    kf_.processNoiseCov = cv::Mat::zeros(8, 8, CV_32F);
    kf_.measurementNoiseCov = cv::Mat::zeros(4, 4, CV_32F);
    for (int i = 0; i < 4; ++i) {
        kf_.processNoiseCov.at<float>(i, i) = sq(kPosNoise * boxHeight);
        kf_.processNoiseCov.at<float>(i + 4, i + 4) = sq(kVelNoise * boxHeight);
        kf_.measurementNoiseCov.at<float>(i, i) = sq(kPosNoise * boxHeight);
    }
}

void BoxKalman::moveCenter(cv::Point2f center) {
    kf_.statePost.at<float>(0) = center.x;
    kf_.statePost.at<float>(1) = center.y;
}

void BoxKalman::freezeSize() {
    kf_.statePost.at<float>(6) = 0.f;
    kf_.statePost.at<float>(7) = 0.f;
}

cv::Rect2f BoxKalman::predict() {
    setNoise(std::max(1.f, kf_.statePost.at<float>(3)));
    return fromState(kf_.predict());
}

cv::Rect2f BoxKalman::correct(const cv::Rect2f& box) {
    cv::Mat z(4, 1, CV_32F);
    z.at<float>(0) = box.x + box.width / 2;
    z.at<float>(1) = box.y + box.height / 2;
    z.at<float>(2) = box.width;
    z.at<float>(3) = box.height;
    return fromState(kf_.correct(z));
}

cv::Rect2f BoxKalman::box() const { return fromState(kf_.statePost); }

}  // namespace fb
