#include "track/box_kalman.hpp"

namespace fb {

namespace {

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
    // TODO: tune these on footage.
    cv::setIdentity(kf_.processNoiseCov, cv::Scalar::all(1e-2));
    cv::setIdentity(kf_.measurementNoiseCov, cv::Scalar::all(1e-1));
    cv::setIdentity(kf_.errorCovPost, cv::Scalar::all(1.0));

    kf_.statePost = cv::Mat::zeros(8, 1, CV_32F);
    kf_.statePost.at<float>(0) = box.x + box.width / 2;
    kf_.statePost.at<float>(1) = box.y + box.height / 2;
    kf_.statePost.at<float>(2) = box.width;
    kf_.statePost.at<float>(3) = box.height;
}

cv::Rect2f BoxKalman::predict() { return fromState(kf_.predict()); }

cv::Rect2f BoxKalman::correct(const cv::Rect2f& box) {
    cv::Mat z = (cv::Mat_<float>(4, 1) << box.x + box.width / 2, box.y + box.height / 2,
                 box.width, box.height);
    return fromState(kf_.correct(z));
}

cv::Rect2f BoxKalman::box() const { return fromState(kf_.statePost); }

}  // namespace fb
