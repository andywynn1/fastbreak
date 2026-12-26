#include "track/camera_motion.hpp"

#include <opencv2/features.hpp>
#include <opencv2/geometry.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>

#include <cmath>

namespace fb {

namespace {
constexpr int kSmallWidth = 640;  // plenty for motion, and much faster
constexpr int kMaxPoints = 200;
constexpr int kMinPoints = 15;
constexpr double kMaxShift = 0.25;   // of the frame width, per frame
constexpr double kMaxBend = 0.05;    // how much the corners may disagree, same unit

// A pan or tilt moves the whole picture about the same way. Anything else is a bad fit,
// which happens on blurry frames.
bool looksLikePan(const cv::Matx33d& motion, cv::Size size) {
    const float w = static_cast<float>(size.width), h = static_cast<float>(size.height);
    const cv::Point2f mid(w / 2, h / 2);
    const cv::Point2f midShift = movePoint(motion, mid) - mid;
    if (cv::norm(midShift) > kMaxShift * w) return false;
    for (const cv::Point2f c : {cv::Point2f(0, 0), {w, 0}, {0, h}, {w, h}}) {
        if (cv::norm(movePoint(motion, c) - c - midShift) > kMaxBend * w) return false;
    }
    return true;
}
}  // namespace

cv::Point2f movePoint(const cv::Matx33d& m, cv::Point2f p) {
    const cv::Vec3d v = m * cv::Vec3d(p.x, p.y, 1.0);
    if (std::abs(v[2]) < 1e-9) return p;
    return {static_cast<float>(v[0] / v[2]), static_cast<float>(v[1] / v[2])};
}

cv::Matx33d CameraMotion::update(const cv::Mat& image, const std::vector<Detection>& people) {
    const double scale = std::min(1.0, static_cast<double>(kSmallWidth) / image.cols);
    cv::Mat gray;
    cv::cvtColor(image, gray, cv::COLOR_BGR2GRAY);
    cv::resize(gray, gray, cv::Size(), scale, scale, cv::INTER_AREA);

    cv::Matx33d motion = cv::Matx33d::eye();
    if (static_cast<int>(prevPoints_.size()) >= kMinPoints && prevGray_.size() == gray.size()) {
        std::vector<cv::Point2f> moved, from, to;
        std::vector<unsigned char> found;
        std::vector<float> err;
        cv::calcOpticalFlowPyrLK(prevGray_, gray, prevPoints_, moved, found, err);
        for (size_t i = 0; i < found.size(); ++i) {
            if (!found[i]) continue;
            from.push_back(prevPoints_[i]);
            to.push_back(moved[i]);
        }
        if (static_cast<int>(from.size()) >= kMinPoints) {
            // RANSAC drops points on people we did not detect.
            std::vector<unsigned char> inliers;
            const cv::Mat h = cv::findHomography(from, to, cv::RANSAC, 2.0, inliers);
            if (!h.empty() && cv::countNonZero(inliers) >= kMinPoints) {
                // From the small image back to frame pixels.
                const cv::Matx33d toSmall(scale, 0, 0, 0, scale, 0, 0, 0, 1);
                const cv::Matx33d full = toSmall.inv() * cv::Matx33d(h) * toSmall;
                if (looksLikePan(full, image.size())) motion = full;
            }
        }
    }

    cv::Mat mask(gray.size(), CV_8U, cv::Scalar(255));
    for (const auto& d : people) {
        const cv::Rect2d box(d.box.x * scale, d.box.y * scale, d.box.width * scale,
                             d.box.height * scale);
        cv::rectangle(mask, cv::Rect(box), cv::Scalar(0), cv::FILLED);
    }
    cv::goodFeaturesToTrack(gray, prevPoints_, kMaxPoints, 0.01, 10, mask);
    prevGray_ = gray;
    return motion;
}

}  // namespace fb
