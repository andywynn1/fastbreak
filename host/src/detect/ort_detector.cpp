#include "detect/ort_detector.hpp"

namespace fb {

bool OrtDetector::load(const std::string& modelPath) {
    // TODO: create the session with the CoreML execution provider.
    (void)modelPath;
    return false;
}

std::vector<Detection> OrtDetector::detect(const cv::Mat& image) {
    // TODO: same pre and post processing as DnnDetector.
    (void)image;
    return {};
}

}  // namespace fb
