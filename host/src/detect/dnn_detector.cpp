#include "detect/dnn_detector.hpp"

#include <iostream>

namespace fb {

bool DnnDetector::load(const std::string& modelPath) {
    try {
        net_ = cv::dnn::readNetFromONNX(modelPath);
    } catch (const cv::Exception& e) {
        std::cerr << "Could not load model " << modelPath << ": " << e.what() << "\n";
        return false;
    }
    return !net_.empty();
}

std::vector<Detection> DnnDetector::detect(const cv::Mat& image) {
    // TODO:
    // 1. Letterbox the frame to inputSize_ x inputSize_ (keep aspect, pad gray).
    // 2. blobFromImage, scale 1/255, swap R and B.
    // 3. net_.forward(). YOLO26n is NMS-free: each row is one box.
    // 4. Keep class 0 (person). Undo the letterbox so boxes are in frame pixels.
    (void)image;
    return {};
}

}  // namespace fb
