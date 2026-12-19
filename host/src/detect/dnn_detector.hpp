// YOLO26n through OpenCV DNN. CPU only on the Mac.
#pragma once

#include "detect/detector.hpp"

#include <opencv2/dnn.hpp>

namespace fb {

class DnnDetector : public Detector {
public:
    bool load(const std::string& modelPath);
    std::vector<Detection> detect(const cv::Mat& image) override;

private:
    cv::dnn::Net net_;
    int inputSize_ = 640;
};

}  // namespace fb
