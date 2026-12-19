// YOLO26n through ONNX Runtime with the CoreML provider (GPU and Neural Engine).
// Only built when CMake finds ONNX Runtime. Use it if DNN runs under 15 fps.
#pragma once

#include "detect/detector.hpp"

namespace fb {

class OrtDetector : public Detector {
public:
    bool load(const std::string& modelPath);
    std::vector<Detection> detect(const cv::Mat& image) override;

    // TODO: hold Ort::Env, Ort::Session and the CoreML session options here.
};

}  // namespace fb
