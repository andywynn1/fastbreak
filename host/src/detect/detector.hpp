// Person detector interface. The rest of the app only sees this, so the
// backend can be swapped with one command line flag.
#pragma once

#include "core/types.hpp"

#include <memory>
#include <string>
#include <vector>

namespace fb {

class Detector {
public:
    virtual ~Detector() = default;

    // Returns person boxes in frame pixels, before any filtering.
    virtual std::vector<Detection> detect(const cv::Mat& image) = 0;
};

// backend is "dnn" (OpenCV DNN) or "ort" (ONNX Runtime + CoreML).
// Returns nullptr if the backend is unknown, not built, or the model fails to load.
std::unique_ptr<Detector> makeDetector(const std::string& backend, const std::string& modelPath);

}  // namespace fb
