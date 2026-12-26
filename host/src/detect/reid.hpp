// Re-ID network: turns a picture of a person into a list of numbers (a "print") that is
// close to other pictures of the same person. The tracker uses it to tell players apart.
#pragma once

#include "core/types.hpp"

#include <opencv2/dnn.hpp>

#include <string>
#include <vector>

namespace fb {

class ReId {
public:
    bool load(const std::string& modelPath);

    // Fills in Detection::print for the confident boxes. Takes about 6 ms per box on an M2 Pro.
    void describe(const cv::Mat& image, std::vector<Detection>& dets);

private:
    cv::dnn::Net net_;
};

}  // namespace fb
