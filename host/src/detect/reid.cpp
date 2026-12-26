#include "detect/reid.hpp"

#include <opencv2/imgproc.hpp>

#include <iostream>

namespace fb {

namespace {
constexpr float kMinScore = 0.5f;  // weak boxes are mostly blur or half a person
constexpr int kSize = 448;         // what the model was trained on. 224 was clearly worse
}  // namespace

bool ReId::load(const std::string& modelPath) {
    try {
        net_ = cv::dnn::readNetFromONNX(modelPath);
    } catch (const cv::Exception& e) {
        std::cerr << "Could not load model " << modelPath << ": " << e.what() << "\n";
        return false;
    }
    return !net_.empty();
}

void ReId::describe(const cv::Mat& image, std::vector<Detection>& dets) {
    std::vector<cv::Mat> crops;
    std::vector<size_t> which;
    for (size_t i = 0; i < dets.size(); ++i) {
        if (dets[i].score < kMinScore) continue;
        // The box plus a small edge, stretched to a square, the way the model was trained.
        const cv::Rect2f& b = dets[i].box;
        const float dx = 0.01f * b.width + 5.f, dy = 0.01f * b.height + 5.f;
        const cv::Rect area =
            cv::Rect(cv::Rect2f(b.x - dx, b.y - dy, b.width + 2 * dx, b.height + 2 * dy)) &
            cv::Rect(cv::Point(), image.size());
        if (area.empty()) continue;
        cv::Mat crop;
        cv::resize(image(area), crop, cv::Size(kSize, kSize));
        crops.push_back(crop);
        which.push_back(i);
    }
    if (crops.empty()) return;

    // Pixels to 0..1, BGR to RGB. One row of numbers comes out per person.
    net_.setInput(cv::dnn::blobFromImages(crops, 1.0 / 255.0, cv::Size(), cv::Scalar(), true));
    cv::Mat out = net_.forward();
    out = out.reshape(1, static_cast<int>(crops.size()));
    for (size_t k = 0; k < which.size(); ++k) {
        cv::Mat row;
        cv::normalize(out.row(static_cast<int>(k)), row);
        dets[which[k]].print.assign(row.begin<float>(), row.end<float>());
    }
}

}  // namespace fb
