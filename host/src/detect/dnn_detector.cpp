#include "detect/dnn_detector.hpp"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <iostream>

namespace fb {

namespace {
constexpr int kPersonClass = 0;     // COCO class 0
constexpr float kMinScore = 0.05f;  // skip the empty rows. The real cutoffs are in the filters.
}  // namespace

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
    if (image.empty()) return {};

    // 1. Letterbox: shrink to fit inputSize_ x inputSize_, pad the rest gray.
    const float scale = std::min(static_cast<float>(inputSize_) / image.cols,
                                 static_cast<float>(inputSize_) / image.rows);
    const int w = std::min(inputSize_, cvRound(image.cols * scale));
    const int h = std::min(inputSize_, cvRound(image.rows * scale));
    const int padX = (inputSize_ - w) / 2;
    const int padY = (inputSize_ - h) / 2;
    cv::Mat input(inputSize_, inputSize_, CV_8UC3, cv::Scalar::all(114));
    cv::resize(image, input(cv::Rect(padX, padY, w, h)), cv::Size(w, h));

    // 2. Pixels to 0..1, BGR to RGB, then run the net.
    net_.setInput(cv::dnn::blobFromImage(input, 1.0 / 255.0, cv::Size(), cv::Scalar(), true));
    const cv::Mat out = net_.forward();
    if (out.dims != 3 || out.size[2] != 6) {
        CV_Error(cv::Error::StsBadSize, "Unexpected model output. Run tools/export_model.sh again.");
    }

    // 3. Each row is one final box: x1, y1, x2, y2, score, class.
    std::vector<Detection> dets;
    const cv::Rect2f bounds(0.f, 0.f, static_cast<float>(image.cols), static_cast<float>(image.rows));
    const float* row = out.ptr<float>();
    for (int i = 0; i < out.size[1]; ++i, row += 6) {
        const float score = row[4];
        if (score < kMinScore || cvRound(row[5]) != kPersonClass) continue;
        // 4. Undo the letterbox so the box is in frame pixels.
        const cv::Point2f tl((row[0] - padX) / scale, (row[1] - padY) / scale);
        const cv::Point2f br((row[2] - padX) / scale, (row[3] - padY) / scale);
        const cv::Rect2f box = cv::Rect2f(tl, br) & bounds;
        if (box.area() > 0.f) dets.push_back({box, score});
    }
    return dets;
}

}  // namespace fb
