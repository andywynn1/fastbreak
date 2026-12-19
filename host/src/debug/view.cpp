#include "debug/view.hpp"

#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>

#include <cstdio>

namespace fb {

bool showDebugView(const Frame& frame, const std::vector<Detection>& dets,
                   const std::vector<Track>& tracks, const Target& target, const ViewInfo& info) {
    cv::Mat img = frame.image.clone();

    for (const auto& d : dets) cv::rectangle(img, d.box, {128, 128, 128}, 1);
    for (const auto& t : tracks) {
        const cv::Scalar color = t.isPlayer ? cv::Scalar(0, 255, 0) : cv::Scalar(0, 0, 255);
        cv::rectangle(img, t.box, color, 2);
        cv::putText(img, std::to_string(t.id), t.box.tl(), cv::FONT_HERSHEY_SIMPLEX, 0.5, color, 1);
    }

    const int cx = img.cols / 2;
    cv::line(img, {cx, 0}, {cx, img.rows}, {200, 200, 200}, 1);  // image center
    if (target.hasPlayers) {
        const int tx = static_cast<int>(target.xPx);
        cv::line(img, {tx, 0}, {tx, img.rows}, {0, 255, 255}, 2);  // target x
    }

    char text[96];
    std::snprintf(text, sizeof(text), "FPS %.1f  angle %+.1f  pico %s", info.fps,
                  target.hasPlayers ? target.offsetDeg : 0.f, info.picoStatus.c_str());
    cv::putText(img, text, {10, 25}, cv::FONT_HERSHEY_SIMPLEX, 0.6, {0, 255, 0}, 2);

    cv::imshow("fastbreak", img);
    const int key = cv::waitKey(1);
    return !(key == 'q' || key == 27);
}

}  // namespace fb
