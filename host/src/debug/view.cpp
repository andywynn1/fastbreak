#include "debug/view.hpp"

#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>

#include <cmath>
#include <cstdio>
#include <string>

namespace fb {

namespace {

constexpr const char* kWindow = "fastbreak";

void onMouse(int event, int, int y, int, void* clickedY) {
    if (event == cv::EVENT_LBUTTONDOWN) *static_cast<int*>(clickedY) = y;
}

}  // namespace

cv::Mat drawDebugView(const Frame& frame, const std::vector<Detection>& dets,
                      const std::vector<Track>& tracks, const Target& target, const ViewInfo& info) {
    cv::Mat img = frame.image.clone();

    // Raw boxes are thin gray. Players are green with their ID, others red with why.
    for (const auto& d : dets) cv::rectangle(img, d.box, {128, 128, 128}, 1);
    for (const auto& t : tracks) {
        if (t.id < 0 || t.missed > 0) continue;  // not confirmed yet, or not seen right now
        cv::Scalar color(0, 255, 0);
        std::string label = std::to_string(t.id);
        if (t.role != Role::Player) {
            color = cv::Scalar(0, 0, 255);
            label += t.role == Role::Ref ? " ref" : " still";
        }
        cv::rectangle(img, t.box, color, 2);
        cv::putText(img, label, t.box.tl() + cv::Point2f(0.f, -6.f), cv::FONT_HERSHEY_SIMPLEX, 0.8,
                    color, 2);
        // Arrow to where the person will be in half a second.
        const cv::Point2f feet(t.box.x + t.box.width / 2, t.box.y + t.box.height);
        const float ahead = 0.5f * t.speedX * t.box.height;
        if (std::abs(ahead) > 20.f) {
            cv::arrowedLine(img, feet, feet + cv::Point2f(ahead, 0.f), color, 2);
        }
    }

    const int cx = img.cols / 2;
    cv::line(img, {cx, 0}, {cx, img.rows}, {200, 200, 200}, 1);  // image center
    if (info.floorLine && info.floorLineFrac > 0.f) {
        const int y = cvRound(info.floorLineFrac * img.rows);
        cv::line(img, {0, y}, {img.cols, y}, {255, 255, 0}, 2);  // floor line
    } else if (info.floorLine) {
        cv::putText(img, "Click the far edge of the court to set the floor line", {10, 50},
                    cv::FONT_HERSHEY_SIMPLEX, 0.6, {255, 255, 0}, 2);
    }
    if (target.hasPlayers) {
        const int ax = static_cast<int>(target.averageXPx);
        cv::line(img, {ax, 0}, {ax, img.rows}, {0, 120, 120}, 1);  // plain average, thin
        const int tx = static_cast<int>(target.xPx);
        cv::line(img, {tx, 0}, {tx, img.rows}, {0, 255, 255}, 2);  // target x
    }

    char text[96];
    std::snprintf(text, sizeof(text), "FPS %.1f  detect %.0f ms  angle %+.1f  pico %s", info.fps,
                  info.detectMs, target.hasPlayers ? target.offsetDeg : 0.f, info.picoStatus.c_str());
    cv::putText(img, text, {10, 25}, cv::FONT_HERSHEY_SIMPLEX, 0.6, {0, 255, 0}, 2);

    return img;
}

ViewInput showDebugView(const Frame& frame, const std::vector<Detection>& dets,
                        const std::vector<Track>& tracks, const Target& target,
                        const ViewInfo& info) {
    static int clickedY = -1;
    static bool opened = false;
    if (!opened) {
        cv::namedWindow(kWindow);
        cv::setMouseCallback(kWindow, onMouse, &clickedY);
        opened = true;
    }

    cv::imshow(kWindow, drawDebugView(frame, dets, tracks, target, info));
    const int key = cv::waitKey(1);  // also delivers mouse clicks

    ViewInput input;
    input.quit = key == 'q' || key == 27;
    if (info.floorLine && key == 'c') {
        input.floorChanged = true;
    } else if (info.floorLine && clickedY > 0 && clickedY < frame.image.rows) {
        input.floorChanged = true;
        input.floorLineFrac = static_cast<float>(clickedY) / frame.image.rows;
    }
    clickedY = -1;
    return input;
}

}  // namespace fb
