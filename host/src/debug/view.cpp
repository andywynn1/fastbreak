#include "debug/view.hpp"

#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>

#include <cmath>
#include <cstdio>
#include <string>

namespace fb {

namespace {

constexpr const char* kWindow = "fastbreak";

void onMouse(int event, int x, int y, int, void* clicked) {
    if (event == cv::EVENT_LBUTTONDOWN) *static_cast<cv::Point*>(clicked) = {x, y};
}

}  // namespace

cv::Mat drawDebugView(const Frame& frame, const std::vector<Detection>& dets,
                      const std::vector<Track>& tracks, const Target& target, const ViewInfo& info) {
    cv::Mat img = frame.image.clone();

    // Raw boxes are thin gray. Players are green with their ID, or P and
    // their number once the user set it. Others are red with why.
    for (const auto& d : dets) cv::rectangle(img, d.box, {128, 128, 128}, 1);
    for (const auto& t : tracks) {
        if (t.id < 0 || t.missed > 0) continue;  // not confirmed yet, or not seen right now
        cv::Scalar color(0, 255, 0);
        std::string label = t.player > 0 ? "P" + std::to_string(t.player) : std::to_string(t.id);
        if (t.role != Role::Player) {
            color = cv::Scalar(0, 0, 255);
            label += t.role == Role::Ref ? " ref" : t.role == Role::Close ? " close" : " still";
        }
        if (t.player > 0) color = cv::Scalar(255, 200, 0);
        if (t.id == info.selectedId) color = cv::Scalar(0, 255, 255);
        cv::rectangle(img, t.box, color, t.id == info.selectedId ? 4 : 2);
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

    if (info.selectedId > 0) {
        cv::putText(img, "Who is this? 1 to 9, 0 for 10, x to clear", {10, 50},
                    cv::FONT_HERSHEY_SIMPLEX, 0.6, {0, 255, 255}, 2);
    }

    char text[96];
    std::snprintf(text, sizeof(text), "FPS %.1f  detect %.0f ms  angle %+.1f  pico %s", info.fps,
                  info.detectMs, target.hasPlayers ? target.offsetDeg : 0.f, info.picoStatus.c_str());
    cv::putText(img, text, {10, 25}, cv::FONT_HERSHEY_SIMPLEX, 0.6, {0, 255, 0}, 2);

    return img;
}

ViewInput showDebugView(const Frame& frame, const std::vector<Detection>& dets,
                        const std::vector<Track>& tracks, const Target& target,
                        const ViewInfo& info, const Controls& controls, const LinkThread* link) {
    static cv::Point clicked(-1, -1);
    static bool opened = false;
    if (!opened) {
        cv::namedWindow(kWindow);
        cv::setMouseCallback(kWindow, onMouse, &clicked);
        opened = true;
    }

    const cv::Mat picture = drawDebugView(frame, dets, tracks, target, info);
    cv::Mat window(picture.rows + kBarHeight, picture.cols, picture.type());
    picture.copyTo(window.rowRange(0, picture.rows));
    cv::Mat bar = window.rowRange(picture.rows, window.rows);
    drawBar(bar, controls, link);
    cv::imshow(kWindow, window);
    const int key = cv::waitKey(1);  // also delivers mouse clicks

    ViewInput input;
    input.quit = key == 'q' || key == 27;
    input.action = actionForKey(key);
    if (clicked.y >= picture.rows) {
        input.action = actionAt({clicked.x, clicked.y - picture.rows}, picture.cols);
    } else if (info.floorLine && key == 'c') {
        input.floorChanged = true;
    } else if (info.floorLine && clicked.y > 0 && clicked.y < frame.image.rows) {
        input.floorChanged = true;
        input.floorLineFrac = static_cast<float>(clicked.y) / frame.image.rows;
    } else if (!info.floorLine && clicked.x >= 0) {
        input.clicked = true;
        input.click = clicked;
    }
    if (key >= '1' && key <= '9') input.player = key - '0';
    else if (key == '0') input.player = 10;
    else if (key == 'x') input.player = 0;
    clicked = {-1, -1};
    return input;
}

}  // namespace fb
