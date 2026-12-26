#include "ui/controls.hpp"

#include "link/link_thread.hpp"

#include <opencv2/imgproc.hpp>

#include <cstdio>

namespace fb {

namespace {

struct Button {
    Action action;
    const char* label;
    int key;
};

constexpr Button kButtons[] = {
    {Action::StartStop, "Start (space)", ' '},   {Action::TurnLeft, "< Turn (a)", 'a'},
    {Action::TurnRight, "Turn > (d)", 'd'},      {Action::SetLeft, "Set left end ([)", '['},
    {Action::SetRight, "Set right end (])", ']'}, {Action::ClearEnds, "Clear ends (r)", 'r'},
};
constexpr int kCount = sizeof(kButtons) / sizeof(kButtons[0]);
constexpr int kButtonTop = 32, kButtonBottom = kBarHeight - 6, kGap = 6;

cv::Rect buttonRect(int i, int barWidth) {
    const int x0 = kGap + i * (barWidth - kGap) / kCount;
    const int x1 = (i + 1) * (barWidth - kGap) / kCount;
    return {x0, kButtonTop, x1 - x0, kButtonBottom - kButtonTop};
}

std::string degrees(float v) {
    char buf[16];
    std::snprintf(buf, sizeof(buf), "%+.0f", v);
    return buf;
}

}  // namespace

Action actionAt(cv::Point p, int barWidth) {
    for (int i = 0; i < kCount; ++i) {
        if (buttonRect(i, barWidth).contains(p)) return kButtons[i].action;
    }
    return Action::None;
}

Action actionForKey(int key) {
    for (const Button& b : kButtons) {
        if (b.key == key) return b.action;
    }
    return Action::None;
}

void Controls::setEnd(bool leftEnd, LinkThread& link) {
    const std::optional<float> at = link.mountDeg();
    if (!at) return;
    const std::optional<float> newLeft = leftEnd ? at : left_;
    const std::optional<float> newRight = leftEnd ? right_ : at;
    if (newLeft && newRight && *newRight - *newLeft < kMinCourtDeg) {
        problem_ = leftEnd ? "Turn further left first, or clear the ends"
                           : "Turn further right first, or clear the ends";
        return;
    }
    left_ = newLeft;
    right_ = newRight;
    if (left_ && right_) link.setLimits(*left_, *right_);
}

void Controls::apply(Action action, LinkThread* link) {
    if (action == Action::None) return;
    problem_.clear();
    if (action == Action::StartStop) {
        following_ = !following_;
        if (link) link->setFollowing(following_);
        return;
    }
    if (following_) {
        problem_ = "Press stop first";
        return;
    }
    if (!link || !link->mountDeg()) {
        problem_ = "The mount is not connected";
        return;
    }
    switch (action) {
        case Action::TurnLeft:  link->turn(-kTurnStepDeg); break;
        case Action::TurnRight: link->turn(kTurnStepDeg); break;
        case Action::SetLeft:   setEnd(true, *link); break;
        case Action::SetRight:  setEnd(false, *link); break;
        case Action::ClearEnds:
            left_.reset();
            right_.reset();
            link->clearLimits();
            break;
        default: break;
    }
}

std::string Controls::text(const LinkThread* link) const {
    std::string s = following_ ? "Following the game. " : "Stopped. ";
    const std::optional<float> at = link ? link->mountDeg() : std::nullopt;
    s += at ? "Camera at " + degrees(*at) + ". " : "No mount connected. ";
    if (left_ && right_) s += "Ends " + degrees(*left_) + " to " + degrees(*right_);
    else if (left_) s += "Left end " + degrees(*left_) + ", right end not set";
    else if (right_) s += "Right end " + degrees(*right_) + ", left end not set";
    else s += "Ends not set";
    if (!problem_.empty()) s += ".  " + problem_;
    return s;
}

void drawBar(cv::Mat& img, const Controls& controls, const LinkThread* link) {
    img.setTo(cv::Scalar(40, 40, 40));
    cv::putText(img, controls.text(link), {10, 22}, cv::FONT_HERSHEY_SIMPLEX, 0.6,
                {255, 255, 255}, 1, cv::LINE_AA);
    const bool canTurn = !controls.following() && link && link->mountDeg();
    for (int i = 0; i < kCount; ++i) {
        const Button& b = kButtons[i];
        const bool main = b.action == Action::StartStop;
        const char* label = main && controls.following() ? "Stop (space)" : b.label;
        cv::Scalar fill(90, 90, 90), ink(255, 255, 255);
        if (main) fill = controls.following() ? cv::Scalar(50, 50, 190) : cv::Scalar(60, 130, 40);
        else if (!canTurn) fill = {55, 55, 55}, ink = {120, 120, 120};
        const cv::Rect r = buttonRect(i, img.cols);
        cv::rectangle(img, r, fill, cv::FILLED);
        // Smaller text if the picture is narrow.
        int base = 0;
        double scale = 0.6;
        const int w = cv::getTextSize(label, cv::FONT_HERSHEY_SIMPLEX, scale, 1, &base).width;
        if (w > r.width - 8) scale *= static_cast<double>(r.width - 8) / w;
        const cv::Size size = cv::getTextSize(label, cv::FONT_HERSHEY_SIMPLEX, scale, 1, &base);
        cv::putText(img, label, {r.x + (r.width - size.width) / 2, r.y + (r.height + size.height) / 2},
                    cv::FONT_HERSHEY_SIMPLEX, scale, ink, 1, cv::LINE_AA);
    }
}

}  // namespace fb
