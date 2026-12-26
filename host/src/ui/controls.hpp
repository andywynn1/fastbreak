// The start and stop bar under the picture. No window code here, so
// host/tests/test_controls.cpp can press the buttons without one.
//
// Stopped: the user turns the camera and sets the two ends of the court.
// Started: the camera follows the game and stays between those ends.
#pragma once

#include <opencv2/core.hpp>

#include <optional>
#include <string>

namespace fb {

class LinkThread;

enum class Action { None, StartStop, TurnLeft, TurnRight, SetLeft, SetRight, ClearEnds };

constexpr int kBarHeight = 76;      // pixels, added under the picture
constexpr float kTurnStepDeg = 5.f;  // one press of a turn button
constexpr float kMinCourtDeg = 10.f;  // the two ends have to be at least this far apart

class Controls {
public:
    // Does what the user pressed. link can be null when no Pico port was given.
    void apply(Action action, LinkThread* link);

    bool following() const { return following_; }
    std::optional<float> left() const { return left_; }
    std::optional<float> right() const { return right_; }

    // One line for the bar, such as "Stopped. Camera at +10. Ends -40 to +35".
    std::string text(const LinkThread* link) const;

private:
    void setEnd(bool leftEnd, LinkThread& link);

    bool following_ = false;
    std::optional<float> left_, right_;  // degrees, 0 is the mount's center
    std::string problem_;                // why the last press did nothing
};

// Which button is at p, with the bar's top left corner at 0, 0.
Action actionAt(cv::Point p, int barWidth);
Action actionForKey(int key);

// Draws the bar into img, which is the bar alone.
void drawBar(cv::Mat& img, const Controls& controls, const LinkThread* link);

}  // namespace fb
