// Debug window: boxes, track IDs, target line, angle and FPS.
// Must run on the main thread on macOS.
#pragma once

#include "core/types.hpp"
#include "ui/controls.hpp"

#include <string>
#include <vector>

namespace fb {

struct ViewInfo {
    double fps = 0.0;
    double detectMs = 0.0;  // average detector time per frame
    std::string picoStatus;
    bool floorLine = false;     // floor line turned on
    float floorLineFrac = 0.f;  // 0 = not set
    int selectedId = 0;         // person the user clicked, 0 = nobody
};

// Returns a copy of the frame with everything drawn on it.
cv::Mat drawDebugView(const Frame& frame, const std::vector<Detection>& dets,
                      const std::vector<Track>& tracks, const Target& target, const ViewInfo& info);

// What the user did in the window since the last frame.
struct ViewInput {
    bool quit = false;           // q or Esc
    bool floorChanged = false;   // clicked a new floor line, or cleared it with c
    float floorLineFrac = 0.f;   // the new value
    bool clicked = false;        // clicked in the picture, floor line off
    cv::Point2f click;
    Action action = Action::None;  // a button or key of the bar
    int player = -1;             // pressed 1 to 9, 0 for player 10, or x for 0 = nobody
};

// Draws and shows the window, with the start and stop bar under the picture.
ViewInput showDebugView(const Frame& frame, const std::vector<Detection>& dets,
                        const std::vector<Track>& tracks, const Target& target,
                        const ViewInfo& info, const Controls& controls, const LinkThread* link);

}  // namespace fb
