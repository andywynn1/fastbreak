// Debug window: boxes, track IDs, target line, angle and FPS.
// Must run on the main thread on macOS.
#pragma once

#include "core/types.hpp"

#include <string>
#include <vector>

namespace fb {

struct ViewInfo {
    double fps = 0.0;
    std::string picoStatus;
};

// Draws on a copy of the frame and shows it. Returns false when q or Esc is pressed.
bool showDebugView(const Frame& frame, const std::vector<Detection>& dets,
                   const std::vector<Track>& tracks, const Target& target, const ViewInfo& info);

}  // namespace fb
