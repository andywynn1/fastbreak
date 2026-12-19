// Host app settings. Defaults here, overridden by command line options.
#pragma once

#include "aim/aim.hpp"
#include "filter/filters.hpp"
#include "track/tracker.hpp"

#include <string>

namespace fb {

enum class AimMode { Relative, Absolute };

struct Config {
    std::string source = "0";                   // camera index or video file
    std::string port;                           // Pico serial port, empty = no Pico
    std::string modelPath = "models/yolo26n.onnx";
    std::string backend = "dnn";                // "dnn" or "ort"
    AimMode mode = AimMode::Relative;
    bool headless = false;

    int width = 640;
    int height = 480;
    int fps = 30;

    FilterConfig filter;
    TrackerConfig tracker;
    AimConfig aim;
};

}  // namespace fb
