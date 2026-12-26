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
    std::string reidPath;  // --reid turns on the network that tells players apart, empty = off
    int reidEvery = 3;     // run it on every third frame
    AimMode mode = AimMode::Relative;
    std::string settingsPath = "data/settings.yml";  // floor line, set by clicking the window
    bool floorLine = false;  // --floor-line. Only for a camera that never moves.
    bool headless = false;

    int width = 640;
    int height = 480;
    int fps = 30;

    FilterConfig filter;
    TrackerConfig tracker;
    AimConfig aim;
};

}  // namespace fb
