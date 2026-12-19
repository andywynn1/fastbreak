// Fastbreak host app.
// Threads: capture -> main (detect, filter, track, aim, debug view) -> serial.
// See docs/architecture.md.

#include "capture/capture.hpp"
#include "config.hpp"
#include "core/latest_value.hpp"
#include "debug/view.hpp"
#include "detect/detector.hpp"
#include "filter/filters.hpp"
#include "link/link_thread.hpp"
#include "track/tracker.hpp"

#include <atomic>
#include <cstdio>
#include <iostream>
#include <memory>
#include <string>
#include <thread>

namespace {

void printUsage() {
    std::cout << "Usage: fastbreak [--source <camera index | video file>] [--port <serial port>]\n"
                 "                 [--model <onnx>] [--backend dnn|ort] [--mode rel|abs]\n"
                 "                 [--fov <degrees>] [--headless]\n";
}

bool parseArgs(int argc, char** argv, fb::Config& cfg) {
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        const bool hasValue = i + 1 < argc;
        if (arg == "--source" && hasValue) {
            cfg.source = argv[++i];
        } else if (arg == "--port" && hasValue) {
            cfg.port = argv[++i];
        } else if (arg == "--model" && hasValue) {
            cfg.modelPath = argv[++i];
        } else if (arg == "--backend" && hasValue) {
            cfg.backend = argv[++i];
        } else if (arg == "--mode" && hasValue) {
            const std::string m = argv[++i];
            if (m == "rel") cfg.mode = fb::AimMode::Relative;
            else if (m == "abs") cfg.mode = fb::AimMode::Absolute;
            else return false;
        } else if (arg == "--fov" && hasValue) {
            cfg.aim.hfovDeg = std::stof(argv[++i]);
        } else if (arg == "--headless") {
            cfg.headless = true;
        } else {
            return false;
        }
    }
    return true;
}

}  // namespace

int main(int argc, char** argv) {
    fb::Config cfg;
    if (!parseArgs(argc, argv, cfg)) {
        printUsage();
        return 1;
    }

    fb::Capture capture;
    if (!capture.open(cfg.source, cfg.width, cfg.height, cfg.fps)) {
        std::cerr << "Could not open source: " << cfg.source << "\n";
        return 1;
    }

    // Without a model the app still runs and shows frames, so capture can be tested alone.
    std::unique_ptr<fb::Detector> detector = fb::makeDetector(cfg.backend, cfg.modelPath);
    if (!detector) std::cerr << "No detector loaded. Showing frames only.\n";

    fb::Tracker tracker(cfg.tracker);
    fb::LatestValue<fb::Frame> frames;
    fb::LatestValue<fb::Target> targets;

    // Capture thread: newest frame always wins.
    std::atomic<bool> running{true};
    std::thread captureThread([&] {
        fb::Frame f;
        while (running && capture.read(f)) frames.put(f);
        running = false;
        frames.close();
    });

    std::unique_ptr<fb::LinkThread> link;
    if (!cfg.port.empty()) {
        link = std::make_unique<fb::LinkThread>(cfg.port, cfg.mode, targets);
        link->start();
    }

    // Main thread: detect, filter, track, aim, debug view.
    fb::Frame frame;
    fb::TimeUs windowStart = fb::nowUs();
    int framesInWindow = 0;
    double fps = 0.0;

    for (;;) {
        if (!frames.waitNew(frame, 100)) {
            if (!running) break;  // end of video or camera closed
            continue;
        }

        std::vector<fb::Detection> dets;
        if (detector) {
            dets = fb::filterDetections(detector->detect(frame.image), cfg.filter, frame.image.size());
        }
        std::vector<fb::Track> tracks = tracker.update(dets, frame.captureUs);
        fb::markPlayers(tracks, cfg.filter);
        const fb::Target target =
            fb::computeTarget(tracks, frame.image.size(), frame.captureUs, cfg.aim);
        targets.put(target);

        ++framesInWindow;
        const double elapsed = (fb::nowUs() - windowStart) / 1e6;
        if (elapsed >= 1.0) {
            fps = framesInWindow / elapsed;
            framesInWindow = 0;
            windowStart = fb::nowUs();
            std::printf("FPS: %.1f\n", fps);
        }

        if (!cfg.headless) {
            fb::ViewInfo info{fps, link ? link->picoStatus() : "no port"};
            if (!fb::showDebugView(frame, dets, tracks, target, info)) break;
        }
    }

    running = false;
    if (link) link->stop();
    captureThread.join();
    std::cout << "Done\n";
    return 0;
}
