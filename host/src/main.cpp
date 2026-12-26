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
#include "settings.hpp"
#include "track/camera_motion.hpp"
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
                 "                 [--fov <degrees>] [--floor-line] [--headless]\n";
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
        } else if (arg == "--floor-line") {
            cfg.floorLine = true;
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

    if (cfg.floorLine) {
        cfg.filter.floorLineFrac = fb::loadSettings(cfg.settingsPath).floorLineFrac;
    }

    fb::Capture capture;
    if (!capture.open(cfg.source, cfg.width, cfg.height, cfg.fps)) {
        std::cerr << "Could not open source: " << cfg.source << "\n";
        return 1;
    }

    // Without a model the app still runs and shows frames, so capture can be tested alone.
    std::unique_ptr<fb::Detector> detector = fb::makeDetector(cfg.backend, cfg.modelPath);
    if (!detector) std::cerr << "No detector loaded. Showing frames only.\n";

    fb::CameraMotion cameraMotion;
    fb::Tracker tracker(cfg.tracker);
    fb::Aimer aimer(cfg.aim);
    fb::LatestValue<fb::Frame> frames;
    fb::LatestValue<fb::Target> targets;

    // Capture thread: newest frame always wins.
    std::atomic<bool> running{true};
    std::thread captureThread([&] {
        fb::Frame f;
        // Move, not copy: a copied cv::Mat shares its pixels, and the next read would
        // overwrite the frame the main thread is working on.
        while (running && capture.read(f)) frames.put(std::move(f));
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
    double detectMs = 0.0;
    fb::TimeUs detectUsInWindow = 0;
    fb::TimeUs trackUsInWindow = 0;

    for (;;) {
        if (!frames.waitNew(frame, 100)) {
            if (!running) break;  // end of video or camera closed
            continue;
        }

        std::vector<fb::Detection> dets;
        if (detector) {
            const fb::TimeUs start = fb::nowUs();
            dets = detector->detect(frame.image);
            detectUsInWindow += fb::nowUs() - start;
            dets = fb::filterDetections(dets, cfg.filter, frame.image.size());
        }
        const fb::TimeUs trackStart = fb::nowUs();
        fb::addJerseyColors(frame.image, dets);
        const cv::Matx33d motion = cameraMotion.update(frame.image, dets);
        std::vector<fb::Track> tracks = tracker.update(dets, motion);
        trackUsInWindow += fb::nowUs() - trackStart;
        fb::markPlayers(tracks, cfg.filter, frame.image.size());
        const fb::Target target =
            aimer.update(tracks, frame.image.size(), frame.captureUs, motion);
        targets.put(target);

        ++framesInWindow;
        const double elapsed = (fb::nowUs() - windowStart) / 1e6;
        if (elapsed >= 1.0) {
            fps = framesInWindow / elapsed;
            detectMs = detectUsInWindow / 1000.0 / framesInWindow;
            const double trackMs = trackUsInWindow / 1000.0 / framesInWindow;
            trackUsInWindow = 0;
            framesInWindow = 0;
            detectUsInWindow = 0;
            windowStart = fb::nowUs();
            int people = 0;
            for (const auto& t : tracks) people += t.id > 0 && t.missed == 0;
            std::printf("FPS: %.1f  detect: %.1f ms  track: %.1f ms  people: %d\n", fps, detectMs,
                        trackMs, people);
            std::fflush(stdout);
        }

        if (!cfg.headless) {
            fb::ViewInfo info{fps, detectMs, link ? link->picoStatus() : "no port",
                              cfg.floorLine, cfg.filter.floorLineFrac};
            const fb::ViewInput input = fb::showDebugView(frame, dets, tracks, target, info);
            if (input.quit) break;
            if (input.floorChanged) {
                cfg.filter.floorLineFrac = input.floorLineFrac;
                if (!fb::saveSettings(cfg.settingsPath, {input.floorLineFrac})) {
                    std::cerr << "Could not save " << cfg.settingsPath << "\n";
                }
            }
        }
    }

    running = false;
    if (link) link->stop();
    captureThread.join();
    std::cout << "Done\n";
    return 0;
}
