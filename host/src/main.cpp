// Fastbreak host app.
// Threads: capture -> main (detect, filter, track, aim, debug view) -> serial.
// See docs/architecture.md.

#include "capture/capture.hpp"
#include "config.hpp"
#include "core/latest_value.hpp"
#include "core/stage_timer.hpp"
#include "debug/view.hpp"
#include "detect/detector.hpp"
#include "detect/reid.hpp"
#include "filter/filters.hpp"
#include "link/link_thread.hpp"
#include "settings.hpp"
#include "track/camera_motion.hpp"
#include "track/roster.hpp"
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
                 "                 [--fov <degrees>] [--floor-line] [--headless] [--reid]\n";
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
        } else if (arg == "--reid") {
            cfg.reidPath = "models/yolo26n-reid.onnx";
        } else if (arg == "--headless") {
            cfg.headless = true;
        } else {
            return false;
        }
    }
    return true;
}

void printStage(const char* name, const fb::StageTimer& timer) {
    const fb::StageTimer::Summary s = timer.summary();
    if (s.count == 0) return;
    std::printf("%-18s %8.1f %8.1f %8.1f\n", name, s.typicalMs, s.slowMs, s.worstMs);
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

    std::unique_ptr<fb::ReId> reid;
    if (!cfg.reidPath.empty()) {
        reid = std::make_unique<fb::ReId>();
        if (!reid->load(cfg.reidPath)) return 1;
    }

    fb::CameraMotion cameraMotion;
    fb::Tracker tracker(cfg.tracker);
    fb::Roster roster;
    int selectedId = 0;  // person clicked in the window
    fb::Controls controls;  // the start and stop bar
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
        link->setFollowing(cfg.headless);  // no window means no start button
        link->start();
    }

    // Main thread: detect, filter, track, aim, debug view.
    fb::Frame frame;
    fb::TimeUs windowStart = fb::nowUs();
    int framesInWindow = 0;
    double fps = 0.0;
    double detectMs = 0.0;
    fb::StageTimer waitTime, detectTime, reidTime, trackTime, aimTime, viewTime, totalTime;
    fb::TimeUs lastCaptureUs = 0;
    uint64_t firstIndex = 0, lastIndex = 0, handled = 0;

    for (;;) {
        if (!frames.waitNew(frame, 100)) {
            if (!running) break;  // end of video or camera closed
            continue;
        }

        if (handled++ == 0) firstIndex = frame.index;
        lastIndex = frame.index;

        // Each lap() is the time since the one before it.
        fb::TimeUs mark = fb::nowUs();
        waitTime.add(mark - frame.captureUs);
        auto lap = [&mark](fb::StageTimer& stage) {
            const fb::TimeUs now = fb::nowUs();
            stage.add(now - mark);
            mark = now;
        };

        std::vector<fb::Detection> dets;
        if (detector) {
            dets = detector->detect(frame.image);
            dets = fb::filterDetections(dets, cfg.filter, frame.image.size());
        }
        lap(detectTime);
        if (reid) {
            if (handled % cfg.reidEvery == 0) reid->describe(frame.image, dets);
            lap(reidTime);
        }
        fb::describeShirts(frame.image, dets);
        const cv::Matx33d motion = cameraMotion.update(frame.image, dets);
        const float dt = handled > 1 ? (frame.captureUs - lastCaptureUs) / 1e6f : 0.05f;
        lastCaptureUs = frame.captureUs;
        std::vector<fb::Track> tracks = tracker.update(dets, motion, dt);
        lap(trackTime);
        fb::assignRoles(tracks, cfg.filter, frame.image.size());
        roster.apply(tracks);
        const fb::Target target =
            aimer.update(tracks, frame.image.size(), frame.captureUs, motion);
        targets.put(target);
        lap(aimTime);
        totalTime.add(mark - frame.captureUs);

        ++framesInWindow;
        const double elapsed = (fb::nowUs() - windowStart) / 1e6;
        if (elapsed >= 1.0) {
            fps = framesInWindow / elapsed;
            detectMs = detectTime.takeWindowMs();
            framesInWindow = 0;
            windowStart = fb::nowUs();
            int people = 0;
            for (const auto& t : tracks) people += t.id > 0 && t.missed == 0;
            std::printf("FPS %.1f | wait %.1f  detect %.1f  track %.1f  aim %.1f  view %.1f | "
                        "camera to angle %.1f ms | people %d\n",
                        fps, waitTime.takeWindowMs(), detectMs, trackTime.takeWindowMs(),
                        aimTime.takeWindowMs(), viewTime.takeWindowMs(), totalTime.takeWindowMs(),
                        people);
            std::fflush(stdout);
        }

        if (!cfg.headless) {
            fb::ViewInfo info{fps, detectMs, link ? link->picoStatus() : "no port",
                              cfg.floorLine, cfg.filter.floorLineFrac, selectedId};
            const fb::ViewInput input =
                fb::showDebugView(frame, dets, tracks, target, info, controls, link.get());
            lap(viewTime);
            if (input.quit) break;
            controls.apply(input.action, link.get());
            if (input.clicked) selectedId = fb::idAtPoint(tracks, input.click);
            if (input.player >= 0 && selectedId > 0) {
                roster.assign(selectedId, input.player);
                selectedId = 0;
            }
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

    std::printf("\n%-18s %8s %8s %8s  (ms)\n", "stage", "typical", "slow 5%", "worst");
    printStage("wait for a turn", waitTime);
    printStage("detect", detectTime);
    printStage("re-ID", reidTime);
    printStage("track", trackTime);
    printStage("filter and aim", aimTime);
    printStage("debug view", viewTime);
    printStage("camera to angle", totalTime);
    if (link) printStage("camera to USB", link->latency());
    if (handled > 0) {
        const uint64_t captured = lastIndex - firstIndex + 1;
        std::printf("Used %llu of %llu frames. The rest were skipped to stay on the newest one.\n",
                    static_cast<unsigned long long>(handled),
                    static_cast<unsigned long long>(captured));
    }
    return 0;
}
