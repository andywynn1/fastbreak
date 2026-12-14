// Fastbreak host app.
// Step 2: open a video file or camera, show the frames, and print the FPS.

#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>

#include <chrono>
#include <cstdio>
#include <iostream>
#include <string>

namespace {

struct Options {
    std::string source = "0";  // camera index or path to a video file
    std::string port;          // Pico serial port, used in a later step
    bool headless = false;     // no window, just print FPS
};

void printUsage() {
    std::cout << "Usage: fastbreak [--source <camera index | video file>] "
                 "[--port <serial port>] [--headless]\n";
}

bool parseArgs(int argc, char** argv, Options& opt) {
    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if (arg == "--source" && i + 1 < argc) {
            opt.source = argv[++i];
        } else if (arg == "--port" && i + 1 < argc) {
            opt.port = argv[++i];
        } else if (arg == "--headless") {
            opt.headless = true;
        } else {
            printUsage();
            return false;
        }
    }
    return true;
}

bool isNumber(const std::string& s) {
    return !s.empty() && s.find_first_not_of("0123456789") == std::string::npos;
}

bool openSource(const std::string& source, cv::VideoCapture& cap) {
    if (isNumber(source)) {
        return cap.open(std::stoi(source));
    }
    return cap.open(source);
}

}  // namespace

int main(int argc, char** argv) {
    Options opt;
    if (!parseArgs(argc, argv, opt)) {
        return 1;
    }

    cv::VideoCapture cap;
    if (!openSource(opt.source, cap)) {
        std::cerr << "Could not open source: " << opt.source << "\n";
        return 1;
    }

    std::cout << "Opened " << opt.source << " at "
              << cap.get(cv::CAP_PROP_FRAME_WIDTH) << "x"
              << cap.get(cv::CAP_PROP_FRAME_HEIGHT) << "\n";

    using Clock = std::chrono::steady_clock;
    auto windowStart = Clock::now();
    int framesInWindow = 0;
    double fps = 0.0;

    cv::Mat frame;
    while (cap.read(frame)) {
        ++framesInWindow;
        double elapsed = std::chrono::duration<double>(Clock::now() - windowStart).count();
        if (elapsed >= 1.0) {
            fps = framesInWindow / elapsed;
            framesInWindow = 0;
            windowStart = Clock::now();
            std::printf("FPS: %.1f\n", fps);
        }

        if (!opt.headless) {
            char text[32];
            std::snprintf(text, sizeof(text), "FPS %.1f", fps);
            cv::putText(frame, text, {10, 30}, cv::FONT_HERSHEY_SIMPLEX, 0.8,
                        {0, 255, 0}, 2);
            cv::imshow("fastbreak", frame);
            int key = cv::waitKey(1);
            if (key == 'q' || key == 27) {  // q or Esc
                break;
            }
        }
    }

    std::cout << "Done\n";
    return 0;
}
