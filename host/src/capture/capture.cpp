#include "capture/capture.hpp"

#include <chrono>
#include <thread>

namespace fb {

namespace {

bool isNumber(const std::string& s) {
    return !s.empty() && s.find_first_not_of("0123456789") == std::string::npos;
}

}  // namespace

bool Capture::open(const std::string& source, int width, int height, int fps) {
    if (isNumber(source)) {
        if (!cap_.open(std::stoi(source))) return false;
        // Cameras may ignore these. Check what you got with fps() and the frame size.
        cap_.set(cv::CAP_PROP_FRAME_WIDTH, width);
        cap_.set(cv::CAP_PROP_FRAME_HEIGHT, height);
        cap_.set(cv::CAP_PROP_FPS, fps);
        return true;
    }
    if (!cap_.open(source)) return false;
    const double fileFps = this->fps();
    filePeriodUs_ = fileFps > 0.0 ? 1e6 / fileFps : 0.0;
    return true;
}

bool Capture::read(Frame& out) {
    if (!cap_.read(out.image)) return false;
    if (filePeriodUs_ > 0.0) {
        if (nextIndex_ == 0) fileStartUs_ = nowUs();
        const TimeUs due = fileStartUs_ + static_cast<TimeUs>(nextIndex_ * filePeriodUs_);
        const TimeUs wait = due - nowUs();
        if (wait > 0) std::this_thread::sleep_for(std::chrono::microseconds(wait));
    }
    // Taken after read() returns. The real exposure was a few ms earlier;
    // measure that once and subtract it here.
    out.captureUs = nowUs();
    out.index = nextIndex_++;
    return true;
}

double Capture::fps() const { return cap_.get(cv::CAP_PROP_FPS); }

}  // namespace fb
