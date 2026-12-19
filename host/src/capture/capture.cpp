#include "capture/capture.hpp"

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
    return cap_.open(source);
}

bool Capture::read(Frame& out) {
    if (!cap_.read(out.image)) return false;
    // Taken after read() returns. The real exposure was a few ms earlier;
    // measure that once and subtract it here.
    out.captureUs = nowUs();
    out.index = nextIndex_++;
    return true;
}

double Capture::fps() const { return cap_.get(cv::CAP_PROP_FPS); }

}  // namespace fb
