// Shared by the score tools: loads the labeled stretches of video, with the detector's boxes and
// the camera motion of every frame. The detector is slow, so its results are saved in
// data/id_cache/ the first time.
#pragma once

#include "config.hpp"
#include "detect/detector.hpp"
#include "detect/reid.hpp"
#include "filter/filters.hpp"
#include "track/camera_motion.hpp"
#include "track/tracker.hpp"

#include <opencv2/videoio.hpp>

#include <filesystem>
#include <fstream>
#include <map>
#include <memory>
#include <random>
#include <sstream>
#include <string>
#include <vector>

namespace replay {

constexpr int kPrintSize = 512;

struct Stretch {
    std::string name, video, use;
    double start = 0, length = 0;
};

struct FrameData {
    std::vector<fb::Detection> dets;
    cv::Matx33d motion = cv::Matx33d::eye();
};

struct Label {
    cv::Rect2f box;
    std::string player;
};

inline std::vector<Stretch> readStretches(const std::string& path) {
    std::vector<Stretch> out;
    std::ifstream in(path);
    for (std::string line; std::getline(in, line);) {
        if (line.empty() || line[0] == '#') continue;
        Stretch s;
        std::istringstream ss(line);
        ss >> s.name >> std::ws;
        std::string start, length;
        std::getline(ss, s.video, '|');
        std::getline(ss, start, '|');
        std::getline(ss, length, '|');
        std::getline(ss, s.use);
        s.start = std::stod(start);
        s.length = std::stod(length);
        out.push_back(s);
    }
    return out;
}

inline bool loadCache(const std::string& path, std::vector<FrameData>& frames) {
    std::ifstream in(path);
    size_t n = 0;
    while (in >> n) {
        FrameData f;
        for (double& v : f.motion.val) in >> v;
        for (size_t i = 0; i < n; ++i) {
            fb::Detection d;
            in >> d.box.x >> d.box.y >> d.box.width >> d.box.height >> d.score;
            f.dets.push_back(d);
        }
        if (!in) return false;
        frames.push_back(f);
    }
    return !frames.empty();
}

struct Clip {
    std::vector<FrameData> frames;  // boxes with their shirt colors filled in, and the camera motion
    std::map<int, std::vector<Label>> labels;
    float dt = 1.f / 30.f;
};

inline Clip load(const Stretch& s, const std::string& data, const fb::Config& cfg) {
    Clip clip;
    std::ifstream in(data + "/id_labels/" + s.name + ".txt");
    int frame;
    Label l;
    while (in >> frame >> l.box.x >> l.box.y >> l.box.width >> l.box.height >> l.player)
        clip.labels[frame].push_back(l);

    cv::VideoCapture video(data + "/" + s.video);
    const double fps = video.get(cv::CAP_PROP_FPS);
    video.set(cv::CAP_PROP_POS_MSEC, s.start * 1000);
    clip.dt = static_cast<float>(1 / fps);
    const size_t count = static_cast<size_t>(s.length * fps);

    const std::string cachePath = data + "/id_cache/" + s.name + ".txt";
    const bool cached = loadCache(cachePath, clip.frames) && clip.frames.size() == count;
    std::unique_ptr<fb::Detector> detector;
    std::ofstream cache;
    fb::CameraMotion cameraMotion;
    if (!cached) {
        clip.frames.clear();
        detector = fb::makeDetector("dnn", cfg.modelPath);
        cache.open(cachePath);
        cache.precision(12);
    }
    // Prints are saved as raw numbers, 512 per box, for the boxes the network looks at.
    const std::string printPath = data + "/id_cache/" + s.name + ".prints";
    std::ifstream printsIn;
    std::ofstream printsOut;
    fb::ReId reid;
    if (!cfg.reidPath.empty()) {
        if (cached) printsIn.open(printPath, std::ios::binary);
        if (!printsIn.is_open()) {
            if (!reid.load(cfg.reidPath)) std::exit(1);
            printsOut.open(printPath + ".part", std::ios::binary);
        }
    }
    cv::Mat image;
    for (size_t i = 0; i < count && video.read(image); ++i) {
        if (!cached) {
            FrameData f;
            f.dets = fb::filterDetections(detector->detect(image), cfg.filter, image.size());
            f.motion = cameraMotion.update(image, f.dets);
            cache << f.dets.size();
            for (double v : f.motion.val) cache << ' ' << v;
            cache << '\n';
            for (const auto& d : f.dets)
                cache << d.box.x << ' ' << d.box.y << ' ' << d.box.width << ' ' << d.box.height
                      << ' ' << d.score << '\n';
            clip.frames.push_back(f);
        }
        std::vector<fb::Detection>& dets = clip.frames[i].dets;
        fb::describeShirts(image, dets);
        if (cfg.reidPath.empty() || i % cfg.reidEvery != 0) continue;
        if (printsOut.is_open()) reid.describe(image, dets);
        for (fb::Detection& d : dets) {
            char has = !d.print.empty();
            if (printsOut.is_open()) printsOut.write(&has, 1);
            else printsIn.read(&has, 1);
            if (!has) continue;
            d.print.resize(kPrintSize);
            char* numbers = reinterpret_cast<char*>(d.print.data());
            if (printsOut.is_open()) printsOut.write(numbers, kPrintSize * sizeof(float));
            else printsIn.read(numbers, kPrintSize * sizeof(float));
        }
    }
    if (printsOut.is_open()) {
        printsOut.close();
        std::filesystem::rename(printPath + ".part", printPath);
    }
    return clip;
}

// One missed box can change every track after it, so a single run is partly luck. Each stretch
// is replayed a few times with tiny changes, and the numbers are averages. Run 0 uses the boxes
// as they are. The others move every box by about 1% and drop 2% of them.
class Shake {
public:
    explicit Shake(int run) : run_(run), random_(run) {}
    std::vector<fb::Detection> operator()(const std::vector<fb::Detection>& in) {
        std::vector<fb::Detection> out;
        for (fb::Detection d : in) {
            if (run_ > 0) {
                if (chance_(random_) < 0.02f) continue;
                d.box.x += shake_(random_) * d.box.width;
                d.box.y += shake_(random_) * d.box.height;
                d.box.width *= 1.f + shake_(random_);
                d.box.height *= 1.f + shake_(random_);
            }
            out.push_back(std::move(d));
        }
        return out;
    }

private:
    int run_;
    std::mt19937 random_;
    std::normal_distribution<float> shake_{0.f, 0.01f};
    std::uniform_real_distribution<float> chance_{0.f, 1.f};
};

}  // namespace replay
