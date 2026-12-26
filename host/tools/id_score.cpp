// Scores how well the tracker keeps player IDs, against hand labels.
//
//   ./build/id_score [--reid] [setting=value ...]     from the host/ folder
//
// --reid gives the tracker the re-ID network's prints, like the app does with the same option.
//
// Settings are the ones in TrackerConfig, to try an idea without building again, such as
// maxMissed=60. See the list in applySetting().
//
// data/id_labels/stretches.txt lists the stretches of video. <name>.txt has the labels, one
// sighting per line: frame x y width height player. The detector is slow, so its boxes and the
// camera motion are saved in data/id_cache/ the first time. Delete that folder after changing
// the detector or the camera motion.
//
//   right    share of sightings where the player has "their" ID (each player gets one ID and
//            each ID one player, matched up in the best way, like the IDF1 score)
//   new ID   times a player's ID changed since the last sighting
//   jumps    times an ID moved from one player to another. The worst kind: nothing looks wrong
//   IDs      different IDs used on labeled players (the ideal is the number of players)
//   lost     sightings with no track
//
// Stretches marked "tune" are for trying settings. "check" is for judging the final choice, so
// do not pick settings by it.
#include "config.hpp"
#include "detect/detector.hpp"
#include "detect/reid.hpp"
#include "filter/filters.hpp"
#include "track/camera_motion.hpp"
#include "track/tracker.hpp"

#include <opencv2/videoio.hpp>

#include <algorithm>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <random>
#include <sstream>
#include <thread>

namespace {

// One missed box can change every ID after it, so a single run is partly luck. Each stretch is
// replayed this many times with tiny changes, and the numbers are averages.
constexpr int kRuns = 20;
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

struct Score {
    double labels = 0, right = 0, newId = 0, jumps = 0, ids = 0, players = 0, lost = 0;
    void add(const Score& o) {
        labels += o.labels; right += o.right; newId += o.newId; jumps += o.jumps;
        ids += o.ids; players += o.players; lost += o.lost;
    }
};

bool applySetting(const std::string& arg, fb::TrackerConfig& c) {
    const size_t eq = arg.find('=');
    if (eq == std::string::npos) return false;
    const std::string name = arg.substr(0, eq);
    const float v = std::stof(arg.substr(eq + 1));
    const std::map<std::string, float*> floats = {{"highScore", &c.highScore},
                                                  {"lowScore", &c.lowScore},
                                                  {"matchIou", &c.matchIou},
                                                  {"maxColorDiff", &c.maxColorDiff},
                                                  {"colorWeight", &c.colorWeight},
                                                  {"maxPrintDiff", &c.maxPrintDiff},
                                                  {"printWeight", &c.printWeight},
                                                  {"memoryS", &c.memoryS},
                                                  {"recallS", &c.recallS},
                                                  {"recallDiff", &c.recallDiff},
                                                  {"recallMargin", &c.recallMargin},
                                                  {"recallSpeed", &c.recallSpeed}};
    const std::map<std::string, int*> ints = {{"maxMissed", &c.maxMissed},
                                              {"confirmFrames", &c.confirmFrames},
                                              {"recallPrints", &c.recallPrints}};
    if (floats.count(name)) *floats.at(name) = v;
    else if (ints.count(name)) *ints.at(name) = static_cast<int>(v);
    else return false;
    return true;
}

std::vector<Stretch> readStretches(const std::string& path) {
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

bool loadCache(const std::string& path, std::vector<FrameData>& frames) {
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

// Best total over all ways to give each player a different ID (or none).
int bestMatch(const std::vector<std::map<int, int>>& counts) {
    const int n = static_cast<int>(counts.size());
    std::map<int, std::vector<std::pair<int, int>>> byId;
    for (int p = 0; p < n; ++p)
        for (auto [id, c] : counts[p]) byId[id].push_back({p, c});
    std::vector<int> best(1 << n, 0);  // by set of players already matched
    for (const auto& [id, options] : byId) {
        std::vector<int> next = best;
        for (int set = 0; set < (1 << n); ++set)
            for (auto [p, c] : options)
                if (!(set >> p & 1)) next[set | 1 << p] = std::max(next[set | 1 << p], best[set] + c);
        best = next;
    }
    return *std::max_element(best.begin(), best.end());
}

struct Clip {
    std::vector<FrameData> frames;  // boxes with their shirt colors filled in, and the camera motion
    std::map<int, std::vector<Label>> labels;
    float dt = 1.f / 30.f;
};

Clip load(const Stretch& s, const std::string& data, const fb::Config& cfg) {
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

// Run 0 uses the boxes as they are. The others move every box by about 1% and drop 2% of them.
Score score(const Clip& clip, const fb::TrackerConfig& cfg, int runNumber) {
    fb::Tracker tracker(cfg);
    std::mt19937 random(runNumber);
    std::normal_distribution<float> shake(0.f, 0.01f);
    std::uniform_real_distribution<float> chance(0.f, 1.f);
    std::map<std::string, std::map<int, int>> counts;  // player -> ID -> sightings
    std::map<std::string, int> lastId;
    std::map<int, std::string> lastPlayer;
    Score score;
    for (size_t i = 0; i < clip.frames.size(); ++i) {
        std::vector<fb::Detection> dets;
        for (fb::Detection d : clip.frames[i].dets) {
            if (runNumber > 0) {
                if (chance(random) < 0.02f) continue;
                d.box.x += shake(random) * d.box.width;
                d.box.y += shake(random) * d.box.height;
                d.box.width *= 1.f + shake(random);
                d.box.height *= 1.f + shake(random);
            }
            dets.push_back(std::move(d));
        }
        const auto& tracks = tracker.update(dets, clip.frames[i].motion, clip.dt);
        const auto found = clip.labels.find(static_cast<int>(i));
        if (found == clip.labels.end()) continue;
        for (const Label& l : found->second) {
            ++score.labels;
            int id = 0;
            float best = 0.5f;
            for (const auto& t : tracks) {
                const float overlap = fb::iou(t.box, l.box);
                if (t.id > 0 && t.missed == 0 && overlap > best) {
                    best = overlap;
                    id = t.id;
                }
            }
            auto& mine = counts[l.player];
            if (id == 0) {
                ++score.lost;
                continue;
            }
            ++mine[id];
            if (lastId.count(l.player) && lastId[l.player] != id) ++score.newId;
            lastId[l.player] = id;
            if (lastPlayer.count(id) && lastPlayer[id] != l.player) ++score.jumps;
            lastPlayer[id] = l.player;
        }
    }
    std::vector<std::map<int, int>> list;
    for (const auto& [player, ids] : counts) list.push_back(ids);
    score.players = static_cast<int>(list.size());
    score.ids = static_cast<int>(lastPlayer.size());
    score.right = bestMatch(list);
    return score;
}

void print(const std::string& name, const Score& s) {
    std::printf("%-12s %5.1f%% %8.1f %8.1f %6.1f / %-3.0f %6.1f %8.0f\n", name.c_str(),
                100.0 * s.right / std::max(1.0, s.labels), s.newId / kRuns, s.jumps / kRuns,
                s.ids / kRuns, s.players / kRuns, s.lost / kRuns, s.labels / kRuns);
}

}  // namespace

int main(int argc, char** argv) {
    const std::string data = "data";
    fb::Config cfg;
    for (int i = 1; i < argc; ++i) {
        if (std::string(argv[i]) == "--reid") {
            cfg.reidPath = "models/yolo26n-reid.onnx";
        } else if (!applySetting(argv[i], cfg.tracker)) {
            std::cerr << "Unknown setting: " << argv[i] << "\n";
            return 1;
        }
    }
    const std::vector<Stretch> stretches = readStretches(data + "/id_labels/stretches.txt");
    if (stretches.empty()) {
        std::cerr << "No stretches in " << data << "/id_labels/stretches.txt\n";
        return 1;
    }
    std::filesystem::create_directories(data + "/id_cache");

    std::vector<Score> scores(stretches.size());
    std::vector<std::thread> threads;
    for (size_t i = 0; i < stretches.size(); ++i)
        threads.emplace_back([&, i] { 
            const Clip clip = load(stretches[i], data, cfg);
            for (int r = 0; r < kRuns; ++r) scores[i].add(score(clip, cfg.tracker, r));
         });
    for (auto& t : threads) t.join();

    std::printf("%-12s %6s %8s %8s %12s %6s %8s\n", "stretch", "right", "new ID", "jumps",
                "IDs/players", "lost", "labels");
    std::map<std::string, Score> total;
    for (size_t i = 0; i < stretches.size(); ++i) {
        print(stretches[i].name, scores[i]);
        total[stretches[i].use].add(scores[i]);
    }
    for (const auto& [use, s] : total) print("all " + use, s);
    return 0;
}
