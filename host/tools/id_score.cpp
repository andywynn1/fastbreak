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
#include "replay.hpp"

#include <algorithm>
#include <cstdio>
#include <iostream>
#include <thread>

namespace {

using namespace replay;

constexpr int kRuns = 20;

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

struct Score {
    double labels = 0, right = 0, newId = 0, jumps = 0, ids = 0, players = 0, lost = 0;
    void add(const Score& o) {
        labels += o.labels; right += o.right; newId += o.newId; jumps += o.jumps;
        ids += o.ids; players += o.players; lost += o.lost;
    }
};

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

Score score(const Clip& clip, const fb::TrackerConfig& cfg, int runNumber) {
    fb::Tracker tracker(cfg);
    Shake shake(runNumber);
    std::map<std::string, std::map<int, int>> counts;  // player -> ID -> sightings
    std::map<std::string, int> lastId;
    std::map<int, std::string> lastPlayer;
    Score score;
    for (size_t i = 0; i < clip.frames.size(); ++i) {
        const auto& tracks = tracker.update(shake(clip.frames[i].dets), clip.frames[i].motion, clip.dt);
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
    std::vector<Stretch> stretches = readStretches(data + "/id_labels/stretches.txt");
    // Some stretches only have labels for filter_score.
    stretches.erase(std::remove_if(stretches.begin(), stretches.end(), [&](const Stretch& s) {
        return !std::filesystem::exists(data + "/id_labels/" + s.name + ".txt");
    }), stretches.end());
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
