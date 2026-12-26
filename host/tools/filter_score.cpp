// Scores who the aim follows: do refs and background people count, and are players left out?
//
//   ./build/filter_score [setting=value ...]     from the host/ folder
//
// Settings are listed in applySetting(), such as judgeAgeS=5, to try an idea without building.
//
// data/id_labels/<name>.people says who every tracked person is, one box per line:
// frame x y width height kind, where kind is P (player), R (ref) or B (background). The boxes
// come from the detector, so they are found again whatever the tracker does.
//
//   refs in    share of the refs that count toward the aim
//   backgr in  share of the background people that count as much as a player
//   lost       share of the players who do not count, or only a little
//   fast in    share of the players running fast (over 2.5 box heights a second) who stay within
//              half a picture width of the aim
//   aim off    how far the aim is from where it would be if only the players counted, in degrees
//              of a 78 degree picture: on average, and the share of frames where it is over 5
//
// Stretches marked "tune" are for trying settings. "check" and "new" are for judging the final
// choice, so do not pick settings by them.
#include "aim/aim.hpp"
#include "replay.hpp"

#include <cstdio>
#include <iostream>
#include <thread>

namespace {

using namespace replay;

constexpr int kRuns = 10;

struct Score {
    double refs = 0, refsIn = 0, background = 0, backgroundIn = 0, players = 0, lost = 0;
    double fast = 0, fastIn = 0, frames = 0, off = 0, farOff = 0;
    void add(const Score& o) {
        refs += o.refs; refsIn += o.refsIn; background += o.background;
        backgroundIn += o.backgroundIn; players += o.players; lost += o.lost;
        fast += o.fast; fastIn += o.fastIn; frames += o.frames; off += o.off; farOff += o.farOff;
    }
};

bool applySetting(const std::string& arg, fb::Config& c) {
    const size_t eq = arg.find('=');
    if (eq == std::string::npos) return false;
    const std::string name = arg.substr(0, eq);
    const float v = std::stof(arg.substr(eq + 1));
    const std::map<std::string, float*> floats = {{"refStripes", &c.tracker.refStripes},
                                                  {"notRefStripes", &c.tracker.notRefStripes},
                                                  {"judgeAgeS", &c.filter.judgeAgeS},
                                                  {"minTravel", &c.filter.minTravel},
                                                  {"feetCutFrac", &c.filter.feetCutFrac},
                                                  {"idleWeight", &c.aim.idleWeight}};
    if (floats.count(name)) *floats.at(name) = v;
    else if (name == "refFrames") c.tracker.refFrames = static_cast<int>(v);
    else return false;
    return true;
}

std::map<int, std::vector<Label>> readPeople(const std::string& path) {
    std::map<int, std::vector<Label>> out;
    std::ifstream in(path);
    int frame;
    Label l;
    while (in >> frame >> l.box.x >> l.box.y >> l.box.width >> l.box.height >> l.player)
        out[frame].push_back(l);
    return out;
}

Score score(const Clip& clip, const std::map<int, std::vector<Label>>& people, const fb::Config& cfg,
            int runNumber) {
    const cv::Size frame(1280, 720);
    fb::Tracker tracker(cfg.tracker);
    Shake shake(runNumber);
    Score score;
    for (size_t i = 0; i < clip.frames.size(); ++i) {
        std::vector<fb::Track> tracks =
            tracker.update(shake(clip.frames[i].dets), clip.frames[i].motion, clip.dt);
        fb::assignRoles(tracks, cfg.filter, frame);
        const auto labels = people.find(static_cast<int>(i));
        if (labels == people.end()) continue;

        std::vector<fb::Track> onlyPlayers;
        for (fb::Track& t : tracks) {
            if (t.id < 0 || t.missed > 0) continue;
            char kind = 0;
            float best = 0.5f;
            for (const Label& l : labels->second) {
                const float overlap = fb::iou(t.box, l.box);
                if (overlap > best) {
                    best = overlap;
                    kind = l.player[0];
                }
            }
            const bool full = t.role == fb::Role::Player;
            if (kind == 'R') {
                ++score.refs;
                score.refsIn += full;
            } else if (kind == 'B') {
                ++score.background;
                score.backgroundIn += full;
            } else if (kind == 'P') {
                ++score.players;
                score.lost += !full;
                fb::Track player = t;
                player.role = fb::Role::Player;
                onlyPlayers.push_back(player);
            } else {
                t.missed = 1;  // nobody knows who this is, so leave them out of both aims
            }
        }
        const fb::Target now = fb::computeTarget(tracks, frame, 0, cfg.aim);
        const fb::Target ideal = fb::computeTarget(onlyPlayers, frame, 0, cfg.aim);
        if (!ideal.hasPlayers) continue;
        for (const fb::Track& t : onlyPlayers) {
            if (std::abs(t.speedX) < 2.5f) continue;
            ++score.fast;
            score.fastIn += now.hasPlayers &&
                            std::abs(t.box.x + t.box.width / 2 - now.xPx) < frame.width / 2;
        }
        const float off = now.hasPlayers ? std::abs(now.offsetDeg - ideal.offsetDeg) : 0.f;
        ++score.frames;
        score.off += off;
        score.farOff += off > 5.f;
    }
    return score;
}

void print(const std::string& name, const Score& s) {
    std::printf("%-12s", name.c_str());
    const std::pair<double, double> shares[] = {
        {s.refsIn, s.refs}, {s.backgroundIn, s.background}, {s.lost, s.players}, {s.fastIn, s.fast}};
    for (const auto& [part, all] : shares) {
        if (all > 0) std::printf(" %8.1f%%", 100 * part / all);
        else std::printf(" %9s", "-");  // nobody like that in the stretch
    }
    const double frames = std::max(1.0, s.frames);
    std::printf(" %9.2f %8.1f%%\n", s.off / frames, 100 * s.farOff / frames);
}

}  // namespace

int main(int argc, char** argv) {
    const std::string data = "data";
    fb::Config cfg;
    for (int i = 1; i < argc; ++i) {
        if (!applySetting(argv[i], cfg)) {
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
            const auto people = readPeople(data + "/id_labels/" + stretches[i].name + ".people");
            for (int r = 0; r < kRuns; ++r) scores[i].add(score(clip, people, cfg, r));
        });
    for (auto& t : threads) t.join();

    std::printf("%-12s %9s %9s %9s %9s %9s %9s\n", "stretch", "refs in", "backgr in", "lost",
                "fast in", "aim off", "over 5");
    std::map<std::string, Score> total;
    for (size_t i = 0; i < stretches.size(); ++i) {
        print(stretches[i].name, scores[i]);
        total[stretches[i].use].add(scores[i]);
    }
    for (const auto& [use, s] : total) print("all " + use, s);
}
