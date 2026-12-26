#include "track/tracker.hpp"

#include "track/camera_motion.hpp"

#include <opencv2/core/utility.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>

namespace fb {

float iou(const cv::Rect2f& a, const cv::Rect2f& b) {
    const float inter = (a & b).area();
    const float uni = a.area() + b.area() - inter;
    return uni > 0.f ? inter / uni : 0.f;
}

namespace {

// Average number of light/dark changes along the rows of a small image.
float changesPerRow(const cv::Mat& contrast) {
    constexpr float kMinContrast = 12.f;
    int changes = 0, rows = 0;
    for (int y = 6; y < contrast.rows - 6; y += 2, ++rows) {
        const float* p = contrast.ptr<float>(y);
        int last = 0;
        for (int x = 4; x < contrast.cols - 4; ++x) {
            const int now = p[x] > kMinContrast ? 1 : p[x] < -kMinContrast ? -1 : 0;
            if (now == 0 || now == last) continue;
            if (last != 0) ++changes;
            last = now;
        }
    }
    return static_cast<float>(changes) / rows;
}

float stripeScore(const cv::Mat& torso) {
    cv::Mat small, gray, local;
    cv::resize(torso, small, cv::Size(48, 48), 0, 0, cv::INTER_AREA);
    cv::cvtColor(small, gray, cv::COLOR_BGR2GRAY);
    gray.convertTo(gray, CV_32F);
    cv::GaussianBlur(gray, gray, cv::Size(3, 3), 0);
    cv::blur(gray, local, cv::Size(17, 17));
    const cv::Mat contrast = gray - local;
    return changesPerRow(contrast) - changesPerRow(contrast.t());
}

// Part of a box, given as shares of its size, cut to the frame.
cv::Rect partOf(const cv::Rect2f& b, float x, float y, float w, float h, cv::Size frame) {
    return cv::Rect(cv::Rect2f(b.x + x * b.width, b.y + y * b.height, w * b.width, h * b.height)) &
           cv::Rect(cv::Point(), frame);
}

}  // namespace

float printDiff(const std::vector<float>& a, const std::vector<float>& b) {
    if (a.empty() || a.size() != b.size()) return 0.f;
    float dot = 0.f, na = 0.f, nb = 0.f;
    for (size_t i = 0; i < a.size(); ++i) {
        dot += a[i] * b[i];
        na += a[i] * a[i];
        nb += b[i] * b[i];
    }
    return 1.f - dot / std::max(1e-6f, std::sqrt(na * nb));
}

void describeShirts(const cv::Mat& image, std::vector<Detection>& dets) {
    // One box per CPU core at a time.
    cv::parallel_for_(cv::Range(0, static_cast<int>(dets.size())), [&](const cv::Range& r) {
        for (int i = r.start; i < r.end; ++i) {
            Detection& d = dets[i];
            // The middle of the chest, to stay clear of arms and background.
            const cv::Rect chest = partOf(d.box, 0.3f, 0.2f, 0.4f, 0.25f, image.size());
            if (chest.area() > 0) {
                // Average first, then convert that one color. Much faster on big boxes.
                const cv::Mat mean(1, 1, CV_8UC3, cv::mean(image(chest)));
                cv::Mat lab;
                cv::cvtColor(mean, lab, cv::COLOR_BGR2Lab);
                d.color = lab.at<cv::Vec3b>(0, 0);
            }
            d.clear = d.box.x > 3 && d.box.y > 3 && d.box.x + d.box.width < image.cols - 3 &&
                      d.box.y + d.box.height < image.rows - 3;
            for (int j = 0; j < static_cast<int>(dets.size()) && d.clear; ++j) {
                if (j != i && dets[j].score > 0.3f &&
                    (dets[j].box & d.box).area() > 0.15f * d.box.area()) d.clear = false;
            }
            const cv::Rect torso = partOf(d.box, 0.2f, 0.17f, 0.6f, 0.3f, image.size());
            if (torso.width > 3 && torso.height > 3) d.stripes = stripeScore(image(torso));
        }
    });
}

Tracker::Tracker(TrackerConfig cfg) : cfg_(cfg) {}

// Greedy: best score first (overlap, minus a bit for a different jersey color), each box and each track used once.
void Tracker::match(const std::vector<Detection>& dets, const std::vector<int>& detIdx,
                    const std::vector<int>& trackIdx, std::vector<bool>& detUsed,
                    std::vector<bool>& trackUsed) {
    struct Pair {
        float score;
        int det, track;
    };
    std::vector<Pair> pairs;
    for (int t : trackIdx) {
        for (int d : detIdx) {
            const float v = iou(tracks_[t].box, dets[d].box);
            if (v < cfg_.matchIou) continue;
            const cv::Vec3f &a = inner_[t].color, &b = dets[d].color;
            const bool known = a != cv::Vec3f() && b != cv::Vec3f();
            const float diff = known ? static_cast<float>(cv::norm(a - b)) : 0.f;
            if (diff > cfg_.maxColorDiff) continue;
            const float print = printDiff(inner_[t].print, dets[d].print);
            if (print > cfg_.maxPrintDiff) continue;
            pairs.push_back({v - cfg_.colorWeight * diff - cfg_.printWeight * print, d, t});
        }
    }
    std::sort(pairs.begin(), pairs.end(), [](const Pair& a, const Pair& b) { return a.score > b.score; });

    for (const Pair& p : pairs) {
        if (detUsed[p.det] || trackUsed[p.track]) continue;
        detUsed[p.det] = trackUsed[p.track] = true;
        Track& track = tracks_[p.track];
        track.box = inner_[p.track].filter.correct(dets[p.det].box);
        track.score = dets[p.det].score;
        track.missed = 0;
        // Plain average at first, then a slow one.
        const int seen = ++inner_[p.track].shirtsSeen;
        track.stripes += (dets[p.det].stripes - track.stripes) * std::max(0.1f, 1.f / seen);
        if (seen >= cfg_.refFrames) {
            track.refShirt = track.stripes > (track.refShirt ? cfg_.notRefStripes : cfg_.refStripes);
        }
        // Someone in front would mix their looks in, so learn from clear boxes only.
        if (dets[p.det].clear && !dets[p.det].print.empty()) {
            Inner& in = inner_[p.track];
            const float share = std::max(0.05f, 1.f / ++in.prints);
            in.print.resize(dets[p.det].print.size());
            for (size_t i = 0; i < in.print.size(); ++i) {
                in.print[i] += share * (dets[p.det].print[i] - in.print[i]);
            }
        }
        cv::Vec3f& color = inner_[p.track].color;
        color = color == cv::Vec3f() ? dets[p.det].color : 0.9f * color + 0.1f * dets[p.det].color;
    }
}

const std::vector<Track>& Tracker::update(const std::vector<Detection>& dets,
                                          const cv::Matx33d& motion, float dt) {
    time_ += dt;
    for (Missing& m : missing_) m.feet = movePoint(motion, m.feet);
    // 1. Undo the camera motion, then predict.
    for (size_t i = 0; i < tracks_.size(); ++i) {
        BoxKalman& filter = inner_[i].filter;
        const cv::Rect2f b = filter.box();
        filter.moveCenter(movePoint(motion, {b.x + b.width / 2, b.y + b.height / 2}));
        inner_[i].feet = movePoint(motion, inner_[i].feet);
        if (tracks_[i].missed > 0) filter.freezeSize();
        tracks_[i].box = filter.predict();
        ++tracks_[i].age;
        tracks_[i].ageS += dt;
        ++tracks_[i].missed;  // set back to 0 on a match
    }

    std::vector<int> high, low;
    for (int d = 0; d < static_cast<int>(dets.size()); ++d) {
        if (dets[d].score >= cfg_.highScore) high.push_back(d);
        else if (dets[d].score >= cfg_.lowScore) low.push_back(d);
    }
    std::vector<bool> detUsed(dets.size(), false), trackUsed(tracks_.size(), false);

    // 2. Confident boxes. Confirmed tracks pick first, so a new one can't steal their box.
    std::vector<int> confirmed, tentative;
    for (int t = 0; t < static_cast<int>(tracks_.size()); ++t) {
        (tracks_[t].id > 0 ? confirmed : tentative).push_back(t);
    }
    match(dets, high, confirmed, detUsed, trackUsed);
    match(dets, high, tentative, detUsed, trackUsed);

    // 3. Weak boxes, only for tracks seen in the last frame. An old track would grab junk.
    std::vector<int> recent;
    for (int t : confirmed) {
        if (!trackUsed[t] && tracks_[t].missed == 1) recent.push_back(t);
    }
    match(dets, low, recent, detUsed, trackUsed);

    // 4. Start tracks from the confident boxes left over.
    for (int d : high) {
        if (detUsed[d]) continue;
        Track track;
        track.box = dets[d].box;
        track.score = dets[d].score;
        track.stripes = dets[d].stripes;
        Inner inner;
        inner.filter.init(dets[d].box);
        inner.color = dets[d].color;
        if (dets[d].clear && !dets[d].print.empty()) {
            inner.print = dets[d].print;
            inner.prints = 1;
        }
        tracks_.push_back(track);
        inner_.push_back(std::move(inner));
    }

    // 5. Delete, confirm, and measure movement.
    size_t keep = 0;
    for (size_t i = 0; i < tracks_.size(); ++i) {
        Track& track = tracks_[i];
        const bool dead = track.id > 0 ? track.missed > cfg_.maxMissed : track.missed > 0;
        if (dead) {
            remember(i);
            continue;
        }
        if (track.id < 0 && track.age + 1 >= cfg_.confirmFrames) {
            track.id = nextId_++;
            inner_[i].since = time_;
        }

        if (track.missed == 0) {
            auto& path = inner_[i].path;
            // Add up steps instead of moving old positions: those can be far outside the
            // picture, where the camera motion is only a guess.
            const cv::Point2f feet(track.box.x + track.box.width / 2,
                                   track.box.y + track.box.height);
            if (!path.empty()) inner_[i].walked += feet - inner_[i].feet;
            inner_[i].feet = feet;
            inner_[i].seen = time_;
            auto& times = inner_[i].pathTime;
            path.push_back(inner_[i].walked);
            times.push_back(time_);
            while (time_ - times.front() > cfg_.travelWindowS) {
                path.pop_front();
                times.pop_front();
            }
            // Speed: how far since about speedWindowS ago. A new track starts at 0 and builds up.
            size_t k = times.size() - 1;
            while (k > 0 && time_ - times[k] < cfg_.speedWindowS) --k;
            const float span = std::max(cfg_.speedWindowS, time_ - times[k]);
            track.speedX = (path.back().x - path[k].x) / span / std::max(1.f, track.box.height);
            cv::Point2f lo = path.front(), hi = path.front();
            for (const auto& p : path) {
                lo = {std::min(lo.x, p.x), std::min(lo.y, p.y)};
                hi = {std::max(hi.x, p.x), std::max(hi.y, p.y)};
            }
            // In box heights, so near and far people compare fairly.
            const float moved = static_cast<float>(cv::norm(hi - lo)) / std::max(1.f, track.box.height);
            track.travel = std::max(track.travel, moved);
        }
        if (keep != i) {
            tracks_[keep] = tracks_[i];
            inner_[keep] = std::move(inner_[i]);
        }
        ++keep;
    }
    tracks_.resize(keep);
    inner_.resize(keep);
    recall();
    return tracks_;
}

void Tracker::remember(size_t i) {
    const Track& t = tracks_[i];
    if (cfg_.memoryS <= 0.f || t.id < 0 || inner_[i].prints < cfg_.recallPrints) return;
    missing_.push_back({t.id, inner_[i].print, inner_[i].feet, inner_[i].seen,
                        std::max(1.f, t.box.height)});
}

// Gives new tracks the ID of a missing player, if one clearly fits. Someone who can be seen
// is never on the list, so two people can not share an ID.
void Tracker::recall() {
    missing_.erase(std::remove_if(missing_.begin(), missing_.end(),
                                  [&](const Missing& m) { return time_ - m.time > cfg_.memoryS; }),
                   missing_.end());
    if (cfg_.memoryS <= 0.f) return;
    for (size_t i = 0; i < tracks_.size(); ++i) {
        Inner& in = inner_[i];
        if (tracks_[i].id < 0 || in.settled || tracks_[i].missed > 0) continue;
        if (in.prints < cfg_.recallPrints) continue;
        // Players on the list, then tracks that lost their player but are not deleted yet.
        std::vector<Missing> options = missing_;
        const size_t deleted = options.size();
        std::vector<size_t> hidden;
        for (size_t k = 0; k < tracks_.size(); ++k) {
            const Track& t = tracks_[k];
            if (k == i || t.id < 0 || t.missed == 0 || inner_[k].prints < cfg_.recallPrints) continue;
            options.push_back({t.id, inner_[k].print, inner_[k].feet, inner_[k].seen,
                               std::max(1.f, t.box.height)});
            hidden.push_back(k);
        }
        int best = -1;
        float bestCost = 1e9f, second = 1e9f;
        for (size_t o = 0; o < options.size(); ++o) {
            const Missing& p = options[o];
            const float height = std::max(p.height, tracks_[i].box.height);
            const float away = static_cast<float>(cv::norm(p.feet - in.feet)) / height;
            const float gone = time_ - p.time;
            if (away > 1.f + cfg_.recallSpeed * gone) continue;
            const float cost = printDiff(p.print, in.print);
            if (cost < bestCost) {
                second = bestCost;
                bestCost = cost;
                best = static_cast<int>(o);
            } else {
                second = std::min(second, cost);
            }
        }
        if (time_ - in.since > cfg_.recallS) in.settled = true;
        if (best < 0 || bestCost > cfg_.recallDiff || second - bestCost < cfg_.recallMargin) continue;
        tracks_[i].id = options[best].id;
        in.settled = true;
        if (static_cast<size_t>(best) < deleted) {
            missing_.erase(missing_.begin() + best);
        } else {
            const size_t k = hidden[best - deleted];
            tracks_.erase(tracks_.begin() + k);
            inner_.erase(inner_.begin() + k);
            if (k < i) --i;
        }
    }
}

}  // namespace fb
