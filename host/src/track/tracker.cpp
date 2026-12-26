#include "track/tracker.hpp"

#include "track/camera_motion.hpp"

#include <opencv2/core/utility.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>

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
            pairs.push_back({v - cfg_.colorWeight * diff, d, t});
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
        cv::Vec3f& color = inner_[p.track].color;
        color = color == cv::Vec3f() ? dets[p.det].color : 0.9f * color + 0.1f * dets[p.det].color;
    }
}

const std::vector<Track>& Tracker::update(const std::vector<Detection>& dets,
                                          const cv::Matx33d& motion, float dt) {
    time_ += dt;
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
        tracks_.push_back(track);
        inner_.push_back(std::move(inner));
    }

    // 5. Delete, confirm, and measure movement.
    size_t keep = 0;
    for (size_t i = 0; i < tracks_.size(); ++i) {
        Track& track = tracks_[i];
        const bool dead = track.id > 0 ? track.missed > cfg_.maxMissed : track.missed > 0;
        if (dead) continue;
        if (track.id < 0 && track.age + 1 >= cfg_.confirmFrames) track.id = nextId_++;

        if (track.missed == 0) {
            auto& path = inner_[i].path;
            // Add up steps instead of moving old positions: those can be far outside the
            // picture, where the camera motion is only a guess.
            const cv::Point2f feet(track.box.x + track.box.width / 2,
                                   track.box.y + track.box.height);
            if (!path.empty()) inner_[i].walked += feet - inner_[i].feet;
            inner_[i].feet = feet;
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
    return tracks_;
}

}  // namespace fb
