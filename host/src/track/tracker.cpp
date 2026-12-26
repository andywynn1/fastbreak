#include "track/tracker.hpp"

#include "track/camera_motion.hpp"

#include <opencv2/imgproc.hpp>

#include <algorithm>

namespace fb {

float iou(const cv::Rect2f& a, const cv::Rect2f& b) {
    const float inter = (a & b).area();
    const float uni = a.area() + b.area() - inter;
    return uni > 0.f ? inter / uni : 0.f;
}

void addJerseyColors(const cv::Mat& image, std::vector<Detection>& dets) {
    const cv::Rect frame(0, 0, image.cols, image.rows);
    for (auto& d : dets) {
        // The middle of the chest, to stay clear of arms and background.
        const cv::Rect chest = cv::Rect(cv::Rect2f(d.box.x + 0.3f * d.box.width,
                                                   d.box.y + 0.2f * d.box.height,
                                                   0.4f * d.box.width, 0.25f * d.box.height)) &
                               frame;
        if (chest.area() == 0) continue;
        cv::Mat lab;
        cv::cvtColor(image(chest), lab, cv::COLOR_BGR2Lab);
        const cv::Scalar m = cv::mean(lab);
        d.color = cv::Vec3f(static_cast<float>(m[0]), static_cast<float>(m[1]),
                            static_cast<float>(m[2]));
    }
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
        cv::Vec3f& color = inner_[p.track].color;
        color = color == cv::Vec3f() ? dets[p.det].color : 0.9f * color + 0.1f * dets[p.det].color;
    }
}

const std::vector<Track>& Tracker::update(const std::vector<Detection>& dets,
                                          const cv::Matx33d& motion) {
    // 1. Undo the camera motion, then predict.
    for (size_t i = 0; i < tracks_.size(); ++i) {
        BoxKalman& filter = inner_[i].filter;
        const cv::Rect2f b = filter.box();
        filter.moveCenter(movePoint(motion, {b.x + b.width / 2, b.y + b.height / 2}));
        inner_[i].feet = movePoint(motion, inner_[i].feet);
        if (tracks_[i].missed > 0) filter.freezeSize();
        tracks_[i].box = filter.predict();
        ++tracks_[i].age;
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
            path.push_back(inner_[i].walked);
            if (static_cast<int>(path.size()) > cfg_.travelWindow) path.pop_front();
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
