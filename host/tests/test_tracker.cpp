// Checks the tracker and the camera motion on made-up boxes and images.
// Run with: ctest --test-dir build --output-on-failure
#include "track/camera_motion.hpp"
#include "track/tracker.hpp"

#include <opencv2/imgproc.hpp>

#include <cmath>
#include <cstdio>

static int failures = 0;
static int checks = 0;

#define CHECK(cond)                                                     \
    do {                                                                \
        ++checks;                                                       \
        if (!(cond)) {                                                  \
            std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
            ++failures;                                                 \
        }                                                               \
    } while (0)

static fb::Detection person(float x, float y = 300.f, float score = 0.9f) {
    return {cv::Rect2f(x, y, 80.f, 200.f), score};
}

// ID of the visible track whose box is closest to x, or 0.
static int idAt(const std::vector<fb::Track>& tracks, float x) {
    int id = 0;
    float best = 60.f;
    for (const auto& t : tracks) {
        const float d = std::fabs(t.box.x - x);
        if (t.id > 0 && t.missed == 0 && d < best) {
            best = d;
            id = t.id;
        }
    }
    return id;
}

static cv::Matx33d shift(double dx) { return {1, 0, dx, 0, 1, 0, 0, 0, 1}; }

int main() {
    {   // Two people keep their IDs, and an ID needs 3 frames.
        fb::Tracker tr;
        CHECK(idAt(tr.update({person(100), person(600)}), 100) == 0);
        tr.update({person(105), person(595)});
        CHECK(idAt(tr.update({person(110), person(590)}), 110) > 0);
        const int a = idAt(tr.tracks(), 110), b = idAt(tr.tracks(), 590);
        CHECK(a != b);
        for (int i = 3; i < 40; ++i) tr.update({person(600 - 5.f * i), person(100 + 5.f * i)});
        CHECK(idAt(tr.tracks(), 295) == a);
        CHECK(idAt(tr.tracks(), 405) == b);
    }
    {   // Hidden for 10 frames while running: same ID after.
        fb::Tracker tr;
        for (int i = 0; i < 20; ++i) tr.update({person(100 + 6.f * i)});
        const int id = idAt(tr.tracks(), 214);
        for (int i = 20; i < 30; ++i) tr.update({});
        CHECK(id > 0);
        CHECK(idAt(tr.update({person(100 + 6.f * 30)}), 280) == id);
    }
    {   // A weak box keeps a track alive but never starts one.
        fb::Tracker tr;
        for (int i = 0; i < 5; ++i) tr.update({person(100)});
        const int id = idAt(tr.tracks(), 100);
        for (int i = 0; i < 50; ++i) tr.update({person(100, 300, 0.2f), person(700, 300, 0.2f)});
        CHECK(id > 0 && idAt(tr.tracks(), 100) == id);
        CHECK(tr.tracks().size() == 1);
    }
    {   // Gone for good: deleted. A one-frame blip never gets an ID.
        fb::Tracker tr;
        for (int i = 0; i < 5; ++i) tr.update({person(100)});
        tr.update({person(100), person(700)});
        for (int i = 0; i < 31; ++i) tr.update({});
        CHECK(tr.tracks().empty());
    }
    {   // Fast pan, 60 px a frame. Someone sitting still keeps the ID and shows no travel.
        fb::Tracker tr;
        for (int i = 0; i < 15; ++i) tr.update({person(100 + 60.f * i)}, shift(i ? 60 : 0));
        CHECK(idAt(tr.tracks(), 940) == 1);
        CHECK(tr.tracks()[0].travel < 0.02f);
        // Without the correction the same boxes are lost.
        fb::Tracker plain;
        for (int i = 0; i < 15; ++i) plain.update({person(100 + 60.f * i)});
        CHECK(idAt(plain.tracks(), 940) != 1);
    }
    {   // A white jersey track does not jump to a dark jersey in the same spot.
        fb::Tracker tr;
        fb::Detection white = person(100), dark = person(105);
        white.color = {220, 128, 128};
        dark.color = {30, 128, 128};
        for (int i = 0; i < 5; ++i) tr.update({white});
        const int id = idAt(tr.tracks(), 100);
        for (int i = 0; i < 5; ++i) tr.update({dark});
        CHECK(idAt(tr.tracks(), 105) != id);
        tr.update({white, dark});
        for (const auto& t : tr.tracks()) CHECK(t.missed == 0);
        CHECK(tr.tracks().size() == 2);
    }
    {   // Camera motion from images: a textured wall moves 14 px left and 6 px down.
        cv::Mat noise(90, 160, CV_8UC3), wall;
        cv::RNG rng(1);
        rng.fill(noise, cv::RNG::UNIFORM, 0, 255);
        cv::resize(noise, wall, cv::Size(1600, 900), 0, 0, cv::INTER_CUBIC);
        const cv::Mat a = wall(cv::Rect(100, 50, 1280, 720)).clone();
        const cv::Mat b = wall(cv::Rect(114, 44, 1280, 720)).clone();
        // A big person moves the other way and must be ignored.
        const fb::Detection pa{cv::Rect2f(500, 100, 200, 500), 0.9f};
        const fb::Detection pb{cv::Rect2f(530, 100, 200, 500), 0.9f};
        cv::rectangle(a, cv::Rect(pa.box), {0, 0, 255}, cv::FILLED);
        cv::rectangle(b, cv::Rect(pb.box), {0, 0, 255}, cv::FILLED);
        fb::CameraMotion cm;
        CHECK(cv::norm(cm.update(a, {pa}) - cv::Matx33d::eye()) < 1e-9);
        const cv::Matx33d m = cm.update(b, {pb});
        for (const cv::Point2f p : {cv::Point2f(50, 50), {640, 360}, {1200, 700}}) {
            const cv::Point2f q = fb::movePoint(m, p) - p;
            CHECK(std::fabs(q.x + 14) < 1.f && std::fabs(q.y - 6) < 1.f);
        }
    }

    std::printf("%d checks, %d failures\n", checks, failures);
    return failures == 0 ? 0 : 1;
}
