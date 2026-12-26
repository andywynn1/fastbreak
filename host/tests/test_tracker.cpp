// Checks the tracker and the camera motion on made-up boxes and images.
// Run with: ctest --test-dir build --output-on-failure
#include "track/camera_motion.hpp"
#include "track/roster.hpp"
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
    {   // Speed: 20 px a frame at 20 fps with a 200 px tall box is 2 heights per second.
        // The camera pans along, so the box itself does not move in the picture.
        fb::Tracker tr;
        for (int i = 0; i < 30; ++i) tr.update({person(500)}, shift(i ? -20 : 0), 0.05f);
        CHECK(std::fabs(tr.tracks()[0].speedX - 2.f) < 0.1f);
    }
    {   // A ref is spotted within 5 frames and stays a ref through a short blur. A track that
        // stops showing stripes, like after an ID switch, stops being one.
        fb::Tracker tr;
        fb::Detection ref = person(100), blurred = person(100);
        ref.stripes = 5.f;
        for (int i = 0; i < 4; ++i) tr.update({ref});
        CHECK(!tr.tracks()[0].refShirt);
        tr.update({ref});
        CHECK(tr.tracks()[0].refShirt);
        for (int i = 0; i < 6; ++i) tr.update({blurred});
        CHECK(tr.tracks()[0].refShirt);
        for (int i = 0; i < 10; ++i) tr.update({blurred});
        CHECK(!tr.tracks()[0].refShirt);
    }
    {   // One striped-looking frame does not make a player a ref.
        fb::Tracker tr;
        fb::Detection glitch = person(100);
        glitch.stripes = 8.f;
        tr.update({glitch});
        for (int i = 0; i < 10; ++i) {
            tr.update({person(100)});
            CHECK(!tr.tracks()[0].refShirt);
        }
    }
    {   // Ref shirt against plain, numbered and sideways striped shirts.
        cv::Mat img(400, 1000, CV_8UC3, cv::Scalar(120, 120, 120));
        std::vector<fb::Detection> d;
        for (int i = 0; i < 4; ++i) d.push_back(person(50.f + 200.f * i, 100));
        for (int i = 0; i < 4; ++i) cv::rectangle(img, cv::Rect(d[i].box), {240, 240, 240}, cv::FILLED);
        for (int x = 0; x < 80; x += 12) cv::rectangle(img, {50 + x, 100, 6, 200}, {20, 20, 20}, cv::FILLED);
        cv::putText(img, "10", {265, 185}, cv::FONT_HERSHEY_SIMPLEX, 1.2, {20, 20, 20}, 5);
        for (int y = 0; y < 200; y += 12) cv::rectangle(img, {650, 100 + y, 80, 6}, {20, 20, 20}, cv::FILLED);
        fb::describeShirts(img, d);
        CHECK(d[0].stripes > 4.f);
        CHECK(d[1].stripes < 2.5f && d[2].stripes < 2.5f && d[3].stripes < 2.5f);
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

    {   // Player memory. Two players leave, and come back 3 s later as new tracks in swapped
        // places. The prints say who is who. Without prints they are new people.
        const auto look = [](float x, int who) {
            fb::Detection d = person(x);
            if (who >= 0) {
                d.print = {0.3f, 0.3f, 0.3f, 0.3f};
                d.print[who] = 1.f;
            }
            return d;
        };
        for (const bool prints : {true, false}) {
            fb::Tracker tr;
            for (int i = 0; i < 20; ++i) tr.update({look(100, prints ? 0 : -1), look(700, prints ? 1 : -1)});
            const int a = idAt(tr.tracks(), 100), b = idAt(tr.tracks(), 700);
            for (int i = 0; i < 60; ++i) tr.update({});
            CHECK(tr.tracks().empty());
            for (int i = 0; i < 20; ++i) tr.update({look(100, prints ? 1 : -1), look(700, prints ? 0 : -1)});
            CHECK((idAt(tr.tracks(), 100) == b) == prints);
            CHECK((idAt(tr.tracks(), 700) == a) == prints);
        }
    }
    {   // Somebody who looks like a missing player only a bit gets a new ID, and so does one who
        // looks like two missing players.
        const auto look = [](float x, std::vector<float> print) {
            fb::Detection d = person(x);
            d.print = std::move(print);
            return d;
        };
        fb::Tracker tr;
        for (int i = 0; i < 20; ++i) tr.update({look(100, {1, 0, 0}), look(700, {0.95f, 0.3f, 0})});
        for (int i = 0; i < 60; ++i) tr.update({});
        for (int i = 0; i < 20; ++i) tr.update({look(100, {1, 0.15f, 0}), look(700, {0.3f, 0, 1})});
        CHECK(idAt(tr.tracks(), 100) > 2);
        CHECK(idAt(tr.tracks(), 700) > 2);
    }
    {   // Naming players. A number is on one ID only, and moves when the player gets a new ID.
        std::vector<fb::Track> t(3);
        for (int i = 0; i < 3; ++i) t[i].id = i + 1;
        fb::Roster roster;
        roster.assign(1, 7);
        roster.assign(2, 10);
        roster.apply(t);
        CHECK(t[0].player == 7 && t[1].player == 10 && t[2].player == 0);
        roster.assign(3, 7);   // player 7 was lost and came back as ID 3
        roster.assign(2, 0);   // clear
        roster.assign(1, 11);  // not a player number, ignored
        roster.apply(t);
        CHECK(t[0].player == 0 && t[1].player == 0 && t[2].player == 7);
    }
    {   // A click picks the person in front, and nobody who is not on screen.
        std::vector<fb::Track> t(3);
        for (int i = 0; i < 3; ++i) t[i].id = i + 1;
        t[0].box = {100, 100, 80, 200};
        t[1].box = {120, 150, 90, 260};
        t[2].box = {400, 100, 80, 200};
        t[2].missed = 2;
        CHECK(fb::idAtPoint(t, {150, 200}) == 2);
        CHECK(fb::idAtPoint(t, {105, 120}) == 1);
        CHECK(fb::idAtPoint(t, {440, 200}) == 0);
        CHECK(fb::idAtPoint(t, {800, 50}) == 0);
    }

    std::printf("%d checks, %d failures\n", checks, failures);
    return failures == 0 ? 0 : 1;
}
