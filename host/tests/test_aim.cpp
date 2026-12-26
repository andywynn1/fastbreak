// Checks the aim point: the average, the easing of jumps, and that it does not lag.
// Run with: ctest --test-dir build --output-on-failure
#include "aim/aim.hpp"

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

static const cv::Size kFrame(1000, 1000);
constexpr fb::TimeUs kStep = 50000;  // 20 fps

static fb::Track at(int id, float x) {
    fb::Track t;
    t.id = id;
    t.box = cv::Rect2f(x - 40.f, 300.f, 80.f, 200.f);
    return t;
}

static bool near(float a, float b, float tol = 0.5f) { return std::fabs(a - b) <= tol; }

int main() {
    fb::TimeUs t = 0;
    {   // Plain average and angle. Right is positive. Refs and unseen people are out.
        fb::Aimer aim;
        fb::Track ref = at(3, 100), hidden = at(4, 100), fresh = at(-1, 100);
        ref.role = fb::Role::Ref;
        hidden.missed = 1;
        const fb::Target a =
            aim.update({at(1, 700), at(2, 800), ref, hidden, fresh}, kFrame, t += kStep);
        CHECK(a.hasPlayers && near(a.xPx, 750) && near(a.offsetDeg, 0.25f * 78.f, 0.01f));
        CHECK(!aim.update({}, kFrame, t += kStep).hasPlayers);
    }
    {   // Same people running: no lag at all.
        fb::Aimer aim;
        for (int i = 0; i < 30; ++i) {
            const float x = 200 + 15.f * i;
            CHECK(near(aim.update({at(1, x), at(2, x + 100)}, kFrame, t += kStep).xPx, x + 50));
        }
    }
    {   // Fast break: nine players stand on the left, one sprints right. The plain average
        // stays with the nine. The aim must move most of the way and keep the runner in view.
        std::vector<fb::Track> tracks;
        for (int i = 0; i < 9; ++i) tracks.push_back(at(i + 1, 150.f + 10.f * i));
        fb::Track runner = at(10, 700);
        runner.speedX = 3.f;
        tracks.push_back(runner);
        fb::Aimer aim;
        const fb::Target a = aim.update(tracks, kFrame, t += kStep);
        CHECK(near(a.averageXPx, 241, 1));
        CHECK(a.xPx > 550.f);
        // Once the nine have stood for a while, the runner gets nearly all of it.
        for (int i = 0; i < 9; ++i) tracks[i].role = fb::Role::Still;
        fb::Aimer later;
        CHECK(later.update(tracks, kFrame, t += kStep).xPx > 900.f);
    }
    {   // One runner and one bystander (INT-9): aim at the runner, a bit ahead.
        fb::Track runner = at(1, 300), bystander = at(2, 900);
        runner.speedX = -1.f;
        bystander.role = fb::Role::Still;
        fb::Aimer aim;
        const float x = aim.update({runner, bystander}, kFrame, t += kStep).xPx;
        CHECK(x > 200.f && x < 300.f);
    }
    {   // Free throw: everyone stands. The aim is the middle, not nothing.
        fb::Track a = at(1, 400), b = at(2, 600);
        a.role = b.role = fb::Role::Still;
        fb::Aimer aim;
        CHECK(near(aim.update({a, b}, kFrame, t += kStep).xPx, 500));
    }
    {   // Someone appears far away. The average jumps 200 px, the aim eases over.
        fb::Aimer aim;
        aim.update({at(1, 300)}, kFrame, t += kStep);
        fb::Target a = aim.update({at(1, 300), at(2, 700)}, kFrame, t += kStep);
        CHECK(near(a.averageXPx, 500) && a.xPx < 325.f);
        float prev = a.xPx;
        for (int i = 0; i < 40; ++i) {
            a = aim.update({at(1, 300), at(2, 700)}, kFrame, t += kStep);
            CHECK(a.xPx >= prev && a.xPx - prev < 25.f);
            prev = a.xPx;
        }
        CHECK(near(a.xPx, 500, 5));
    }
    {   // Someone flickering in and out every frame does not shake the aim.
        fb::Aimer aim;
        float prev = 300.f, worst = 0.f;
        aim.update({at(1, 300)}, kFrame, t += kStep);
        for (int i = 0; i < 100; ++i) {
            const auto a = i % 2 ? aim.update({at(1, 300)}, kFrame, t += kStep)
                                 : aim.update({at(1, 300), at(2, 700)}, kFrame, t += kStep);
            worst = std::max(worst, std::fabs(a.xPx - prev));
            prev = a.xPx;
        }
        CHECK(worst < 25.f);
        CHECK(prev > 350.f && prev < 450.f);
    }
    {   // The easing follows the camera: a pan of 100 px while one person leaves.
        fb::Aimer aim;
        aim.update({at(1, 300), at(2, 700)}, kFrame, t += kStep);
        const cv::Matx33d pan(1, 0, 100, 0, 1, 0, 0, 0, 1);
        const auto a = aim.update({at(1, 400)}, kFrame, t += kStep, pan);
        CHECK(a.xPx > 575.f && a.xPx <= 600.f);
    }
    {   // Nobody for 2 s: start fresh instead of easing from an old spot.
        fb::Aimer aim;
        aim.update({at(1, 100)}, kFrame, t += kStep);
        for (int i = 0; i < 40; ++i) aim.update({}, kFrame, t += kStep);
        CHECK(near(aim.update({at(2, 900)}, kFrame, t += kStep).xPx, 900));
    }

    std::printf("%d checks, %d failures\n", checks, failures);
    return failures == 0 ? 0 : 1;
}
