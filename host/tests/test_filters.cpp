// Checks the box filters and the saved floor line.
// Run with: ctest --test-dir build --output-on-failure
#include "filter/filters.hpp"
#include "settings.hpp"

#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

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

// One box with its feet at feetFrac, both as shares of the frame height.
static bool kept(float heightFrac, float feetFrac, float score, const fb::FilterConfig& cfg) {
    const float h = heightFrac * kFrame.height;
    const cv::Rect2f box(100.f, feetFrac * kFrame.height - h, 80.f, h);
    return fb::filterDetections({{box, score}}, cfg, kFrame).size() == 1;
}

int main() {
    fb::FilterConfig cfg;
    cfg.floorLineFrac = 0.5f;

    CHECK(kept(0.25f, 0.7f, 0.9f, cfg));    // normal player
    CHECK(kept(0.25f, 0.7f, 0.2f, cfg));    // weak box stays, the tracker uses it
    CHECK(!kept(0.25f, 0.7f, 0.05f, cfg));  // below the score floor
    CHECK(!kept(0.10f, 0.7f, 0.9f, cfg));   // too small
    CHECK(!kept(0.95f, 0.97f, 0.9f, cfg));  // too big
    CHECK(!kept(0.25f, 0.4f, 0.9f, cfg));   // feet above the line, like on a balcony
    CHECK(kept(0.25f, 0.51f, 0.9f, cfg));   // feet just below the line

    cfg.floorLineFrac = 0.f;                // line off
    CHECK(kept(0.25f, 0.3f, 0.9f, cfg));

    // Roles. x is the center, on the 1000 px wide frame.
    auto track = [](float x, float ageS, float travel, float speedX = 0.f, bool refShirt = false) {
        fb::Track t;
        t.id = 1;
        t.box = cv::Rect2f(x - 40.f, 300.f, 80.f, 200.f);
        t.ageS = ageS;
        t.travel = travel;
        t.speedX = speedX;
        t.refShirt = refShirt;
        return t;
    };
    auto roles = [](std::vector<fb::Track> tracks) {
        fb::assignRoles(tracks, {}, kFrame);
        std::string s;
        for (const auto& t : tracks) s += "PSRC"[static_cast<int>(t.role)];
        return s;
    };
    CHECK(roles({track(400, 25, 2), track(550, 25, 0.2f)}) == "PS");  // bystander
    CHECK(roles({track(400, 25, 2), track(550, 5, 0.2f)}) == "PP");  // too soon to tell
    CHECK(roles({track(400, 25, 2), track(550, 25, 2, 0, true)}) == "PR");
    CHECK(roles({track(100, 25, 2), track(150, 25, 2), track(200, 25, 2), track(250, 25, 2),
                 track(950, 25, 2, 2.5f)}) == "PPPPP");  // far from the group: a fast break
    fb::Track close = track(400, 25, 2);
    close.box.y = 800.f;  // reaches the bottom of the 1000 px high frame
    CHECK(roles({close, track(550, 25, 2)}) == "CP");
    close.refShirt = true;
    CHECK(roles({close}) == "R");
    CHECK(roles({}).empty());

    // Saved settings.
    namespace fs = std::filesystem;
    const fs::path dir = fs::temp_directory_path() / "fastbreak_test_filters";
    const std::string path = (dir / "settings.yml").string();
    fs::remove_all(dir);
    CHECK(fb::loadSettings(path).floorLineFrac == 0.f);  // no file yet
    CHECK(fb::saveSettings(path, {0.46f}));              // makes the folder too
    CHECK(std::fabs(fb::loadSettings(path).floorLineFrac - 0.46f) < 1e-4f);
    std::ofstream(path) << "not: [valid";
    CHECK(fb::loadSettings(path).floorLineFrac == 0.f);
    fs::remove_all(dir);

    std::printf("%d checks, %d failures\n", checks, failures);
    return failures == 0 ? 0 : 1;
}
