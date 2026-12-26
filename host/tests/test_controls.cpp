// Presses the start and stop bar's buttons and checks what a pretend Pico does.
// The whole path is real except the wire and the servo: bar, serial thread,
// messages and the firmware's state machine.
#include "config.hpp"
#include "link/link_thread.hpp"
#include "sim_pico.hpp"
#include "ui/controls.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <memory>
#include <thread>
#include <unistd.h>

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

using fb::Action;

struct Rig {
    fb::LatestValue<fb::Target> targets;
    fb::LinkThread link;
    std::unique_ptr<SimPico> pico;
    std::filesystem::path port;
    fb::Controls controls;
    fb::Target target;  // what the camera "sees"
    float lo = 0.f, hi = 0.f, maxStep = 0.f;  // of the goal during the last run()

    explicit Rig(const std::filesystem::path& p)
        : link(p.string(), fb::AimMode::Relative, targets), pico(new SimPico(p)), port(p) {
        link.setFollowing(false);
        link.start();
    }
    // Real time, because the serial thread is real. 30 frames a second.
    void run(int ms) {
        using namespace std::chrono;
        float last = pico->goalDeg();
        lo = hi = last;
        maxStep = 0.f;
        auto next = steady_clock::now();
        for (int i = 0; i < ms / 5; ++i) {
            if (i % 7 == 0) {
                target.captureUs = fb::nowUs();
                targets.put(target);
            }
            pico->step(static_cast<uint32_t>(fb::nowUs() / 1000));
            const float g = pico->goalDeg();
            lo = std::min(lo, g);
            hi = std::max(hi, g);
            maxStep = std::max(maxStep, std::fabs(g - last));
            last = g;
            next += milliseconds(5);
            std::this_thread::sleep_until(next);
        }
    }
    void press(Action a, int times = 1) {
        for (int i = 0; i < times; ++i) controls.apply(a, &link);
    }
    float goal() const { return pico->goalDeg(); }
    std::string state() const { return pico->state(); }
};

static bool near(float a, float b) { return std::fabs(a - b) < 0.02f; }

static void buttons() {
    // Every button can be hit, buttons don't overlap, and keys match.
    for (int width : {640, 1280, 1920}) {
        int seen[7] = {};
        for (int x = 0; x < width; ++x) ++seen[static_cast<int>(fb::actionAt({x, 50}, width))];
        for (int a = 1; a <= 6; ++a) CHECK(seen[a] > width / 8);
        CHECK(fb::actionAt({width / 2, 5}, width) == Action::None);  // the text line
    }
    CHECK(fb::actionForKey(' ') == Action::StartStop);
    CHECK(fb::actionForKey('[') == Action::SetLeft);
    CHECK(fb::actionForKey(-1) == Action::None);
    CHECK(fb::actionForKey('1') == Action::None);  // names a player

    // No Pico: start still works, the rest says why it doesn't.
    fb::Controls c;
    c.apply(Action::TurnLeft, nullptr);
    CHECK(c.text(nullptr).find("not connected") != std::string::npos);
    c.apply(Action::StartStop, nullptr);
    CHECK(c.following());
}

int main() {
    buttons();

    const auto port = std::filesystem::temp_directory_path() /
                      ("fastbreak_controls_" + std::to_string(getpid()));
    {
        Rig rig(port);
        rig.target.hasPlayers = true;
        rig.target.offsetDeg = 30.f;

        // Opens stopped: players in view, and the mount does not move.
        rig.run(1500);
        CHECK(rig.state() == "stopped");
        CHECK(near(rig.goal(), 0.f));
        CHECK(rig.link.mountDeg().has_value());

        // Turn to each end and set it. Quick presses add up.
        rig.press(Action::TurnLeft, 5);
        rig.run(1500);
        CHECK(near(rig.goal(), -25.f));
        CHECK(rig.maxStep < 0.3f);  // eased, at most 40 deg/s
        rig.press(Action::SetLeft);
        rig.press(Action::SetRight);  // same place: refused
        CHECK(!rig.controls.right());
        rig.press(Action::TurnRight, 9);
        rig.run(2000);
        rig.press(Action::SetRight);
        CHECK(rig.controls.left() && near(*rig.controls.left(), -25.f));
        CHECK(rig.controls.right() && near(*rig.controls.right(), 20.f));

        // Start: players far to the right pull it to the right end and no further.
        rig.press(Action::StartStop);
        rig.run(1500);
        CHECK(rig.state() == "tracking");
        CHECK(near(rig.goal(), 20.f) && rig.hi <= 20.02f);
        rig.press(Action::TurnLeft);  // ignored while following
        rig.target.offsetDeg = -60.f;
        rig.run(1500);
        CHECK(near(rig.goal(), -25.f) && rig.lo >= -25.02f);

        // Everyone gone: hold 5 s, then pan end to end, never past them.
        rig.target.hasPlayers = false;
        rig.run(4500);
        CHECK(rig.state() == "lost");
        rig.run(7000);
        CHECK(rig.state() == "search");
        CHECK(rig.lo >= -25.02f && rig.hi <= 20.02f && rig.hi > 19.f);

        // Stop holds it where it is.
        rig.press(Action::StartStop);
        rig.run(200);
        const float held = rig.goal();
        rig.run(1000);
        CHECK(rig.state() == "stopped" && rig.goal() == held);

        // Past the ends by hand, then start: it eases back inside.
        rig.press(Action::TurnRight, 12);
        rig.run(3000);
        CHECK(rig.goal() > 30.f);
        rig.target.hasPlayers = true;
        rig.target.offsetDeg = 20.f;
        rig.press(Action::StartStop);
        rig.run(2500);
        CHECK(near(rig.goal(), 20.f));
        CHECK(rig.maxStep < 1.1f);  // the last degree goes in one step

        // The Pico restarts: it gets the ends again by itself.
        CHECK(rig.pico->badLines() == 0);
        rig.pico.reset();
        rig.pico = std::make_unique<SimPico>(port);
        rig.run(3500);
        CHECK(rig.state() == "tracking");
        CHECK(near(rig.goal(), 20.f) && rig.hi <= 20.02f);

        // Clear the ends: the full range is back.
        rig.press(Action::StartStop);
        rig.run(200);
        rig.press(Action::ClearEnds);
        rig.press(Action::StartStop);
        rig.target.offsetDeg = 60.f;
        rig.run(4000);
        CHECK(near(rig.goal(), 80.f));
        rig.link.stop();
    }
    std::filesystem::remove(port);
    std::printf("%d checks, %d failures\n", checks, failures);
    return failures == 0 ? 0 : 1;
}
