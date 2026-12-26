// Checks the mailbox between threads and the serial thread. The Pico is played by a
// pseudo terminal, which looks like a serial port to the app.
// Run with: ctest --test-dir build --output-on-failure
#include "core/latest_value.hpp"
#include "link/link_thread.hpp"

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <fcntl.h>
#include <filesystem>
#include <poll.h>
#include <string>
#include <termios.h>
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

namespace fs = std::filesystem;
using namespace std::chrono_literals;

// The Pico's end of the cable. The port path is a link, so a new Pico can show up at the
// same path after an unplug, like the real one does.
struct FakePico {
    int fd = -1;
    std::string pending;

    explicit FakePico(const fs::path& port) {
        fd = posix_openpt(O_RDWR | O_NOCTTY);
        grantpt(fd);
        unlockpt(fd);
        fs::remove(port);
        fs::create_symlink(ptsname(fd), port);
    }
    ~FakePico() { unplug(); }
    void unplug() {
        if (fd >= 0) ::close(fd);
        fd = -1;
    }
    void send(const std::string& s) { CHECK(::write(fd, s.data(), s.size()) == (ssize_t)s.size()); }

    // Next line, or "" after the timeout. Skips the limits, which come every second.
    std::string line(int timeoutMs) {
        const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeoutMs);
        while (std::chrono::steady_clock::now() < end) {
            const size_t nl = pending.find('\n');
            if (nl != std::string::npos) {
                const std::string out = pending.substr(0, nl);
                pending.erase(0, nl + 1);
                if (out.find("limits") == 0) continue;
                return out;
            }
            pollfd p{fd, POLLIN, 0};
            if (poll(&p, 1, 10) > 0 && (p.revents & POLLIN)) {
                char buf[256];
                const ssize_t n = ::read(fd, buf, sizeof(buf));
                if (n > 0) pending.append(buf, static_cast<size_t>(n));
            } else {
                std::this_thread::sleep_for(1ms);
            }
        }
        return "";
    }
};

static bool waitStatus(const fb::LinkThread& link, const std::string& want, int timeoutMs) {
    for (int i = 0; i < timeoutMs / 5; ++i) {
        if (link.picoStatus() == want) return true;
        std::this_thread::sleep_for(5ms);
    }
    return false;
}

static fb::Target aimAt(float deg) {
    fb::Target t;
    t.hasPlayers = true;
    t.offsetDeg = deg;
    t.captureUs = fb::nowUs();
    return t;
}

int main() {
    {   // Mailbox: a slow reader skips values, never goes back, and gets the last one.
        fb::LatestValue<int> box;
        std::thread writer([&] {
            for (int i = 1; i <= 20000; ++i) box.put(i);
            box.close();
        });
        int last = 0, v = 0, taken = 0;
        bool ordered = true;
        while (last != 20000) {
            if (!box.waitNew(v, 1000)) break;
            ordered = ordered && v > last;
            last = v;
            ++taken;
        }
        writer.join();
        CHECK(ordered && last == 20000 && taken <= 20000);
        CHECK(!box.waitNew(v, 1000));  // closed: returns at once
    }

    const fs::path dir = fs::temp_directory_path() / ("fastbreak_link_" + std::to_string(getpid()));
    fs::create_directories(dir);
    const fs::path port = dir / "pico";
    {
        fb::LatestValue<fb::Target> targets;
        fb::LinkThread link(port.string(), fb::AimMode::Relative, targets);
        link.start();  // no Pico yet
        CHECK(waitStatus(link, "not connected", 500));

        auto pico = std::make_unique<FakePico>(port);
        CHECK(waitStatus(link, "connected", 3000));

        targets.put(aimAt(12.5f));
        CHECK(std::strtof(pico->line(1000).c_str() + 6, nullptr) == 12.5f);
        targets.put(fb::Target{});
        CHECK(pico->line(1000) == "none");

        pico->send("status tracking\r\n");
        CHECK(waitStatus(link, "tracking", 500));
        pico->send("garbage\nfault imu\n");
        CHECK(waitStatus(link, "fault imu", 500));

        // Stopped: "stop" instead of angles, and turns go through.
        link.setFollowing(false);
        targets.put(aimAt(12.5f));
        CHECK(pico->line(1000) == "stop");
        link.turn(-5.f);
        CHECK(pico->line(1000) == "turn -5.00");
        CHECK(!link.mountDeg());
        pico->send("at -5.00\n");
        for (int i = 0; i < 100 && !link.mountDeg(); ++i) std::this_thread::sleep_for(5ms);
        CHECK(link.mountDeg() == -5.f);
        link.setFollowing(true);

        const auto s = link.latency().summary();
        CHECK(s.count == 2);

        // Unplug, keep aiming, plug back in.
        pico->unplug();
        for (int i = 0; i < 20; ++i) {
            targets.put(aimAt(1.f));
            std::this_thread::sleep_for(10ms);
        }
        CHECK(waitStatus(link, "not connected", 1000));
        pico = std::make_unique<FakePico>(port);
        CHECK(waitStatus(link, "connected", 3000));
        targets.put(aimAt(-3.f));
        std::string line;
        for (int i = 0; i < 5 && line.find("-3") == std::string::npos; ++i) line = pico->line(500);
        CHECK(line.find("angle -3") == 0);

        // A Pico that stops reading must not hang the app.
        for (int i = 0; i < 3000; ++i) targets.put(aimAt(1.f));
        const auto start = std::chrono::steady_clock::now();
        link.stop();
        CHECK(std::chrono::steady_clock::now() - start < 500ms);
    }
    {   // Quitting while it is still looking for the Pico is quick too.
        fs::remove(port);
        fb::LatestValue<fb::Target> targets;
        fb::LinkThread link(port.string(), fb::AimMode::Relative, targets);
        link.start();
        std::this_thread::sleep_for(100ms);
        const auto start = std::chrono::steady_clock::now();
        link.stop();
        CHECK(std::chrono::steady_clock::now() - start < 200ms);
    }
    fs::remove_all(dir);

    std::printf("%d checks, %d failures\n", checks, failures);
    return failures == 0 ? 0 : 1;
}
