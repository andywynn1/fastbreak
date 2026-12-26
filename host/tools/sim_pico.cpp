#include "sim_pico.hpp"

#include "app/state_machine.hpp"
#include "config.hpp"
#include "protocol.hpp"

#include <cstdint>
#include <cstdlib>
#include <fcntl.h>
#include <filesystem>
#include <poll.h>
#include <string>
#include <termios.h>
#include <unistd.h>

static_assert(SimPico::kStepMs == 1000 / cfg::kLoopHz);

struct SimPico::Impl {
    explicit Impl(const std::filesystem::path& port) {
        fd_ = posix_openpt(O_RDWR | O_NOCTTY | O_NONBLOCK);
        grantpt(fd_);
        unlockpt(fd_);
        // Kept open here too, so the port survives the app closing it.
        keep_ = ::open(ptsname(fd_), O_RDWR | O_NOCTTY);
        termios tio{};
        tcgetattr(keep_, &tio);
        cfmakeraw(&tio);
        tcsetattr(keep_, TCSANOW, &tio);
        std::filesystem::remove(port);
        std::filesystem::create_symlink(ptsname(fd_), port);
    }
    ~Impl() {
        ::close(keep_);
        ::close(fd_);
    }

    // The same steps as firmware/src/main.cpp.
    void step(uint32_t nowMs) {
        constexpr float dt = 1.f / cfg::kLoopHz;
        char buf[256];
        for (ssize_t n; (n = ::read(fd_, buf, sizeof(buf))) > 0;) in_.append(buf, static_cast<size_t>(n));
        for (size_t nl; (nl = in_.find('\n')) != std::string::npos; in_.erase(0, nl + 1)) {
            const proto::Message m = proto::parse(in_.substr(0, nl).c_str());
            if (m.type == proto::Type::Invalid) ++badLines;
            else heardMs_ = nowMs, heard_ = true;
            sm.onMessage(m, cameraDeg, nowMs);
        }
        sm.tick(cameraDeg, dt, nowMs);
        cameraDeg += (sm.goalDeg() - cameraDeg) * dt / cfg::kServoLagS;
        // Nobody reads the port when the app is gone, so don't fill it up.
        const bool connected = heard_ && nowMs - heardMs_ < 1000;
        if (connected && sm.changed()) send(proto::makeStatus(fb::stateName(sm.state())));
        if (connected && tick_ % (cfg::kLoopHz / cfg::kAtHz) == 0) send(proto::makeAt(sm.goalDeg()));
        ++tick_;
    }

    fb::StateMachine sm;
    float cameraDeg = 0.f;
    int badLines = 0;

    void send(const proto::Message& m) {
        char buf[proto::kMaxLine + 2];
        const int n = proto::format(m, buf, sizeof(buf));
        if (n > 0 && ::write(fd_, buf, static_cast<size_t>(n)) != n) ++badLines;
    }

    int fd_ = -1, keep_ = -1;
    std::string in_;
    uint32_t tick_ = 0, heardMs_ = 0;
    bool heard_ = false;
};

SimPico::SimPico(const std::filesystem::path& port) : impl_(new Impl(port)) {}
SimPico::~SimPico() = default;
void SimPico::step(uint32_t nowMs) { impl_->step(nowMs); }
std::string SimPico::state() const { return fb::stateName(impl_->sm.state()); }
float SimPico::goalDeg() const { return impl_->sm.goalDeg(); }
int SimPico::badLines() const { return impl_->badLines; }
