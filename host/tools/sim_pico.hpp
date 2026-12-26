// A pretend Pico for the Mac: the real state machine and messages from firmware/,
// behind a pseudo terminal that looks like a serial port. The servo is a simple lag.
// Only the .cpp includes firmware headers, because both sides have a config.hpp.
#pragma once

#include <cstdint>
#include <filesystem>
#include <memory>
#include <string>

class SimPico {
public:
    // Makes port a link to the pretend serial port.
    explicit SimPico(const std::filesystem::path& port);
    ~SimPico();

    void step(uint32_t nowMs);  // one control loop, call every kStepMs

    static constexpr int kStepMs = 5;
    std::string state() const;  // "stopped", "tracking" and so on
    float goalDeg() const;      // where the camera heads now
    int badLines() const;       // lines it could not read or send

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};
