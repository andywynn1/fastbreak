// Fastbreak messages between the laptop and the Pico 2.
// One ASCII line per message, ending in '\n'. See docs/architecture.md.
// Header-only, no OpenCV or Pico SDK, so both sides can use it and it can be
// tested on the laptop.
#pragma once

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace proto {

constexpr int kMaxLine = 32;

enum class Type { Angle, Target, None, Status, Fault, Pose, Invalid };

struct Message {
    Type type = Type::Invalid;
    float value = 0.f;   // angle, target or yaw, in degrees
    uint32_t tUs = 0;    // pose only: Pico time in microseconds
    char text[12] = {};  // status or fault name
};

namespace detail {

// Parses one float that must fill the whole token. Returns false on junk.
inline bool parseFloat(const char* s, float& out) {
    if (s == nullptr || *s == '\0') return false;
    char* end = nullptr;
    out = std::strtof(s, &end);
    return end != s && *end == '\0';
}

inline bool parseU32(const char* s, uint32_t& out) {
    if (s == nullptr || *s < '0' || *s > '9') return false;
    char* end = nullptr;
    unsigned long v = std::strtoul(s, &end, 10);
    if (*end != '\0') return false;
    out = static_cast<uint32_t>(v);
    return true;
}

inline bool copyWord(const char* s, char* out, int size) {
    int n = static_cast<int>(std::strlen(s));
    if (n == 0 || n >= size) return false;
    std::memcpy(out, s, n + 1);
    return true;
}

}  // namespace detail

// Parses one line, with or without the trailing newline. Never throws.
// Returns a message with type Invalid on bad input.
inline Message parse(const char* line) {
    Message m;
    if (line == nullptr) return m;

    char buf[kMaxLine + 1];
    int n = static_cast<int>(std::strlen(line));
    while (n > 0 && (line[n - 1] == '\n' || line[n - 1] == '\r')) --n;
    if (n == 0 || n > kMaxLine) return m;
    std::memcpy(buf, line, n);
    buf[n] = '\0';

    // Split into at most three space-separated tokens.
    char* tok[3] = {nullptr, nullptr, nullptr};
    int count = 0;
    for (char* p = buf; *p != '\0';) {
        while (*p == ' ') *p++ = '\0';
        if (*p == '\0') break;
        if (count == 3) return m;  // too many tokens
        tok[count++] = p;
        while (*p != '\0' && *p != ' ') ++p;
    }
    if (count == 0) return m;

    const char* cmd = tok[0];
    Message out;
    if (std::strcmp(cmd, "angle") == 0 && count == 2 && detail::parseFloat(tok[1], out.value)) {
        out.type = Type::Angle;
    } else if (std::strcmp(cmd, "target") == 0 && count == 2 && detail::parseFloat(tok[1], out.value)) {
        out.type = Type::Target;
    } else if (std::strcmp(cmd, "none") == 0 && count == 1) {
        out.type = Type::None;
    } else if (std::strcmp(cmd, "status") == 0 && count == 2 &&
               detail::copyWord(tok[1], out.text, sizeof(out.text))) {
        out.type = Type::Status;
    } else if (std::strcmp(cmd, "fault") == 0 && count == 2 &&
               detail::copyWord(tok[1], out.text, sizeof(out.text))) {
        out.type = Type::Fault;
    } else if (std::strcmp(cmd, "pose") == 0 && count == 3 &&
               detail::parseFloat(tok[1], out.value) && detail::parseU32(tok[2], out.tUs)) {
        out.type = Type::Pose;
    } else {
        return m;
    }
    return out;
}

// Writes the message plus '\n' into out. Returns the length, or -1 if it
// doesn't fit or the message is Invalid.
inline int format(const Message& m, char* out, int size) {
    int n = -1;
    switch (m.type) {
        case Type::Angle:  n = std::snprintf(out, size, "angle %.2f\n", m.value); break;
        case Type::Target: n = std::snprintf(out, size, "target %.2f\n", m.value); break;
        case Type::None:   n = std::snprintf(out, size, "none\n"); break;
        case Type::Status: n = std::snprintf(out, size, "status %s\n", m.text); break;
        case Type::Fault:  n = std::snprintf(out, size, "fault %s\n", m.text); break;
        case Type::Pose:
            n = std::snprintf(out, size, "pose %.2f %lu\n", m.value,
                              static_cast<unsigned long>(m.tUs));
            break;
        case Type::Invalid: return -1;
    }
    if (n < 0 || n >= size) return -1;
    return n;
}

// Small helpers so callers don't fill in Message by hand.
inline Message makeAngle(float deg)  { Message m; m.type = Type::Angle;  m.value = deg; return m; }
inline Message makeTarget(float deg) { Message m; m.type = Type::Target; m.value = deg; return m; }
inline Message makeNone()            { Message m; m.type = Type::None; return m; }
inline Message makePose(float yawDeg, uint32_t tUs) {
    Message m; m.type = Type::Pose; m.value = yawDeg; m.tUs = tUs; return m;
}
inline Message makeStatus(const char* state) {
    Message m; m.type = Type::Status; detail::copyWord(state, m.text, sizeof(m.text)); return m;
}
inline Message makeFault(const char* what) {
    Message m; m.type = Type::Fault; detail::copyWord(what, m.text, sizeof(m.text)); return m;
}

}  // namespace proto
