// Fastbreak messages between the laptop and the Pico 2.
// One ASCII line per message, ending in '\n'. See docs/architecture.md.
//
// Rules parse() enforces:
// - At most kMaxLine characters before the '\n'. A trailing "\r\n" is fine.
// - Words split by one or more spaces. Leading and trailing spaces are fine.
// - Lowercase command names only. "ANGLE 5" is Invalid.
// - Numbers are plain decimals like -12.5 or 7. No exponents, hex, nan or inf,
//   and their size must be under kMaxAbsValue.
// - Status and fault names are 1 to 11 characters of a-z, 0-9 and '_'.
// Header-only, no OpenCV or Pico SDK, so both sides can use it and it can be
// tested on the laptop.
#pragma once

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <initializer_list>

namespace proto {

constexpr int kMaxLine = 32;       // characters, not counting '\n'
constexpr float kMaxAbsValue = 1000.f;  // angles past this are junk, not real data

enum class Type {
    Angle, Target, None,            // laptop to Pico, one per frame while following
    Stop, Turn, Limits, LimitsOff,  // laptop to Pico, start and stop screen
    Status, Fault, At, Pose,        // Pico to laptop
    Invalid
};

struct Message {
    Type type = Type::Invalid;
    float value = 0.f;   // angle, target, turn, at or yaw, in degrees. For limits, one end
    float value2 = 0.f;  // limits only: the other end
    uint32_t tUs = 0;    // pose only: Pico time in microseconds
    char text[12] = {};  // status or fault name
};

namespace detail {

// True if s is a plain decimal: optional sign, digits, optional '.' and more
// digits, with at least one digit. Rejects "nan", "inf", "1e5", "0x10", "5.".
inline bool isPlainDecimal(const char* s) {
    if (*s == '+' || *s == '-') ++s;
    int digits = 0;
    while (*s >= '0' && *s <= '9') { ++s; ++digits; }
    if (*s == '.') {
        ++s;
        int frac = 0;
        while (*s >= '0' && *s <= '9') { ++s; ++frac; }
        if (frac == 0) return false;
        digits += frac;
    }
    return digits > 0 && *s == '\0';
}

// Parses one plain decimal that must fill the whole token. Returns false on
// junk or on a value too big to be an angle.
inline bool parseFloat(const char* s, float& out) {
    if (s == nullptr || !isPlainDecimal(s)) return false;
    const float v = std::strtof(s, nullptr);
    if (!(v > -kMaxAbsValue && v < kMaxAbsValue)) return false;  // also catches NaN
    out = v;
    return true;
}

// Digits only, and must fit in 32 bits.
inline bool parseU32(const char* s, uint32_t& out) {
    if (s == nullptr || *s == '\0') return false;
    uint64_t v = 0;
    for (; *s != '\0'; ++s) {
        if (*s < '0' || *s > '9') return false;
        v = v * 10 + static_cast<uint64_t>(*s - '0');
        if (v > 0xFFFFFFFFull) return false;
    }
    out = static_cast<uint32_t>(v);
    return true;
}

// A status or fault name: lowercase letters, digits and '_' only.
inline bool isWord(const char* s) {
    if (*s == '\0') return false;
    for (; *s != '\0'; ++s) {
        const bool ok = (*s >= 'a' && *s <= 'z') || (*s >= '0' && *s <= '9') || *s == '_';
        if (!ok) return false;
    }
    return true;
}

inline bool copyWord(const char* s, char* out, int size) {
    if (s == nullptr || !isWord(s)) return false;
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
    } else if (std::strcmp(cmd, "stop") == 0 && count == 1) {
        out.type = Type::Stop;
    } else if (std::strcmp(cmd, "turn") == 0 && count == 2 && detail::parseFloat(tok[1], out.value)) {
        out.type = Type::Turn;
    } else if (std::strcmp(cmd, "limits") == 0 && count == 2 && std::strcmp(tok[1], "off") == 0) {
        out.type = Type::LimitsOff;
    } else if (std::strcmp(cmd, "limits") == 0 && count == 3 &&
               detail::parseFloat(tok[1], out.value) && detail::parseFloat(tok[2], out.value2)) {
        out.type = Type::Limits;
    } else if (std::strcmp(cmd, "at") == 0 && count == 2 && detail::parseFloat(tok[1], out.value)) {
        out.type = Type::At;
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
    if (out == nullptr || size <= 0) return -1;
    // Unused values are 0, so checking both every time is fine. Also catches NaN.
    for (const float v : {m.value, m.value2}) {
        if (!(v > -kMaxAbsValue && v < kMaxAbsValue)) return -1;
    }
    const bool hasText = m.type == Type::Status || m.type == Type::Fault;
    if (hasText && (std::memchr(m.text, '\0', sizeof(m.text)) == nullptr || !detail::isWord(m.text))) {
        return -1;
    }
    int n = -1;
    switch (m.type) {
        case Type::Angle:  n = std::snprintf(out, size, "angle %.2f\n", m.value); break;
        case Type::Target: n = std::snprintf(out, size, "target %.2f\n", m.value); break;
        case Type::None:   n = std::snprintf(out, size, "none\n"); break;
        case Type::Stop:   n = std::snprintf(out, size, "stop\n"); break;
        case Type::Turn:   n = std::snprintf(out, size, "turn %.2f\n", m.value); break;
        case Type::Limits: n = std::snprintf(out, size, "limits %.2f %.2f\n", m.value, m.value2); break;
        case Type::LimitsOff: n = std::snprintf(out, size, "limits off\n"); break;
        case Type::At:     n = std::snprintf(out, size, "at %.2f\n", m.value); break;
        case Type::Status: n = std::snprintf(out, size, "status %s\n", m.text); break;
        case Type::Fault:  n = std::snprintf(out, size, "fault %s\n", m.text); break;
        case Type::Pose:
            n = std::snprintf(out, size, "pose %.2f %lu\n", m.value,
                              static_cast<unsigned long>(m.tUs));
            break;
        case Type::Invalid: return -1;
    }
    if (n < 0 || n >= size || n > kMaxLine + 1) return -1;
    return n;
}

// Small helpers so callers don't fill in Message by hand.
inline Message makeAngle(float deg)  { Message m; m.type = Type::Angle;  m.value = deg; return m; }
inline Message makeTarget(float deg) { Message m; m.type = Type::Target; m.value = deg; return m; }
inline Message makeNone()            { Message m; m.type = Type::None; return m; }
inline Message makeStop()            { Message m; m.type = Type::Stop; return m; }
inline Message makeTurn(float deg)   { Message m; m.type = Type::Turn;   m.value = deg; return m; }
inline Message makeAt(float deg)     { Message m; m.type = Type::At;     m.value = deg; return m; }
inline Message makeLimitsOff()       { Message m; m.type = Type::LimitsOff; return m; }
inline Message makeLimits(float aDeg, float bDeg) {
    Message m; m.type = Type::Limits; m.value = aDeg; m.value2 = bDeg; return m;
}
inline Message makePose(float yawDeg, uint32_t tUs) {
    Message m; m.type = Type::Pose; m.value = yawDeg; m.tUs = tUs; return m;
}
// These two return an Invalid message if the name is empty, too long (over 11
// characters) or has characters other than a-z, 0-9 and '_'.
inline Message makeStatus(const char* state) {
    Message m;
    if (detail::copyWord(state, m.text, sizeof(m.text))) m.type = Type::Status;
    return m;
}
inline Message makeFault(const char* what) {
    Message m;
    if (detail::copyWord(what, m.text, sizeof(m.text))) m.type = Type::Fault;
    return m;
}

}  // namespace proto
