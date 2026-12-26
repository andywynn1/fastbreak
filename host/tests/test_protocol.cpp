// Checks shared/protocol.hpp. Run with: ctest --test-dir build --output-on-failure
#include "protocol.hpp"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>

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

using proto::Message;
using proto::Type;

static bool near(float a, float b) { return std::fabs(a - b) < 1e-4f; }
static bool invalid(const char* line) { return proto::parse(line).type == Type::Invalid; }

// Formats m and returns the text, or "" if format() refused it.
static std::string fmt(const Message& m) {
    char buf[proto::kMaxLine + 2];
    return proto::format(m, buf, sizeof(buf)) > 0 ? std::string(buf) : std::string();
}

static void laptopToPico() {
    auto a = proto::parse("angle -12.5\n");
    CHECK(a.type == Type::Angle && near(a.value, -12.5f));
    CHECK(near(proto::parse("angle 10").value, 10.f));
    CHECK(near(proto::parse("angle +3").value, 3.f));
    CHECK(near(proto::parse("angle 0").value, 0.f));
    CHECK(near(proto::parse("angle -0.25").value, -0.25f));
    CHECK(near(proto::parse("angle .5").value, 0.5f));
    CHECK(near(proto::parse("angle 999.9").value, 999.9f));

    auto t = proto::parse("target 30");
    CHECK(t.type == Type::Target && near(t.value, 30.f));

    CHECK(proto::parse("none").type == Type::None);
    CHECK(proto::parse("none\n").type == Type::None);
    CHECK(proto::parse("none\r\n").type == Type::None);

    CHECK(proto::parse("stop").type == Type::Stop);
    CHECK(invalid("stop 1"));
    auto turn = proto::parse("turn -5");
    CHECK(turn.type == Type::Turn && near(turn.value, -5.f));
    CHECK(invalid("turn"));
    auto l = proto::parse("limits -40 35.5");
    CHECK(l.type == Type::Limits && near(l.value, -40.f) && near(l.value2, 35.5f));
    CHECK(proto::parse("limits off").type == Type::LimitsOff);
    CHECK(invalid("limits"));
    CHECK(invalid("limits 5"));
    CHECK(invalid("limits off 5"));
    CHECK(invalid("limits 5 nan"));
}

static void picoToLaptop() {
    auto s = proto::parse("status linklost\r\n");
    CHECK(s.type == Type::Status && std::strcmp(s.text, "linklost") == 0);
    auto f = proto::parse("fault imu");
    CHECK(f.type == Type::Fault && std::strcmp(f.text, "imu") == 0);
    CHECK(proto::parse("status tracking_2").type == Type::Status);
    CHECK(proto::parse("status abcdefghijk").type == Type::Status);  // 11 chars, the max

    auto at = proto::parse("at -12.50");
    CHECK(at.type == Type::At && near(at.value, -12.5f));

    auto p = proto::parse("pose 4.25 123456");
    CHECK(p.type == Type::Pose && p.tUs == 123456u && near(p.value, 4.25f));
    CHECK(proto::parse("pose -1 4294967295").tUs == 4294967295u);  // largest u32
    CHECK(proto::parse("pose 0 0").type == Type::Pose);
}

static void whitespace() {
    CHECK(proto::parse("  angle 5").type == Type::Angle);
    CHECK(proto::parse("angle 5  ").type == Type::Angle);
    CHECK(proto::parse("angle    5").type == Type::Angle);
    CHECK(invalid(""));
    CHECK(invalid("\n"));
    CHECK(invalid("\r\n"));
    CHECK(invalid("   "));
    CHECK(invalid("angle\t5"));  // tabs are not separators
    CHECK(invalid("angle 5\rx"));  // '\r' only allowed at the end
    CHECK(invalid(nullptr));
}

static void badCommands() {
    CHECK(invalid("jump 3"));
    CHECK(invalid("ANGLE 5"));
    CHECK(invalid("Angle 5"));
    CHECK(invalid("angles 5"));
    CHECK(invalid("angle"));
    CHECK(invalid("angle 5 6"));
    CHECK(invalid("angle 5 6 7"));
    CHECK(invalid("none 1"));
    CHECK(invalid("target"));
    CHECK(invalid("status"));
    CHECK(invalid("status a b"));
    CHECK(invalid("fault"));
    CHECK(invalid("pose 1.0"));
    CHECK(invalid("pose 1.0 2 3"));
}

static void badNumbers() {
    CHECK(invalid("angle abc"));
    CHECK(invalid("angle 5x"));
    CHECK(invalid("angle 5."));
    CHECK(invalid("angle ."));
    CHECK(invalid("angle -"));
    CHECK(invalid("angle +-5"));
    CHECK(invalid("angle 1.2.3"));
    CHECK(invalid("angle nan"));
    CHECK(invalid("angle inf"));
    CHECK(invalid("angle -inf"));
    CHECK(invalid("angle 1e2"));
    CHECK(invalid("angle 0x10"));
    CHECK(invalid("angle 1,5"));
    CHECK(invalid("angle 1000"));   // at the limit
    CHECK(invalid("angle -1000"));
    CHECK(invalid("angle 99999999999999999999"));
    CHECK(invalid("pose 1.0 -5"));
    CHECK(invalid("pose 1.0 +5"));
    CHECK(invalid("pose 1.0 4294967296"));  // one past u32
    CHECK(invalid("pose 1.0 1.5"));
    CHECK(invalid("pose nan 5"));
}

static void badNames() {
    CHECK(invalid("status abcdefghijkl"));  // 12 chars, too long
    CHECK(invalid("status Tracking"));
    CHECK(invalid("status track-ing"));
    CHECK(invalid("fault i2c!"));
}

static void lengthLimit() {
    // Exactly kMaxLine characters is allowed. One more is not.
    std::string ok = "angle " + std::string(proto::kMaxLine - 7, '0') + "1";
    CHECK(static_cast<int>(ok.size()) == proto::kMaxLine);
    CHECK(proto::parse(ok.c_str()).type == Type::Angle);
    std::string tooLong = "angle " + std::string(proto::kMaxLine - 6, '0') + "1";
    CHECK(invalid(tooLong.c_str()));
    CHECK(invalid((tooLong + "\r\n").c_str()));
    CHECK(proto::parse((ok + "\r\n").c_str()).type == Type::Angle);  // "\r\n" not counted
}

static void formatting() {
    CHECK(fmt(proto::makeAngle(7.5f)) == "angle 7.50\n");
    CHECK(fmt(proto::makeAngle(-12.f)) == "angle -12.00\n");
    CHECK(fmt(proto::makeTarget(30.f)) == "target 30.00\n");
    CHECK(fmt(proto::makeNone()) == "none\n");
    CHECK(fmt(proto::makeStatus("tracking")) == "status tracking\n");
    CHECK(fmt(proto::makeFault("imu")) == "fault imu\n");
    CHECK(fmt(proto::makePose(-3.f, 42u)) == "pose -3.00 42\n");

    // Values parse() would reject are refused here too.
    CHECK(fmt(proto::makeAngle(NAN)).empty());
    CHECK(fmt(proto::makeAngle(INFINITY)).empty());
    CHECK(fmt(proto::makeAngle(1e6f)).empty());
    CHECK(fmt(Message{}).empty());  // Invalid

    // Bad names make an Invalid message, so nothing gets sent.
    CHECK(proto::makeStatus("").type == Type::Invalid);
    CHECK(proto::makeStatus("waytoolongname").type == Type::Invalid);
    CHECK(proto::makeStatus("Tracking").type == Type::Invalid);
    CHECK(proto::makeFault(nullptr).type == Type::Invalid);

    // Buffer too small.
    char tiny[6];
    CHECK(proto::format(proto::makeAngle(1.f), tiny, sizeof(tiny)) == -1);
    CHECK(proto::format(proto::makeNone(), nullptr, 10) == -1);
    char exact[6];  // "none\n" plus '\0'
    CHECK(proto::format(proto::makeNone(), exact, sizeof(exact)) == 5);
}

static void roundTrip() {
    // Every message type survives format -> parse.
    const Message msgs[] = {
        proto::makeAngle(-79.99f), proto::makeAngle(80.f), proto::makeTarget(0.01f),
        proto::makeNone(), proto::makeStatus("waiting"), proto::makeFault("imu"),
        proto::makePose(12.34f, 4294967295u), proto::makeStop(), proto::makeTurn(-5.f),
        proto::makeLimits(-40.f, 35.5f), proto::makeLimitsOff(), proto::makeAt(-12.5f),
    };
    for (const Message& m : msgs) {
        const std::string text = fmt(m);
        CHECK(!text.empty());
        const Message back = proto::parse(text.c_str());
        CHECK(back.type == m.type);
        CHECK(near(back.value, m.value));
        CHECK(near(back.value2, m.value2));
        CHECK(back.tUs == m.tUs);
        CHECK(std::strcmp(back.text, m.text) == 0);
    }

    // The largest values still fit in one line.
    CHECK(static_cast<int>(fmt(proto::makeLimits(-999.99f, -999.99f)).size()) <= proto::kMaxLine + 1);
    CHECK(static_cast<int>(fmt(proto::makePose(-999.99f, 4294967295u)).size()) <= proto::kMaxLine + 1);
    CHECK(static_cast<int>(fmt(proto::makeTarget(-999.99f)).size()) <= proto::kMaxLine + 1);
}

int main() {
    laptopToPico();
    picoToLaptop();
    whitespace();
    badCommands();
    badNumbers();
    badNames();
    lengthLimit();
    formatting();
    roundTrip();

    if (failures == 0) {
        std::printf("All %d protocol checks passed\n", checks);
        return 0;
    }
    std::printf("%d of %d checks failed\n", failures, checks);
    return 1;
}
