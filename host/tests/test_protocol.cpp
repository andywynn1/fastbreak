// Checks shared/protocol.hpp. Run with: ctest --test-dir build
#include "protocol.hpp"

#include <cmath>
#include <cstdio>
#include <cstring>

static int failures = 0;

#define CHECK(cond)                                                     \
    do {                                                                \
        if (!(cond)) {                                                  \
            std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
            ++failures;                                                 \
        }                                                               \
    } while (0)

int main() {
    using proto::Type;

    auto a = proto::parse("angle -12.5\n");
    CHECK(a.type == Type::Angle && std::fabs(a.value + 12.5f) < 1e-4f);

    CHECK(proto::parse("target 30").type == Type::Target);
    CHECK(proto::parse("none").type == Type::None);

    auto s = proto::parse("status linklost\r\n");
    CHECK(s.type == Type::Status && std::strcmp(s.text, "linklost") == 0);

    auto p = proto::parse("pose 4.25 123456");
    CHECK(p.type == Type::Pose && p.tUs == 123456u && std::fabs(p.value - 4.25f) < 1e-4f);

    // Malformed lines are Invalid.
    CHECK(proto::parse("").type == Type::Invalid);
    CHECK(proto::parse("angle").type == Type::Invalid);
    CHECK(proto::parse("angle abc").type == Type::Invalid);
    CHECK(proto::parse("angle 5 6").type == Type::Invalid);
    CHECK(proto::parse("pose 1.0 -5").type == Type::Invalid);
    CHECK(proto::parse("jump 3").type == Type::Invalid);
    CHECK(proto::parse("angle 1.000000000000000000000000000000000").type == Type::Invalid);

    // Format then parse gives the same message back.
    char buf[proto::kMaxLine + 2];
    CHECK(proto::format(proto::makeAngle(7.5f), buf, sizeof(buf)) > 0);
    CHECK(std::strcmp(buf, "angle 7.50\n") == 0);
    CHECK(proto::parse(buf).type == Type::Angle);
    CHECK(proto::format(proto::makePose(-3.f, 42u), buf, sizeof(buf)) > 0);
    CHECK(proto::parse(buf).tUs == 42u);

    if (failures == 0) std::printf("All protocol tests passed\n");
    return failures == 0 ? 0 : 1;
}
