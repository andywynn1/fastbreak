// Talk to the Pico by hand. Type a message, press Enter, see the reply.
//
//   ./build/serial_cli                         # finds /dev/cu.usbmodem* by itself
//   ./build/serial_cli /dev/cu.usbmodem1101    # or name the port
//
// Examples: "angle 10", "target -5", "none". Ctrl-D or "quit" to exit.
// Lines that shared/protocol.hpp rejects are not sent, so you see typos here
// instead of wondering why the Pico went quiet.

#include "link/serial_port.hpp"
#include "protocol.hpp"

#include <glob.h>
#include <poll.h>
#include <unistd.h>

#include <chrono>
#include <cstdio>
#include <string>

namespace {

std::string findPort() {
    std::string found;
    glob_t g{};
    if (glob("/dev/cu.usbmodem*", 0, nullptr, &g) == 0 && g.gl_pathc > 0) {
        found = g.gl_pathv[0];
        if (g.gl_pathc > 1) std::printf("More than one port, using %s\n", found.c_str());
    }
    globfree(&g);
    if (found.empty()) {
        // Linux names the Pico's port differently.
        if (glob("/dev/ttyACM*", 0, nullptr, &g) == 0 && g.gl_pathc > 0) found = g.gl_pathv[0];
        globfree(&g);
    }
    return found;
}

double nowMs() {
    using namespace std::chrono;
    return duration<double, std::milli>(steady_clock::now().time_since_epoch()).count();
}

}  // namespace

int main(int argc, char** argv) {
    std::string path = argc > 1 ? argv[1] : findPort();
    if (path.empty()) {
        std::printf("No Pico found. Plug it in, or pass the port: serial_cli /dev/cu.usbmodemXXXX\n");
        return 1;
    }

    fb::SerialPort port;
    if (!port.open(path)) {
        std::perror(("Can't open " + path).c_str());
        return 1;
    }
    std::printf("Connected to %s. Type a message and press Enter. Ctrl-D to quit.\n", path.c_str());

    double sentAt = -1.0;  // time of the last send, for a rough round trip
    std::string typed;     // keyboard bytes not yet split into lines
    for (;;) {
        // Wait up to 10 ms for keyboard input. read() instead of std::cin, so
        // pasting several lines at once doesn't leave some stuck in a buffer.
        pollfd in{STDIN_FILENO, POLLIN, 0};
        if (poll(&in, 1, 10) > 0) {
            char buf[256];
            ssize_t n = read(STDIN_FILENO, buf, sizeof(buf));
            if (n <= 0) break;  // Ctrl-D
            typed.append(buf, static_cast<size_t>(n));
        }

        bool quit = false;
        for (size_t nl; (nl = typed.find('\n')) != std::string::npos;) {
            std::string line = typed.substr(0, nl);
            typed.erase(0, nl + 1);
            if (!line.empty() && line.back() == '\r') line.pop_back();
            if (line == "quit" || line == "exit") quit = true;
            if (quit || line.empty()) continue;

            if (proto::parse(line.c_str()).type == proto::Type::Invalid) {
                std::printf("  not a valid message, not sent\n");
                continue;
            }
            if (!port.writeLine(line + "\n")) {
                std::printf("  write failed\n");
                continue;
            }
            sentAt = nowMs();
        }
        if (quit) break;

        // Print everything the Pico sent. Right after a send, wait up to 100 ms
        // for the reply so the round trip time is honest. Otherwise don't wait.
        std::string reply;
        int waitMs = sentAt >= 0 ? 100 : 0;
        while (port.readLine(reply, waitMs)) {
            waitMs = 0;
            if (sentAt >= 0) {
                std::printf("< %s   (%.1f ms)\n", reply.c_str(), nowMs() - sentAt);
                sentAt = -1.0;
            } else {
                std::printf("< %s\n", reply.c_str());
            }
        }
        std::fflush(stdout);

        if (!port.isOpen()) {
            std::printf("Pico disconnected.\n");
            return 1;
        }
    }
    return 0;
}
