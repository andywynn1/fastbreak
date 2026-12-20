#include "link/usb_link.hpp"

#include "pico/stdlib.h"
#include "pico/util/queue.h"

#include <cstdio>

namespace fb {

namespace {

queue_t commandQueue;   // core 1 -> core 0
queue_t outgoingQueue;  // core 0 -> core 1

}  // namespace

void usbLinkInit() {
    queue_init(&commandQueue, sizeof(proto::Message), 16);
    queue_init(&outgoingQueue, sizeof(proto::Message), 32);
}

void usbLinkCore1Main() {
    // Starting USB here keeps its interrupts on core 1, away from the control loop.
    stdio_usb_init();

    char line[proto::kMaxLine + 2];
    int len = 0;
    bool discarding = false;  // true while skipping the rest of a too-long line
    for (;;) {
        // Read whatever bytes are waiting and split them into lines.
        int c;
        while ((c = getchar_timeout_us(0)) != PICO_ERROR_TIMEOUT) {
            if (c == '\n' || c == '\r') {
                // Terminals like screen send '\r' on Enter, programs send '\n'.
                // Taking either one, and skipping empty lines, handles both and "\r\n".
                if (len > 0 && !discarding) {
                    line[len] = '\0';
                    const proto::Message m = proto::parse(line);
                    if (m.type != proto::Type::Invalid) queue_try_add(&commandQueue, &m);
                }
                len = 0;  // malformed lines are dropped
                discarding = false;
            } else if (discarding) {
                // Still inside a too-long line. Its tail must not count as a message.
            } else if (len < proto::kMaxLine) {
                line[len++] = static_cast<char>(c);
            } else {
                len = 0;  // too long, drop the whole line
                discarding = true;
            }
        }

        // Send whatever core 0 queued.
        proto::Message out;
        while (queue_try_remove(&outgoingQueue, &out)) {
            char buf[proto::kMaxLine + 2];
            if (proto::format(out, buf, sizeof(buf)) > 0 && stdio_usb_connected()) {
                fputs(buf, stdout);
            }
        }
        fflush(stdout);
        sleep_us(200);
    }
}

bool usbLinkPopCommand(proto::Message& out) { return queue_try_remove(&commandQueue, &out); }

bool usbLinkSend(const proto::Message& msg) { return queue_try_add(&outgoingQueue, &msg); }

}  // namespace fb
