// USB serial link. Runs on core 1. Core 0 talks to it only through two
// queue_t queues, which are safe across cores.
#pragma once

#include "protocol.hpp"  // shared/protocol.hpp

namespace fb {

// Call from core 0 before launching core 1.
void usbLinkInit();

// Core 1 entry point. Never returns.
void usbLinkCore1Main();

// Core 0 side. Both return immediately.
bool usbLinkPopCommand(proto::Message& out);  // false if nothing waiting
bool usbLinkSend(const proto::Message& msg);  // false if the outgoing queue is full

}  // namespace fb
