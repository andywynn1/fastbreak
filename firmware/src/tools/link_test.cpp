// Bring-up test for the USB link. No IMU or servo needed.
//
// Core 1 runs the real USB link (link/usb_link.cpp). Core 0 blinks the LED and
// sends every valid message straight back, formatted by shared/protocol.hpp.
// So "angle 10" comes back as "angle 10.00" and "none" comes back as "none".
// Malformed lines get no reply, the same as in the real firmware.
//
// The LED blinks once a second. It flashes fast for a moment after each
// valid message, so you can see messages arrive without a terminal.

#include "link/usb_link.hpp"

#include "pico/multicore.h"
#include "pico/stdlib.h"

using namespace fb;

int main() {
    usbLinkInit();
    multicore_launch_core1(usbLinkCore1Main);

    gpio_init(PICO_DEFAULT_LED_PIN);  // GPIO 25 on the Pico 2
    gpio_set_dir(PICO_DEFAULT_LED_PIN, GPIO_OUT);

    constexpr uint32_t kBlinkMs = 500;      // half period of the normal blink
    constexpr uint32_t kFlashMs = 50;       // half period after a message
    constexpr uint32_t kFlashForMs = 300;   // how long the fast flash lasts

    bool led = false;
    uint32_t lastToggleMs = 0;
    uint32_t lastMsgMs = 0;
    bool gotAny = false;

    for (;;) {
        const uint32_t nowMs = to_ms_since_boot(get_absolute_time());

        proto::Message m;
        while (usbLinkPopCommand(m)) {
            usbLinkSend(m);  // echo it back
            lastMsgMs = nowMs;
            gotAny = true;
        }

        const bool flashing = gotAny && nowMs - lastMsgMs < kFlashForMs;
        const uint32_t half = flashing ? kFlashMs : kBlinkMs;
        if (nowMs - lastToggleMs >= half) {
            led = !led;
            gpio_put(PICO_DEFAULT_LED_PIN, led);
            lastToggleMs = nowMs;
        }

        sleep_ms(1);
    }
}
