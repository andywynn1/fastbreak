#include "servo/servo.hpp"

#include "config.hpp"

#include "hardware/clocks.h"
#include "hardware/gpio.h"
#include "hardware/pwm.h"

namespace fb {

void Servo::init(int pin) {
    pin_ = pin;
    gpio_set_function(pin_, GPIO_FUNC_PWM);
    const uint slice = pwm_gpio_to_slice_num(pin_);
    pwm_config c = pwm_get_default_config();
    // 1 tick = 1 us, 20000 ticks = 20 ms = 50 Hz.
    pwm_config_set_clkdiv(&c, clock_get_hz(clk_sys) / 1000000.f);
    pwm_config_set_wrap(&c, 20000 - 1);
    pwm_init(slice, &c, true);
    setAngle(0.f);
}

void Servo::setAngle(float deg) {
    if (deg > cfg::kLimitDeg) deg = cfg::kLimitDeg;
    if (deg < -cfg::kLimitDeg) deg = -cfg::kLimitDeg;
    commanded_ = deg;
    // TODO: check the sign on the bench. Flip kUsPerDeg if right is negative.
    const float us = cfg::kServoCenterUs + deg * cfg::kUsPerDeg;
    pwm_set_gpio_level(pin_, static_cast<uint16_t>(us));
}

}  // namespace fb
