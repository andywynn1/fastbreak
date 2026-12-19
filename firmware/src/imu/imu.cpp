#include "imu/imu.hpp"

#include "config.hpp"

#include "hardware/gpio.h"
#include "hardware/i2c.h"
#include "pico/stdlib.h"

namespace fb {

namespace {

constexpr uint8_t kWhoAmI = 0x0F;      // reads 0x6C
constexpr uint8_t kCtrl2G = 0x11;
constexpr uint8_t kOutZLG = 0x26;
constexpr float kDpsPerLsb = 0.00875f; // 250 dps full scale

bool writeReg(uint8_t reg, uint8_t value) {
    uint8_t buf[2] = {reg, value};
    return i2c_write_blocking(i2c0, cfg::kImuAddr, buf, 2, false) == 2;
}

bool readRegs(uint8_t reg, uint8_t* out, size_t n) {
    if (i2c_write_blocking(i2c0, cfg::kImuAddr, &reg, 1, true) != 1) return false;
    return i2c_read_blocking(i2c0, cfg::kImuAddr, out, n, false) == static_cast<int>(n);
}

}  // namespace

bool Imu::init() {
    i2c_init(i2c0, 400 * 1000);
    gpio_set_function(cfg::kImuSdaPin, GPIO_FUNC_I2C);
    gpio_set_function(cfg::kImuSclPin, GPIO_FUNC_I2C);
    gpio_pull_up(cfg::kImuSdaPin);  // the breakout also has pull-ups
    gpio_pull_up(cfg::kImuSclPin);

    uint8_t id = 0;
    if (!readRegs(kWhoAmI, &id, 1) || id != 0x6C) return false;
    return writeReg(kCtrl2G, 0x60);  // 416 Hz, 250 dps
}

bool Imu::readGyroZ(float& dps) {
    uint8_t raw[2];
    if (!readRegs(kOutZLG, raw, 2)) {
        ++failCount_;
        return false;
    }
    failCount_ = 0;
    const int16_t counts = static_cast<int16_t>(raw[0] | (raw[1] << 8));
    dps = counts * kDpsPerLsb;
    return true;
}

bool Imu::calibrateBias(int samples) {
    float sum = 0.f;
    int good = 0;
    for (int i = 0; i < samples; ++i) {
        float dps;
        if (readGyroZ(dps)) {
            sum += dps;
            ++good;
        }
        sleep_ms(3);
    }
    if (good < samples / 2) return false;
    bias_ = sum / good;
    return true;
}

}  // namespace fb
