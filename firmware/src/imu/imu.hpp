// LSM6DSOX gyro over I2C. Only gyro z is used: the camera only pans.
#pragma once

namespace fb {

class Imu {
public:
    bool init();                      // I2C at 400 kHz, checks WHO_AM_I, gyro at 416 Hz
    bool readGyroZ(float& dps);       // raw rate, bias not removed. False if the read fails
    bool calibrateBias(int samples);  // average while the mount is still at startup
    float bias() const { return bias_; }
    bool faulted() const { return failCount_ >= 3; }  // three failed reads in a row

private:
    float bias_ = 0.f;
    int failCount_ = 0;
};

}  // namespace fb
