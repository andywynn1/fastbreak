# Third-party code

The IMU code starts with raw register reads. Once it works, add ST's LSM6DSOX driver here:

```bash
git submodule add https://github.com/STMicroelectronics/lsm6dsox-pid.git firmware/third_party/lsm6dsox-pid
```
