# Fastbreak firmware (Pico 2)

Bare-metal C++ on the Pico SDK. Reads the IMU, estimates camera yaw, runs the state machine and moves the servo. Core 0 runs the control loop, core 1 runs USB. See `docs/architecture.md`.

## Setup (Mac)

```bash
brew install cmake
brew install --cask gcc-arm-embedded
git clone https://github.com/raspberrypi/pico-sdk.git ~/pico-sdk
cd ~/pico-sdk && git submodule update --init
export PICO_SDK_PATH=~/pico-sdk   # add this to ~/.zshrc
```

## Build

From the `firmware/` folder:

```bash
cmake -S . -B build
cmake --build build -j
```

This makes `build/fastbreak_fw.uf2`.

## Flash

Hold BOOTSEL while plugging in the Pico, then drag `fastbreak_fw.uf2` onto the drive that appears.

## Test without the laptop app

```bash
screen /dev/cu.usbmodem* 115200
```

Type `angle 10` and press Enter. Quit `screen` with `Ctrl-A` then `K`.
