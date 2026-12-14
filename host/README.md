# Fastbreak host (computer vision)

C++ app that runs on the laptop. It reads the camera, finds the players and sends the target angle to the Pico 2.

Right now it opens a video file or camera, shows the frames and prints the FPS.

## Setup (Mac)

```bash
brew install cmake opencv pkg-config
```

## Build

From the `host/` folder:

```bash
cmake -S . -B build
cmake --build build -j
```

In VS Code, open the `host/` folder and use the CMake Tools extension to configure and build.

## Run

```bash
./build/fastbreak --source 0                  # Mac webcam
./build/fastbreak --source data/game1.mp4     # video file
./build/fastbreak --source data/game1.mp4 --headless   # no window, FPS only
```

Press `q` or `Esc` to quit.

Options:

| Option | Meaning |
| --- | --- |
| `--source` | Camera index or video file path. Default `0`. |
| `--port` | Pico serial port. Not used yet. |
| `--headless` | Run without a window. |

Test videos go in `host/data/`. Git ignores video files.
