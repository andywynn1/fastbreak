# Fastbreak host (computer vision)

C++ app that runs on the laptop. It reads the camera, finds the players and sends the target angle to the Pico 2. See `docs/architecture.md` for how the code is split up.

Right now it opens a video file or camera, finds people with YOLO26n, gives each one an ID, draws them and prints the FPS.

## Setup (Mac)

```bash
brew install cmake opencv pkg-config
```

## Model

Run this once. It needs Python 3.13 and makes its own venv in `tools/.venv`:

```bash
./tools/export_model.sh      # writes models/yolo26n.onnx
```

## Build

From the `host/` folder:

```bash
cmake -S . -B build
cmake --build build -j
ctest --test-dir build --output-on-failure   # all tests
```

In VS Code, open the `host/` folder and use the CMake Tools extension to configure and build.

## Run

```bash
./build/fastbreak --source 0                  # Mac webcam
./build/fastbreak --source data/game1.mp4     # video file
./build/fastbreak --source data/game1.mp4 --headless   # no window, FPS only
./build/fastbreak --source 0 --port /dev/cu.usbmodem1101   # send angles to the Pico
```

Press `q` or `Esc` to quit.

Once a second it prints the FPS and how many ms each stage takes. When it quits it prints a summary for the whole run. "Camera to angle" is how old a frame is when its angle is ready. The debug window costs about 16 ms a frame, so use `--headless` when the mount is running for real.

Green boxes are players with their ID. Red boxes are refs (ignored) and people who have stood still for 10 s (they count very little). An arrow shows where a moving player will be in half a second. Thin gray boxes are the raw detections. The yellow line is where the camera should aim. The thin dark line is the plain middle of the group, to compare.

Options:

| Option | Meaning |
| --- | --- |
| `--source` | Camera index or video file path. Default `0`. |
| `--port` | Pico serial port. Leave it out to run without the Pico. |
| `--model` | ONNX model path. Default `models/yolo26n.onnx`. |
| `--backend` | `dnn` (OpenCV DNN, default) or `ort` (ONNX Runtime + CoreML, if installed). |
| `--mode` | `rel` (relative angles, default) or `abs` (absolute targets). |
| `--fov` | Camera horizontal field of view in degrees. Default `78`. |
| `--floor-line` | Ignore people whose feet are above a line you click (`c` clears it). Saved in `data/settings.yml`. Only for a camera that never moves. Off by default. |
| `--headless` | Run without a window. |

Test videos go in `host/data/` and models go in `host/models/`. Git ignores video and model files.
