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

The re-ID network is only needed for `--reid`. It comes ready to use (9.9 MB, AGPL-3.0 license like the detector):

```bash
curl -L -o models/yolo26n-reid.onnx https://github.com/ultralytics/assets/releases/download/v8.4.0/yolo26n-reid.onnx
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

The mount holds still until you press start. The bar under the picture has these buttons, each with a key:

| Button | Key | What it does |
| --- | --- | --- |
| Start, Stop | space | Follow the game, or hold still |
| Turn | `a`, `d` | Turn the camera 5 degrees left or right |
| Set left end, Set right end | `[`, `]` | Turn the camera to one end of the court, then press this. The camera stays between the two ends |
| Clear ends | `r` | Forget both ends |

All but start only work while stopped. Set the ends again when the tripod moves. With `--headless` the mount follows right away.

To try it without the Pico, run the pretend one in one terminal and the app in another:

```bash
./build/sim_pico
```

```bash
./build/fastbreak --source data/game3.mp4 --port /tmp/fastbreak_pico
```

It prints where the mount would point. The video does not turn with it, so it only shows that the buttons and messages work.

Once a second it prints the FPS and how many ms each stage takes. When it quits it prints a summary for the whole run. "Camera to angle" is how old a frame is when its angle is ready. The debug window costs about 16 ms a frame, so use `--headless` when the mount is running for real.

Green boxes are players with their ID. Red boxes are refs (ignored) and people who have stood still for 10 s or are right at the camera with their feet out of the picture (both count very little). An arrow shows where a moving player will be in half a second. Thin gray boxes are the raw detections. The yellow line is where the camera should aim. The thin dark line is the plain middle of the group, to compare.

To name a player, click them in the window, then press `1` to `9`, or `0` for player 10. They turn blue with `P` and their number. If the tracker loses them and gives them a new ID, click and press the same number again. `x` clears a number. Clicking is off while `--floor-line` is on, because clicks set the line then.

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
| `--reid` | Tell players apart with a second network, so lost players can get their old ID back. Slower: about 17 FPS instead of 27. |

## Filter score

```bash
./build/filter_score                  # does the aim follow only the players? takes about 10 seconds
./build/filter_score refStripes=2.5   # try a setting without building again
```

It replays 12 labeled 30 second stretches from four games. It prints how many refs and background people still count toward the aim, how many players are left out, and how far that pulls the aim off. The labels are in `data/id_labels/*.people`, not in Git.

## ID score

```bash
./build/id_score                  # how well player IDs hold up, takes a few seconds
./build/id_score --reid           # the same with the re-ID network
./build/id_score maxMissed=60     # try a tracker setting without building again
```

It replays six labeled 30 second stretches from three games and prints how often the ID is right, how often a player gets a new ID, and how often an ID jumps to another player. The labels are in `data/id_labels/`, next to the videos and not in Git. The first run takes about two minutes, because it has to run the detector, and so does the first one with `--reid`.

Test videos go in `host/data/` and models go in `host/models/`. Git ignores video and model files.
