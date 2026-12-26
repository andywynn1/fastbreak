# Fastbreak code architecture

This doc describes how the code is split up. It covers the laptop app in `host/`, the Pico 2 firmware in `firmware/`, and the messages between them. It is a plan for the code, so names can change as we build.

## Big picture

```
 webcam ──USB──> laptop (host/)                        Pico 2 (firmware/)
                 capture -> detect -> filter -> track   usb link (core 1)
                 -> aim -> serial  ───── USB serial ──> state machine -> motion -> servo
                                   <──── status/pose ── imu -> yaw estimator (core 0)
```

The laptop decides where the camera should point. The Pico decides how to get there safely and smoothly. The only thing they share is a set of one-line text messages.

## Decisions this is built on

| Area | Decision |
| --- | --- |
| Host | C++17 on an M2 Mac, CMake, OpenCV from Homebrew |
| Capture | Generic webcam, 640 x 480 at 30 fps |
| Detector | YOLO26n ONNX through OpenCV DNN first. ONNX Runtime with CoreML is a drop-in swap if we run under 15 fps |
| Tracker | Our own ByteTrack-style tracker |
| Filters | Confidence 0.5, box size, per-track movement over time, striped ref shirts |
| Target | Weighted average of where players will be in half a second. Fast players count more |
| Host threads | Capture, infer and track, serial |
| Firmware | Pico 2, bare-metal C++ on the Pico SDK, USB CDC. Core 0 runs control, core 1 runs USB |
| Hardware | LSM6DSOX IMU over I2C, MG995 servo, limit of 80 degrees each side |
| States | Stopped, Waiting, Tracking, Lost, Search, Link lost |
| Estimator | Our own 1D yaw Kalman filter: servo command plus gyro z, with gyro bias as a state |
| Control | Stage 1 moves straight to the target. Stage 2 adds a motion profile and gyro damping. No PID |
| Messages | Relative `angle x` / `none` first. Both sides are built so an absolute mode can be turned on later |
| Later | Gyro-based camera motion correction in the tracker |

## Host app (`host/`)

### Modules

| Module | Folder | Job |
| --- | --- | --- |
| Types | `src/core/` | Shared structs: frame, detection, track, target. Clock helper |
| Capture | `src/capture/` | Opens the camera or a video file. Stamps each frame with its capture time |
| Detector | `src/detect/` | Runs YOLO26n and returns person boxes. Hidden behind an interface |
| Filters | `src/filter/` | Drops spectators, first per box and then per track |
| Tracker | `src/track/` | Gives each player a stable ID across frames |
| Aim | `src/aim/` | Turns tracked players into a target x and an angle |
| Link | `src/link/` | Serial port, message parsing, and the pose history for absolute mode |
| Debug view | `src/debug/` | Draws boxes, IDs, target and FPS |
| Start and stop bar | `src/ui/` | Buttons and keys under the picture: start, stop, turn the camera, set the two ends of the court |
| App | `src/main.cpp`, `src/config.hpp` | Reads options, starts threads, owns the config |

### Core types

```cpp
// src/core/types.hpp
using TimeUs = int64_t;               // microseconds on the laptop's steady clock
TimeUs nowUs();

struct Frame {
    cv::Mat image;
    TimeUs  captureUs = 0;            // when the frame came off the camera
    uint64_t index = 0;
};

struct Detection {
    cv::Rect2f box;                   // pixels, in the original frame
    float score = 0.f;
    cv::Vec3f color;                  // average jersey color
    float stripes = 0.f;              // how striped the shirt is
};

enum class Role { Player, Still, Ref };

struct Track {
    int id = -1;
    cv::Rect2f box;                   // smoothed box from the track's Kalman filter
    float score = 0.f;
    int age = 0;                      // frames since the track started
    float ageS = 0.f;                 // the same in seconds
    int missed = 0;                   // frames since it last matched a detection
    float travel = 0.f;               // most it moved within 10 s, in box heights
    float speedX = 0.f;               // sideways, box heights per second, camera motion removed
    float stripes = 0.f;              // average over the track
    bool refShirt = false;            // decided from stripes
    Role role = Role::Player;         // set by the track filters
};

struct Target {
    bool hasPlayers = false;
    float xPx = 0.f;                  // where to aim, steadied
    float averageXPx = 0.f;           // plain average of player box centers
    float offsetDeg = 0.f;            // right is positive
    TimeUs captureUs = 0;             // capture time of the frame it came from
};
```

### Capture

```cpp
// src/capture/capture.hpp
class Capture {
public:
    bool open(const std::string& source, int width = 640, int height = 480, int fps = 30);
    bool read(Frame& out);            // blocks until the next frame, stamps captureUs
    double fps() const;
};
```

`captureUs` is taken right after `read()` returns. The real exposure happened a few milliseconds earlier. That error is the same every frame, so we can measure it once and subtract it later.

### Detector

```cpp
// src/detect/detector.hpp
class Detector {
public:
    virtual ~Detector() = default;
    virtual std::vector<Detection> detect(const cv::Mat& image) = 0;  // people only
};

std::unique_ptr<Detector> makeDetector(const std::string& backend,  // "dnn" or "ort"
                                       const std::string& modelPath);
```

- `DnnDetector` (`dnn_detector.cpp`) uses `cv::dnn::readNetFromONNX`. It letterboxes the frame to 640, runs the net, keeps class 0 (person), and maps boxes back to frame pixels. YOLO26n is NMS-free, so there is no NMS step.
- `OrtDetector` (`ort_detector.cpp`) is the same thing with ONNX Runtime and the CoreML provider. It is only built if CMake finds ONNX Runtime.
- The rest of the app only sees `Detector`, so switching is one command line flag.

### Filters

```cpp
// src/filter/filters.hpp
struct FilterConfig {
    float minScore = 0.1f;            // floor, so the tracker still sees weak boxes
    float minHeightFrac = 0.13f;      // box height / frame height
    float floorLineFrac = 0.f;        // far edge of the court, 0 = off. Only with --floor-line
    float maxHeightFrac = 0.9f;
    float judgeAgeS = 10.f;           // seconds before calling someone still
    float minTravel = 0.3f;           // box heights
    float feetCutFrac = 0.985f;       // a box reaching below this has no feet in the picture
};

std::vector<Detection> filterDetections(const std::vector<Detection>& in,
                                        const FilterConfig& cfg, cv::Size frame);
void assignRoles(std::vector<Track>& tracks, const FilterConfig& cfg, cv::Size frame);
```

There are two passes. Box filters run before the tracker: box size, feet below the floor line, plus a low score floor of 0.1. The floor line is off by default (`--floor-line`), because the edge of the floor changes height and slope in the picture as the camera pans. A real court boundary can come back once each frame has a camera angle. The 0.5 confidence rule lives in the tracker: a new track only starts from a box scoring 0.5 or higher. Track filters run after it and give each person a role:

- **Ref**: the shirt has vertical stripes (`describeShirts` in the tracker). Refs do not count for the aim. This only works for the usual black and white shirt. Blur hides the stripes for a moment, so once someone is a ref they stay one until the stripes are nearly gone.
- **Close**: their feet are below the picture, so they are right at the camera: a coach, a parent or a sub. They count as little as someone who stands still, but a player who runs past still gets the weight of their speed.
- **Still**: has never moved a third of their own height in 10 s of tracking. They count a tenth of a player. That way one runner beats any number of bystanders, and when everybody stands, like at a free throw, the aim is still the middle.
- **Player**: everyone else.

Nobody is dropped for being far from the group. That rule existed, but on footage it mostly hit real players, and far from the group is where a fast break is. All numbers are starting values to tune on footage. A court-corner mask can be added here later.

How well this works, measured on Dec 26, 2026 with `tools/filter_score.cpp` on 12 hand-labeled 30 second stretches from four games. "Aim off" compares the aim with where it would be if only the players counted:

| | Before | Now |
| --- | --- | --- |
| Stretches kept for judging (5): aim off on average | 1.9 deg | 1.1 deg |
| Stretches kept for judging: frames over 5 deg off | 14% | 5% |
| All refs in them that still count | 13% | 7% |
| Background people in them that count as much as a player | 100% | 13% |
| Players in them that count only a little | 2% | 4% |

Finding the court automatically was tried on the same stretches and left out. Ignoring every background person perfectly would cut the 5% to about 2%, so there is something to gain, but neither simple way got there. Finding the floor by its color lost up to 43% of the players in a stretch, and bystanders mostly stand on the same floor. Finding straight lines gives 50 to 130 per frame, mixed with other sports' lines, floorboards and walls, with only part of the court in view.

What still gets through: people who stand at the far wall with their feet in the picture, someone walking along the far sideline (there was none in the labeled stretches), and refs in dark, blurry pictures.

### Tracker

```cpp
// src/track/tracker.hpp
struct TrackerConfig {
    float highScore = 0.5f;           // first pass, and the score a new track needs
    float lowScore  = 0.1f;           // second pass picks up weak boxes
    float matchIou  = 0.3f;
    float maxColorDiff = 45.f;        // jersey colors further apart never match
    int   maxMissed = 30;             // frames before a lost track is deleted
    float refStripes = 3.f;           // more striped than this is a ref...
    float notRefStripes = 1.f;        // ...until it drops below this
    int   confirmFrames = 3;          // matches in a row before a track gets an ID
};

class Tracker {
public:
    explicit Tracker(TrackerConfig cfg = {});
    const std::vector<Track>& update(const std::vector<Detection>& dets, const cv::Matx33d& motion,
                                     float dt);
};
```

This follows ByteTrack. Each track has a small constant-velocity Kalman filter on its box (`box_kalman.hpp`). Every frame:

1. Undo the camera motion, then predict each track forward.
2. Match high-score boxes to tracks by IoU, minus a bit for a different jersey color.
3. Match the leftover low-score boxes to the leftover tracks. This keeps a player's ID when they are blurred or half hidden.
4. Start new tracks from unmatched high-score boxes.
5. Delete tracks that have missed too many frames.

Matching starts as greedy IoU, best pair first. A Hungarian matcher can replace it if IDs swap too often.

With `--reid` a second network (`detect/reid.hpp`, YOLO26n re-ID) turns every confident box into a "print", 512 numbers that are close together for the same person. It runs on every third frame. The tracker uses prints in two ways. A box that looks different counts against a match. And lost players are remembered for 60 s with their print and last place, so a new track gets the old ID back if one missing player clearly fits. If two fit about equally well, it gets a new ID. Without prints the tracker works exactly as before.

How well IDs hold up, measured on Dec 26, 2026 with `tools/id_score.cpp` on six hand-labeled 30 second stretches from three games, averages over 20 slightly varied replays:

| | Right ID, tuning stretches | Right ID, checking stretches | Jumps to another player, all six |
| --- | --- | --- | --- |
| Without `--reid` | 47% | 60% | 28.6 |
| With `--reid` | 59% | 62% | 29.1 |

The checking stretches were looked at more than once while choosing the settings, so they are not a clean test anymore. New footage would be. It costs speed: about 17 FPS instead of 27 headless, and 75 ms from camera to angle instead of 52. That is why it is off by default, and the mount does not need it.

Tried and left out: comparing shorts, shoes and sleeve colors, a second try with bigger boxes, a memory based on colors, the detector's own inner features, smaller pictures for the re-ID network, and splitting a track that starts to look like someone else.

The user can also say who is who. `Roster` (`roster.hpp`) keeps which ID is which player, 1 to 10, set by a click and a number key in the debug window. A number is on one ID at a time.

The camera motion comes from `camera_motion.hpp`. It follows background points between frames and fits one homography, leaving out the people. `travel` is measured after removing it, so someone sitting still does not seem to move when the camera pans. Later the pose history from the Pico can replace it.

### Aim

```cpp
// src/aim/aim.hpp
struct AimConfig {
    float hfovDeg = 78.f;             // replace with the measured FOV
    float leadS = 0.5f;               // aim where people will be this much later
    float speedWeight = 1.f;          // extra weight for fast people
    float maxSpeed = 4.f;             // box heights per second. Faster is a tracking glitch
    float idleWeight = 0.1f;          // for people who are still, next to 1 for a player
};

Target computeTarget(const std::vector<Track>& tracks, cv::Size frame,
                     TimeUs captureUs, const AimConfig& cfg);
```

Target x is a weighted average of where each person will be in half a second. The weight is `1 + speed²`, with speed in box heights per second: about 1 when walking, 3 or more in a sprint. So when a group stands still and one player breaks away, that player pulls the aim over. The plain middle of the group would stay with the group.

Checked on Dec 26, 2026 on 42 stretches of 40 s from three games in different gyms. "Runners kept" is how often someone moving faster than 2 heights per second is still inside the shot half a second later, if the camera points at the aim. "Miss" is the distance to where the person filming pointed one second later, during big pans, as a share of the picture width.

| Game | Runners kept, plain average | Runners kept, now | Miss, plain average | Miss, now |
| --- | --- | --- | --- | --- |
| 1 | 81% | 98% | 0.40 | 0.24 |
| 2 | 80% | 97% | 0.43 | 0.30 |
| 3 | 86% | 96% | 0.32 | 0.17 |

The price is an aim that moves about 35 to 50% more from frame to frame, which the motion profile on the Pico has to smooth. The offset is `(xPx - width / 2) / width * hfovDeg`. `Aimer` then steadies it: when someone joins or leaves the average or changes role, the jump is eased out over about a second. When the same people stay in, their movement passes straight through, so the aim does not lag. The camera motion is removed first. A more exact version with `atan` and the focal length can replace it later. If no players are left, `hasPlayers` is false and the link sends `none`.

### Link

```cpp
// src/link/serial_port.hpp
class SerialPort {                    // POSIX termios, works on macOS and Linux
public:
    bool open(const std::string& path);   // e.g. /dev/cu.usbmodem1101
    void close();
    bool isOpen() const;
    bool writeLine(const std::string& line);
    bool readLine(std::string& out, int timeoutMs);
};

// src/link/pose_history.hpp
class PoseHistory {                   // only used in absolute mode
public:
    void add(TimeUs hostUs, float yawDeg);
    std::optional<float> yawAt(TimeUs hostUs) const;  // interpolates
};
```

Message parsing and formatting live in `shared/protocol.hpp`, which the firmware uses too. See the message spec below.

### Threads and data flow

```
capture thread          main thread                              serial thread
--------------          -----------                              -------------
Capture::read  ──>  [latest frame]  ──>  detect -> filter        [latest target] ──> writeLine
                    (old frame is       -> track -> set roles         ^               readLine ──> status, fault,
                     overwritten)       -> computeTarget  ───────────┘                            pose -> PoseHistory
                                        -> debug view
```

- **Capture thread.** Reads frames as fast as the camera gives them. It writes each one into a one-slot mailbox (`LatestValue<Frame>` in `src/core/latest_value.hpp`). If the main thread is slow, the old frame is overwritten. We always work on the newest frame and never build up a queue of stale ones.
- **Main thread.** Takes the newest frame, runs detect, filter, track and aim, and puts the `Target` in a second mailbox. It also draws the debug window, because macOS only allows OpenCV windows on the main thread.
- **Serial thread.** Sends one message per new target. Reads lines from the Pico and updates the link state and pose history. If the port drops, it retries every second.

```cpp
// src/core/latest_value.hpp
template <typename T>
class LatestValue {
public:
    void put(T value);                // overwrite, wake one waiter
    bool waitNew(T& out, int timeoutMs);  // newest value not yet taken
};
```

Each stage logs its time per frame (`src/core/stage_timer.hpp`), so we can see where the latency goes. Measured on an M2 Pro with 720p video and a pretend Pico on Dec 25, 2026:

| Stage | With window | `--headless` |
| --- | --- | --- |
| Wait for a turn | 15 ms | 0 ms |
| Detect | 30 ms | 29 ms |
| Track, with camera motion | 3 ms | 3 ms |
| Filter and aim | under 0.1 ms | under 0.1 ms |
| Debug view | 16 ms | none |
| Camera to USB, typical | 49 ms | 33 ms |
| FPS | 20 | 30 |

These are typical (median) times. They do not include the camera's own delay, which needs the real webcam (CV-8).

`host/tests/test_threads.cpp` plays the Pico with a pseudo terminal and checks sending, status and fault lines, unplugging and quick shutdown.

### Start and stop bar

The app opens stopped. The mount holds still until the user presses start, and the detector already runs, so the boxes can be checked first.

- While stopped, the user can turn the camera 5 degrees per press, and set the left and right end where it points now. The ends have to be at least 10 degrees apart.
- Both ends set: the Pico keeps following and searching between them. They are where the camera points, so the picture still shows about 39 degrees more on each side.
- Turning by hand can go past the ends, so wider ones can be set. After start the mount eases back inside.
- The ends are not saved, because the tripod moves between games.
- `--headless` has no buttons, so it follows from the start.

`Controls` holds the buttons' logic without any window code. The serial thread sends `stop` every frame while stopped, and the ends every second, so a restarted Pico gets them back. `host/tests/test_controls.cpp` presses the buttons and checks what a pretend Pico does. That one (`host/tools/sim_pico.cpp`) runs the firmware's real state machine behind a pseudo terminal, and `build/sim_pico` runs it next to the app.

### Absolute mode on the host

Off by default. Turned on with `--mode abs`.

1. The serial thread stores each `pose <yaw> <t_us>` line in `PoseHistory`. It converts Pico time to laptop time with a fixed offset: the smallest value of `(laptop receive time - Pico time)` seen over the last few seconds. The smallest gap is the one with the least USB delay.
2. When a target comes out of the main thread, it looks up the yaw at that frame's `captureUs`.
3. It sends `target <yaw at capture + offsetDeg>`.

Lag now doesn't matter, because the target is tied to where the camera was when the frame was taken.

### Options

The current options stay. New ones:

| Option | Meaning |
| --- | --- |
| `--model` | Path to the ONNX file. Default `models/yolo26n.onnx` |
| `--backend` | `dnn` (default) or `ort` |
| `--mode` | `rel` (default) or `abs` |
| `--fov` | Horizontal field of view in degrees |

## Firmware (`firmware/`)

### Modules

| Module | Folder | Job |
| --- | --- | --- |
| Config | `src/config.hpp` | Pins, timers, limits, gains. All tunables in one place |
| IMU | `src/imu/` | Talks to the LSM6DSOX. Returns gyro z in degrees per second |
| Estimator | `src/est/` | 1D yaw Kalman filter: yaw and gyro bias |
| Servo | `src/servo/` | 50 Hz PWM. Angle to pulse width, clamps at 80 degrees |
| Motion | `src/ctrl/` | Stage 2 motion profile and gyro damping |
| State machine | `src/app/` | Stopped, Waiting, Tracking, Lost, Search, Link lost |
| USB link | `src/link/` | Runs on core 1. Reads lines, parses them, passes them to core 0 |
| Main | `src/main.cpp` | Starts core 1 and runs the control loop on core 0 |

### Config

```cpp
// src/config.hpp
namespace cfg {
constexpr int   kLoopHz        = 200;
constexpr float kLimitDeg      = 80.f;
constexpr int   kServoPin      = 15;      // suggested, Electrical finalizes
constexpr int   kImuSdaPin     = 4;       // suggested
constexpr int   kImuSclPin     = 5;       // suggested
constexpr uint8_t kImuAddr     = 0x6A;
constexpr int   kServoCenterUs = 1500;
constexpr float kUsPerDeg      = 10.f;    // calibrate on the bench
constexpr float kRelGain       = 0.5f;    // share of each relative offset applied
constexpr float kDeadbandDeg   = 1.f;     // ignore offsets smaller than this
constexpr int   kLostToSearchMs = 5000;
constexpr int   kLinkTimeoutMs  = 500;
constexpr float kReturnDps     = 20.f;    // back to center after a link loss
constexpr float kSearchMinDeg  = -60.f;   // ends of the search pan
constexpr float kSearchMaxDeg  = 60.f;
constexpr float kSearchDps     = 20.f;
constexpr float kSearchAccDps2 = 40.f;
constexpr float kCatchUpDps    = 40.f;    // from the search to the players it found
constexpr float kCatchUpAccDps2 = 80.f;
constexpr float kMaxVelDps     = 120.f;   // stage 2 motion profile
constexpr float kMaxAccDps2    = 600.f;
constexpr float kDampGain      = 0.04f;   // stage 2 gyro damping
constexpr int   kPoseHz        = 100;     // absolute mode only
}
```

`kRelGain` and `kDeadbandDeg` are there for relative mode. Each offset is stale by the time it arrives, so applying only half of it stops the camera from overshooting. The deadband stops small jitter near the center.

### IMU

```cpp
// src/imu/imu.hpp
class Imu {
public:
    bool init();                      // I2C at 400 kHz, checks WHO_AM_I, gyro at 416 Hz
    bool readGyroZ(float& dps);       // false if the read fails
    bool calibrateBias(int samples);  // average while still at startup
    float bias() const;
};
```

It starts with raw register reads. ST's `lsm6dsox-pid` driver can go under `third_party/` later. Three failed reads in a row raise `fault imu`.

### Yaw estimator

```cpp
// src/est/yaw_kalman.hpp
class YawKalman {
public:
    void reset(float yawDeg, float biasDps);
    void predict(float gyroZDps, float dt);     // yaw += (gyro - bias) * dt
    void correct(float servoModelDeg);          // pull toward the servo's expected angle
    float yaw() const;
    float bias() const;
    float rate() const;                          // gyro minus bias
};
```

The state is two numbers: yaw and gyro bias. The gyro drives the prediction. The MG995 has no position feedback, so the correction uses a model of the servo instead: the commanded angle passed through a simple lag that matches how fast the servo really moves. The servo model stops the yaw from drifting. The gyro shows what the servo actually does: its lag, overshoot and any bumps. When the mount sits still, the filter slowly learns the bias.

The noise values live in `config.hpp` as per-second variances, so they hold if the loop rate changes. They are set so the gyro wins over a fraction of a second and the servo model wins over a few seconds. `host/tests/test_yaw_kalman.cpp` runs the filter on a simulated mount (slow servo with a top speed, biased noisy gyro) and checks that it learns the bias, does not drift at rest, and tracks a pan within 3 degrees where the servo model alone is off by 14.

### Servo

```cpp
// src/servo/servo.hpp
class Servo {
public:
    void init(int pin);               // 50 Hz PWM
    void setAngle(float deg);         // clamps to +-kLimitDeg
    float commanded() const;
};
```

### Motion (stage 2)

```cpp
// src/ctrl/motion_profile.hpp
class MotionProfile {
public:
    void setCaps(float maxVelDps, float maxAccDps2);
    void setTarget(float deg);
    float step(float dt);             // next setpoint, capped by max speed and acceleration
    float velocity() const;           // planned speed right now
};
```

Stage 1 skips this and sends the target straight to the servo. In stage 2 the servo gets:

`command = profile setpoint - kDampGain * (measured rate - planned rate)`

If the camera turns faster than planned, the command backs off. That damps shake and overshoot. If the gyro fails, damping turns off and the profile keeps running. There is no PID, because the MG995 already runs its own position loop inside.

`host/tests/test_motion_profile.cpp` checks the speed and acceleration caps, stopping on target and moving goals. It also runs a 40 degree move on four simulated servos and checks that the profile and damping each cut the overshoot. The simulated servo numbers are guesses until the real mount is measured.

### State machine

```cpp
// src/app/state_machine.hpp
enum class State { Waiting, Tracking, Lost, Search, LinkLost, Stopped };

class StateMachine {
public:
    void onAngle(float offsetDeg, float currentDeg, uint32_t nowMs);  // relative mode
    void onTarget(float yawDeg, uint32_t nowMs);                      // absolute mode
    void onNone(uint32_t nowMs);
    void tick(float currentDeg, float dt, uint32_t nowMs);  // timers, search pan, drift to center
    void onStop(uint32_t nowMs);
    void onTurn(float deg, uint32_t nowMs);                 // only while stopped
    void setLimits(float aDeg, float bDeg);                 // the ends the user set
    void clearLimits();
    void setSearchRange(float aDeg, float bDeg);            // ends of the search pan
    State state() const;
    float goalDeg() const;            // where the camera should head now
    bool changed();                   // true once after each state change
};
```

| From | Event | To |
| --- | --- | --- |
| Waiting | `angle` or `target` | Tracking |
| Waiting | 5 s of `none` | Search |
| Tracking | `none` | Lost |
| Lost | `angle` or `target` | Tracking |
| Lost | 5 s pass | Search |
| Search | `angle` or `target` | Tracking |
| Any | `stop` | Stopped |
| Stopped | `angle` or `target` | Tracking |
| Stopped | `none` | Lost |
| Any | no message for 0.5 s | Link lost |
| Link lost | any message but `stop` | Waiting |

Waiting holds center. After a link loss it eases back to center at `kReturnDps` instead of jumping. If the laptop is connected and still sees nobody after 5 s, at startup or after a link loss, the search starts from there. Lost holds the last angle. Link lost holds still where the camera is. Stopped holds still and only moves on `turn`. Every goal is clamped to 80 degrees each side, and a bad number is ignored. Every change sends a `status` line.

Search pans back and forth until someone is found, and never gives up. It heads first for the side the players were last on. The ends are 60 degrees each side by default: with the 78 degree camera that shows everything in front of the tripod. `setLimits` changes them to the ends the user set, and keeps tracking between those ends too. The pan eases in and out of every turn by itself, using its own `MotionProfile` with low caps, so it is smooth with stage 2 off.

When someone is found, the goal eases over to them at up to 40 degrees per second instead of jumping. Once it is there, tracking is direct again. If they vanish on the way, it finishes the move and holds, as in Lost.

The speeds come from a blur test on Dec 26, 2026: 60 frames from each of three games, smeared sideways as if the camera turned during a full 1/30 s exposure, which is the worst case. Share of people the detector still found:

| Pan speed | Game 1 | Game 2 | Game 3 |
| --- | --- | --- | --- |
| 20 degrees per second | 92% | 91% | 80% |
| 40 | 49% | 56% | 29% |
| 60 | 7% | 17% | 6% |

The state machine uses no Pico SDK headers. `host/tests/test_state_machine.cpp` builds it on the laptop and checks every row of the table. It also runs the search on a simulated servo and camera, with stage 2 off and on.

### Cores and data flow

```
core 1 (USB)                              core 0 (control, 200 Hz)
------------                              ------------------------
tud_task, read lines                       read gyro -> YawKalman.predict/correct
parse with shared/protocol.hpp             drain command queue -> StateMachine
  ── command queue (queue_t) ──>           tick timers
                                           goal -> (MotionProfile) -> Servo
write lines  <── outgoing queue ──         status on change, pose at 100 Hz (abs mode)
```

The two cores only share two `queue_t` queues from the Pico SDK. Those are safe across cores, so there are no shared variables or locks to get wrong. Core 0 uses `sleep_until` on a fixed schedule, so the loop runs every 5 ms even when some steps take longer.

The control loop never waits on USB. If the laptop is unplugged, core 1 keeps running TinyUSB and core 0 keeps holding the servo.

## Messages

USB serial. ASCII text, one message per line, ending in `\n`. A line is at most 32 characters. Numbers are plain decimals like `-12.5`.

| Message | Direction | Mode | Meaning |
| --- | --- | --- | --- |
| `angle <deg>` | Laptop to Pico | Relative | Offset of the players from the image center. Right is positive. The Pico's new goal is its current angle plus `kRelGain` times the offset |
| `target <deg>` | Laptop to Pico | Absolute | Yaw the camera should point at, 0 is center |
| `none` | Laptop to Pico | Both | No players seen |
| `stop` | Laptop to Pico | Both | Hold still. Sent every frame while stopped, in place of the three above |
| `turn <deg>` | Laptop to Pico | Both | Turn by this much. Ignored unless stopped |
| `limits <deg> <deg>` | Laptop to Pico | Both | The two ends to stay between, sent every second. `limits off` clears them |
| `at <deg>` | Pico to laptop | Both | Where the mount is told to point, 10 times a second |
| `status <state>` | Pico to laptop | Both | `stopped`, `waiting`, `tracking`, `lost`, `search` or `linklost` |
| `fault imu` | Pico to laptop | Both | The IMU stopped responding |
| `pose <yaw> <t_us>` | Pico to laptop | Absolute | Estimated yaw in degrees and Pico time in microseconds, sent at 100 Hz |

Rules:

- The laptop sends one message per processed frame, so about 15 to 30 a second.
- The Pico ignores malformed lines.
- No message for 0.5 s means Link lost.
- The Pico accepts `angle` and `target` at any time. The laptop's `--mode` decides which one it sends. The Pico only sends `pose` once its estimator runs, and the laptop ignores `pose` in relative mode.

Both sides use the same parser in `shared/protocol.hpp`. It has no OpenCV or Pico SDK code in it, so we can test it on the laptop.

```cpp
// shared/protocol.hpp
namespace proto {
enum class Type { Angle, Target, None, Stop, Turn, Limits, LimitsOff, Status, Fault, At, Pose, Invalid };

struct Message {
    Type type = Type::Invalid;
    float value = 0.f;                // angle, target or yaw
    uint32_t tUs = 0;                 // pose only
    char text[12] = {};               // status or fault name
};

Message parse(const char* line);      // never throws, Invalid on bad input
int format(const Message& m, char* out, int size);  // returns length, adds '\n'
}
```

Binary packets can replace text later. Only `shared/protocol.hpp` would change.

## File layout

```
fastbreak/
├── docs/
│   └── architecture.md
├── shared/
│   └── protocol.hpp
├── host/
│   ├── CMakeLists.txt
│   ├── models/                  # yolo26n.onnx goes here, ignored by git
│   ├── data/                    # test videos, ignored by git
│   ├── tests/
│   │   └── test_protocol.cpp
│   └── src/
│       ├── main.cpp
│       ├── config.hpp
│       ├── core/        types.hpp, clock.cpp, latest_value.hpp, stage_timer.hpp
│       ├── capture/     capture.hpp, capture.cpp
│       ├── detect/      detector.hpp, detector.cpp, dnn_detector.hpp/.cpp, ort_detector.hpp/.cpp
│       ├── filter/      filters.hpp, filters.cpp
│       ├── track/       tracker.hpp, tracker.cpp, box_kalman.hpp, box_kalman.cpp
│       ├── aim/         aim.hpp, aim.cpp
│       ├── link/        serial_port.hpp/.cpp, pose_history.hpp/.cpp, link_thread.hpp/.cpp
│       ├── ui/          controls.hpp, controls.cpp
│       └── debug/       view.hpp, view.cpp
└── firmware/
    ├── CMakeLists.txt
    ├── pico_sdk_import.cmake
    ├── README.md
    ├── third_party/             # ST lsm6dsox-pid driver
    └── src/
        ├── main.cpp
        ├── config.hpp
        ├── imu/         imu.hpp, imu.cpp
        ├── est/         yaw_kalman.hpp, yaw_kalman.cpp
        ├── servo/       servo.hpp, servo.cpp
        ├── ctrl/        motion_profile.hpp, motion_profile.cpp
        ├── app/         state_machine.hpp, state_machine.cpp
        └── link/        usb_link.hpp, usb_link.cpp
```

## Build order

Host:

1. Detector on footage, with the debug view.
2. Box filters.
3. Tracker.
4. Track filters.
5. Aim, drawn in the debug view.
6. Threads.
7. Serial link in relative mode.

Firmware:

1. Servo moves on typed `angle` messages (stage 1).
2. Servo calibration and the 80 degree limit.
3. IMU and bias.
4. State machine and `status` lines.
5. Yaw estimator.
6. Motion profile and gyro damping (stage 2).

After both work together: absolute mode, then gyro motion correction in the tracker, then binary packets if text is too slow.
