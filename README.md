# Fastbreak

Fastbreak is a courtside camera mount that tracks basketball players automatically. A camera on a pan mount streams video to a laptop. The laptop runs a YOLO model in C++ to find the players and works out where the middle of the action is. It sends a target angle over USB to a Raspberry Pi Pico 2, which drives a servo to pan the camera. An IMU on the mount measures the actual rotation so the system knows where the camera is pointing. Everything sits in a compact 3D-printed box on a tripod, powered by a power bank inside.

## Subsystems

- **Computer vision** (`host/`): C++ app on the laptop. Captures frames, detects and tracks players, computes the target angle and sends it to the Pico.
- **Firmware** (`firmware/`): Bare-metal C++ on the Pico 2 with the Pico SDK. Reads the IMU, estimates camera yaw, and moves the servo smoothly within safe limits.
- **Electrical** (`docs/`): Wiring for the Pico, IMU, servo and power bank.
- **Mechanical** (`cad/`): 3D-printed enclosure, turntable lid and camera bracket.

## Author

Andrew Nguyen
