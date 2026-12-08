# SpiderRobot — IoT search-and-rescue spider robot (ESP32)

Four-legged robot controlled from a web page in any phone/laptop browser, with live first-person video.
Built as a prototype for searching for people in places a human hand cannot reach
(collapsed buildings after earthquakes, blocked mine workings).
Course project, *Internet of Things*.

![web interface](docs/web_interface.jpg)

## Features
- ESP32 creates the Wi-Fi network `SpiderRobot` and serves the control page at http://192.168.4.1
- Commands: forward, backward, left, right, CENTER, DANCE, STOP, PWM OFF
- 8 × SG92R servos via PCA9685 (I2C 0x40, GPIO 21/22); faulty channel can be disabled (7 active joints)
- Live video from ESP32-CAM (OV2640); the camera IP is found automatically
- Per-joint travel limits (`bounded()`), step-by-step joint enabling, auto PWM-off after 60 s idle

## Architecture
![architecture](docs/architecture.png)

## Repository layout
```
firmware/robot/      main firmware Sesame_Spider_V6.ino (ESP32 DEVKIT V1)
firmware/camera/     ESP32-CAM (CameraWebServer)
firmware/i2c_scanner.ino
tools/latency_test.py   p50/p95 response-time measurement
docs/                diagrams, screenshots, report
```

## Quick start
1. Wire PCA9685 to 3V3, GND, SDA=GPIO21, SCL=GPIO22; servos on channels 0–5, 7, 8; servo V+ from a ~4.9 V step-down (do not join V+ and VCC).
2. Arduino IDE + ESP32 board package; install *Adafruit PWM Servo Driver Library*.
3. Flash `i2c_scanner.ino`, check that `0x40` is found.
4. Copy `firmware/robot/secrets.h.example` to `secrets.h`, set your password, flash `Sesame_Spider_V6.ino` (board: DOIT ESP32 DEVKIT V1; hold BOOT if it hangs on "Connecting...").
5. Flash the camera (board: AI Thinker ESP32-CAM) with the same Wi-Fi network.
6. Power on, join `SpiderRobot`, open http://192.168.4.1. First movement test: robot on a stand.

## Demo
Demo video: https://drive.google.com/file/d/1FhBtCbg9MX3R0freFAlrajNrAiXg8vdP/view?usp=drive_link

## Credits & license
Based on [Sesame Robot](https://github.com/dorianborian/sesame-robot) by Dorian Todd (Apache-2.0).
Our changes are listed in [NOTICE](NOTICE). Team: Rakhmatulla Alikhan, Eginbai Erkanat, Kirill Pitkovskiy, Sabina Sultanbek, Aset Nursultan.

Licensed under the Apache License 2.0 — see `LICENSE`.
