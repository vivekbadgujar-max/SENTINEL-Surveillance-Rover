# SENTINEL Rover

ESP32-based Wi-Fi surveillance rover with manual differential-drive control, servo-scanned ultrasonic obstacle avoidance, ESP32-CAM live streaming, photo capture, browser-side video recording, and an onboard flash LED.

> **Project status:** Prototype firmware. Software syntax/static checks have been used, but the full repository build and loaded-motor electrical safety have **not** been verified. Do not treat this project as a fail-safe or security-certified system.

## Features

| Subsystem | Capability |
|---|---|
| Remote control | Responsive web dashboard at `http://192.168.4.1`; manual press-and-hold driving |
| Wi-Fi operation | Local `Hybrid_Robot` AP plus optional 2.4 GHz phone-hotspot connection (AP+STA); private credential files |
| Camera reliability | ESP32-CAM Wi-Fi reconnect and dashboard video stream recovery attempts |
| Autonomous mode | Front/left/right HC-SR04 scanning; 30 cm obstacle threshold; explicit ARM/DISARM |
| Camera | ESP32-CAM live MJPEG stream (`192.168.4.200:81/stream`) and JPEG capture |
| Media | Photo gallery on rover flash and browser-side video recording, where supported |
| Night visibility | ESP32-CAM onboard white LED (GPIO4), timed auto-off |
| Safety logic | STOP, emergency lock, watchdog, invalid sonar reading -> STOP, no blind reverse |

## Architecture

```text
Phone / Laptop (web browser)
        |
  Hybrid_Robot Wi-Fi AP (ESP32 DevKit V1, 192.168.4.1)
        |-- Web dashboard, HTTP API, photo gallery
        |-- Dual BTS7960 --> 4 Johnson geared motors (2 per side)
        |-- HC-SR04 + SG90 --> front/left/right obstacle detection
        `-- ESP32-CAM (192.168.4.200)
             |-- MJPEG stream and JPEG capture
             `-- GPIO4 onboard white flash LED
```

## Getting started

1. Read [Wiring](docs/WIRING.md) and [Safety](docs/SAFETY.md).
2. Read [Wi-Fi configuration](docs/WIFI_CONFIGURATION.md) **before compiling**. Both sketches require a local `secrets.h` file, deliberately excluded from version control.
3. Open `firmware/SENTINEL_Rover/SENTINEL_Rover.ino` in Arduino IDE and select **ESP32 Dev Module** (Arduino-ESP32 3.x).
4. Optionally upload `firmware/SENTINEL_Camera/SENTINEL_Camera.ino` with **AI Thinker ESP32-CAM**; preserve the working camera sketch if reflashing is unnecessary.
5. With motor battery physically disconnected, verify the dashboard, sensor readings, photo capture, camera light, and stop/arm indicators.

## Latest firmware revision

The repository includes the latest rover **hotspot restore** revision and the ESP32-CAM **Wi-Fi auto-reconnect** revision, both with credentials removed from tracked code. See [Update notes](docs/UPDATE_NOTES.md) for the changes and testing limitations. Existing boards do not need reflashing just to update the GitHub repository.

## How AUTO responds

- Front distance **over 30 cm**: may command forward when explicitly ARMED.
- Front distance **at or under 30 cm**: stop and scan left/right, then choose a clear direction.
- Both side readings blocked or an invalid ultrasonic echo: stop/retry.
- **Reverse is disabled in AUTO** because the rover does not have rear obstacle sensing.
- Taking an AUTO photo invokes a stop-and-recheck flow. Check both modes with motors unpowered first.

### Important limitations

The 30 cm threshold is **not** a guaranteed stopping distance; readings have latency and moving hardware needs room to decelerate. Four motor startup/stall current and thermal capacity remain unverified. PWM is not a current limiter. Do not test under ground load until power-system ratings have been checked.

## Repository layout

```text
sentinel-surveillance-rover/
├── firmware/
│   ├── SENTINEL_Rover/
│   │   ├── SENTINEL_Rover.ino
│   │   └── secrets.example.h
│   └── SENTINEL_Camera/
│       ├── SENTINEL_Camera.ino
│       └── secrets.example.h
├── docs/
│   ├── WIRING.md
│   ├── WIFI_CONFIGURATION.md
│   ├── UPDATE_NOTES.md
│   └── SAFETY.md
├── .gitignore
└── README.md
```


## Project Gallery

Explore the SENTINEL Rover's hardware design and
web-based control dashboard.

### Hardware Overview

| Front View | Left Side View | Right Side View |
|:---:|:---:|:---:|
| ![Front View](assets/images/front.jpeg) | ![Left Side](assets/images/left%20side.jpeg) | ![Right Side](assets/images/right%20side.jpeg) |

### Top View

![SENTINEL Rover Top View](assets/images/top.jpeg)

### Web Control Dashboard

| Manual Control Mode | Autonomous Mode |
|:---:|:---:|
| ![Manual Dashboard](assets/images/manual%20DB.jpeg) | ![Auto Dashboard](assets/images/auto%20DB.jpeg) |

*Actual prototype hardware and dashboard screenshots from the SENTINEL Rover project.*
  


## License

This project is licensed under the **MIT License**.

Copyright (c) 2026 Raunak Jaiswal

You are permitted to use, modify, and distribute the original source code under the terms of the MIT License, provided that the required copyright and license notices are retained.

For complete licensing terms, see the [LICENSE](LICENSE) file.

Third-party libraries and components are subject to their respective licenses.


