# Latest firmware repository update — 2026-12-14

This repository update combines two previously developed firmware revisions while **not changing the already running robot**.

## Rover controller

- AP+STA mode for connecting to a 2.4 GHz phone hotspot while keeping `Hybrid_Robot` access point enabled.
- Camera video stream health checks and recovery attempts in the web dashboard.
- Manual drive, 30 cm front/side obstacle-avoidance decision threshold, and explicit AUTO ARM/DISARM retained.
- Photo capture and browser recording support retained in both MANUAL and AUTO modes.
- Existing onboard camera flash LED control and 60-second camera-side auto-off retained.
- Existing emergency STOP and inactivity watchdog retained.
- Source credentials moved out of `.ino` into a locally created `secrets.h`.

## Camera

- Wi-Fi automatic reconnect and nonblocking initial connection.
- HTTP server startup retries and stream loop conditioned on connection state.
- MJPEG, JPEG photo, and flash LED API retained.
- Source credentials moved to camera-specific `secrets.h`.

## Important constraints

- `secrets.h` is **not included in GitHub**. The local user must create it from `secrets.example.h` before compiling.
- This is a source-level update, **not an over-the-air update** to the deployed boards.
- Full ESP32 compilation, electrical safety and long-duration camera stability require hardware verification.
- No rear obstacle sensor is present; automatic reverse stays disabled.
- The 30 cm threshold is not a validated stopping distance, and PWM does not limit motor current.
