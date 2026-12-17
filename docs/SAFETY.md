# Operating and test safety

- This is a prototype, not a safety-rated autonomous robot.
- The physical cutoff should be easy to reach; software STOP does not replace it.
- With four 12V geared motors sharing two BTS7960 modules, combined motor startup/stall current is unknown. The 10A fuse is **not** a programmable current limit. Do not increase its rating based on trial-and-error.
- Wheels-up pulses verify directions only, not safe ground-load current or stopping distance.
- A 30cm ultrasonic setpoint is not a guaranteed clearance at speed; sonar may fail to report echoes and side scanning introduces latency.
- AUTO reverse is intentionally disabled; no rear obstacle sensor exists.
- Keep batteries disconnected while editing firmware, checking connections, or configuring Wi-Fi.
- The ESP32-CAM onboard LED is intended for limited-duration use, not as a continuous high-power headlight.
- HTTP web controls are local-network only; do not expose the robot control API to the public Internet.
