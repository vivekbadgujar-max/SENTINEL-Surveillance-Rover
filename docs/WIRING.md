# Wiring reference

| Device | Signal / connection |
|---|---|
| Left BTS7960 | RPWM GPIO18, LPWM GPIO19; R_EN/L_EN as wired in tested setup |
| Right BTS7960 | RPWM GPIO21, LPWM GPIO22; R_EN/L_EN as wired in tested setup |
| HC-SR04 | TRIG GPIO25; ECHO GPIO26 **through 5V-to-3.3V resistor divider** |
| SG90 servo | PWM GPIO27; adequate regulated 5V; common GND |
| ESP32-CAM | Separate regulated 5V, GND; connects wirelessly to rover AP |
| Onboard camera flash | GPIO4 (internal PCB connection; do not add a wire) |
| Motors | Two geared motors in parallel per BTS7960; high-current supply via appropriately rated protection/cutoff |

**Echo divider:** 1 kΩ between HC-SR04 ECHO and GPIO26; 2 kΩ between GPIO26 and GND, as used in the working build. Do not connect 5V ECHO directly to ESP32 GPIO.

Do not parallel USB 5V and external 5V onto the ESP32 without suitable power isolation. The motor battery positive line uses an existing 10 A fuse and physical cutoff; these **do not** establish suitable motor current capacity.
