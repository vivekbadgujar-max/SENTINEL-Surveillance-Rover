# Wi-Fi configuration and troubleshooting

## Topology

- **Rover access point:** `Hybrid_Robot` at `192.168.4.1` (serves the dashboard).
- **ESP32-CAM:** joins the rover access point with static IP `192.168.4.200`; MJPEG stream on port `81`.
- **Phone hotspot:** optional Internet-side Wi-Fi connection from the *rover ESP32* in AP+STA mode; it does not replace the rover's own access point.
- **Hostname:** the phone may list `SENTINEL-ROVER`, another device label, or a MAC address.

## Set credentials privately

1. In `firmware/SENTINEL_Rover/`, copy `secrets.example.h` to **`secrets.h`**.
2. Put the existing rover AP password in `SENTINEL_AP_PASSWORD`. For phone-hotspot connectivity use `SENTINEL_HOTSPOT_ENABLED true`, and enter the **2.4 GHz** hotspot SSID and password.
3. In `firmware/SENTINEL_Camera/`, copy `secrets.example.h` to **`secrets.h`** and give it the same rover AP SSID/password.
4. Confirm that `.gitignore` excludes both `secrets.h` files. Never insert actual credentials into the tracked `.ino` or example headers.

> The code in this repository is a **public-safe configuration template**. Your currently flashed rover firmware can continue running unchanged; publishing this repository does not require reflashing.

## Camera stability

The rover in AP+STA mode shares one radio between its hotspot-client link and the local access point. Changes to the phone hotspot's channel can temporarily disconnect ESP32-CAM. The ESP32-CAM firmware retries Wi-Fi, and the dashboard attempts to restore its video stream, but recovery is not guaranteed if the 5 V camera power rail is unstable or the stream is held by other clients.

If the camera disappears:
- Keep the phone hotspot on a stable 2.4 GHz configuration.
- Close any duplicate direct MJPEG stream browser tabs.
- Check stable regulated 5 V at ESP32-CAM, particularly when the flash LED or motors run.
- Use the camera Serial Monitor at 115200 baud to distinguish power reset from Wi-Fi disconnection.

## Browser destinations

| Service | URL |
| --- | --- |
| Rover dashboard | `http://192.168.4.1` |
| Camera home | `http://192.168.4.200` |
| Camera stream | `http://192.168.4.200:81/stream` |

Camera and dashboard remain on the local rover network even if phone-hotspot Internet is unavailable.
