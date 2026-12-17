#pragma once
/**
 * SENTINEL Rover private Wi-Fi configuration template.
 * Duplicate this file as secrets.h in the same folder and configure locally.
 * The real secrets.h must never be committed to Git.
 */
#define SENTINEL_AP_SSID "Hybrid_Robot"
#define SENTINEL_AP_PASSWORD "YOUR_PRIVATE_ROVER_AP_PASSWORD"

// true: operate as access point + client of a 2.4 GHz phone hotspot.
// false: access point only (hotspot will not list the rover as a client).
#define SENTINEL_HOTSPOT_ENABLED true
#define SENTINEL_HOTSPOT_SSID "YOUR_2_4_GHZ_HOTSPOT_NAME"
#define SENTINEL_HOTSPOT_PASSWORD "YOUR_PRIVATE_HOTSPOT_PASSWORD"
