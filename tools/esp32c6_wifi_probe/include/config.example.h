#pragma once

// Copy this file to include/config.h for local builds.
// In GitHub Actions cloud builds, include/config.h is generated automatically
// from repository Secrets: WIFI_SSID and WIFI_PASSWORD.

#define WIFI_SSID     "YOUR_WIFI_SSID"
#define WIFI_PASSWORD "YOUR_WIFI_PASSWORD"

// mDNS hostname -> http://wifi-probe.local
#define MDNS_HOSTNAME "wifi-probe"

// Sampling interval for RSSI / ping history (milliseconds)
#define SAMPLE_INTERVAL_MS 2000

// Number of samples kept in RAM ring buffer (300 * 2s = 10 minutes)
#define HISTORY_CAPACITY 300
