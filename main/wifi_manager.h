#pragma once

// =============================================================================
// WiFi Manager Module
// =============================================================================
// Handles WiFi station connection with automatic reconnect and exponential
// backoff. Non-blocking - never delays the main loop.
//
// Usage:
//   WiFiManager wifi;
//   wifi.begin();           // Call once in setup()
//   wifi.loop();            // Call every iteration of loop()
//   if (wifi.isConnected()) { ... }
// =============================================================================

#include <Arduino.h>

class WiFiManager {
public:
    // Initialize WiFi in station mode and start connecting.
    // Reads SSID/password from config.h. With enabled = false the radio
    // stays off until setEnabled(true) (runtime param wifi.enabled).
    void begin(bool enabled = true);

    // Turn WiFi on/off at runtime (BT gamepads + BLE link keep working).
    void setEnabled(bool enabled);
    bool isEnabled() const;

    // Must be called every loop iteration.
    // Handles reconnection with exponential backoff.
    void loop();

    // Returns true if WiFi is connected and has an IP address.
    bool isConnected() const;

    // Returns the current IP address as a string (or "0.0.0.0" if not connected).
    String getIP() const;

    // Returns the WiFi RSSI (signal strength) in dBm.
    // Returns 0 if not connected.
    int getRSSI() const;

    // Returns the SSID we are configured to connect to.
    const char* getSSID() const;

    // IPv4 address as uint32 in network byte order (0 if not connected).
    uint32_t getIPv4() const;

    // Link-protocol WiFi state: 0 off, 1 connecting, 2 connected, 3 disconnected.
    uint8_t getStateCode() const;

private:
    enum class State {
        IDLE,
        CONNECTING,
        CONNECTED,
        DISCONNECTED
    };

    State _state = State::IDLE;
    unsigned long _lastAttemptMs = 0;
    unsigned long _backoffMs = 0;
    unsigned long _connectStartMs = 0;
    bool _wasConnected = false;
    bool _enabled = false;

    void startStation();
};
