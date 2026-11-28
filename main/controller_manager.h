#pragma once

// =============================================================================
// Controller Manager Module
// =============================================================================
// Wraps Bluepad32 to provide multi-gamepad support with dead zone handling,
// state tracking, and connection management.
//
// Usage:
//   ControllerManager controllers;
//   controllers.begin();         // Call once in setup()
//   controllers.update();        // Call every loop iteration
//   const auto& state = controllers.getState(0);
//   if (state.connected) { ... }
// =============================================================================

#include <Arduino.h>
#include <Bluepad32.h>
#include "config.h"

// Which input drives the robot right now (see ControllerManager::selectActive)
enum class InputSource : uint8_t {
    None = 0,     // nothing connected, or input blocked (e-stop / OTA / lease-loss pulse)
    Gamepad = 1,  // first connected physical gamepad
    Link = 2,     // virtual gamepad of the link control lease
};

// Per-controller state snapshot (safe to read from any context)
struct ControllerState {
    bool connected;     // Is this controller currently connected?

    // Axes (with dead zone applied): -512 to 512
    int16_t lx;         // Left stick X
    int16_t ly;         // Left stick Y
    int16_t rx;         // Right stick X
    int16_t ry;         // Right stick Y

    // Triggers (L2/R2 analog): 0 to 1023
    int16_t l2;         // Left trigger (L2)
    int16_t r2;         // Right trigger (R2)

    // Button bitmask (A, B, X, Y, L1, R1, L2, R2, L3, R3)
    uint16_t buttons;

    // Misc button bitmask (System, Select, Start, Capture)
    uint16_t miscButtons;

    // D-pad bitmask
    uint8_t dpad;

    // Controller info
    char modelName[32];
};

class ControllerManager {
public:
    // Initialize Bluepad32 and register callbacks.
    // Must be called after Bluepad32 BTstack is initialized (in setup()).
    void begin();

    // Poll Bluepad32 for new data and update controller states.
    // Returns true if any controller data was updated.
    bool update();

    // Get the state of a specific controller (0-3).
    const ControllerState& getState(int index) const;

    // Get the number of currently connected controllers.
    int getConnectedCount() const;

    // ---- Active input (physical gamepads + virtual link gamepad) ----------
    // Contents of the link's virtual gamepad (CPU1). Dead zone is applied.
    void setLinkInput(int16_t lx, int16_t ly, int16_t rx, int16_t ry,
                      uint16_t l2, uint16_t r2, uint16_t buttons,
                      uint8_t miscButtons, uint8_t dpad);
    void clearLinkInput();  // neutral sticks, nothing pressed

    // Choose the active input for this loop iteration (CPU1, once per loop
    // after update()): blocked -> disconnected state; linkActive -> virtual
    // link gamepad; else the first connected physical gamepad.
    void selectActive(bool linkActive, bool blocked);

    // Active input snapshot. getActiveState() is for CPU1 (the loop that
    // calls selectActive); copyActiveState() is safe from any core.
    const ControllerState& getActiveState() const;
    void copyActiveState(ControllerState& out) const;
    InputSource getActiveSource() const;

    // Physical gamepads during the last update(): a button / misc / d-pad
    // bit went from released to pressed, and any input is non-neutral.
    bool physicalNewPress() const;
    bool physicalActive() const;

    // Human takeover: hide the buttons the active physical gamepad holds right
    // now from the active input until they are released, so the press that
    // revoked the link lease does not also act (L1, Y, X, d-pad trim, ...).
    void swallowHeldButtons();

    // Static callbacks for Bluepad32 (must be static for C callback interface)
    static void onConnected(ControllerPtr ctl);
    static void onDisconnected(ControllerPtr ctl);

private:
    // Apply dead zone to an axis value
    int16_t applyDeadZone(int16_t value) const;
};

// Global access (needed for Bluepad32 static callbacks)
extern ControllerManager g_controllerManager;
