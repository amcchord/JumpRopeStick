// =============================================================================
// Controller Manager Module - Implementation
// =============================================================================

#include "controller_manager.h"
#include "debug_log.h"
#include "robot_input.h"
#include <Bluepad32.h>

static const char* TAG = "Controller";

// Bluepad32 raw controller pointers (used in callbacks)
static ControllerPtr s_rawControllers[BP32_MAX_GAMEPADS] = {nullptr};

// Processed state for each controller slot
static ControllerState s_states[CONTROLLER_MAX_COUNT];

// Global instance
ControllerManager g_controllerManager;

// Active input (see selectActive). s_activeState is written on CPU1 and
// copied by the drive task on CPU0 under s_activeMux.
static ControllerState s_linkState;
static ControllerState s_activeState;
static volatile InputSource s_activeSource = InputSource::None;
static portMUX_TYPE s_activeMux = portMUX_INITIALIZER_UNLOCKED;

// Physical gamepad press / activity detection (per update())
struct PhysicalPrev {
    uint16_t buttons;
    uint16_t misc;
    uint8_t dpad;
};
static PhysicalPrev s_physPrev[CONTROLLER_MAX_COUNT];
static bool s_physNewPress = false;
static bool s_physActive = false;
static jrs::robot::PressSwallow s_swallow;

// ---------------------------------------------------------------------------
// Static Bluepad32 callbacks
// ---------------------------------------------------------------------------

void ControllerManager::onConnected(ControllerPtr ctl) {
    bool foundSlot = false;
    for (int i = 0; i < BP32_MAX_GAMEPADS; i++) {
        if (s_rawControllers[i] == nullptr) {
            s_rawControllers[i] = ctl;
            foundSlot = true;

            ControllerProperties props = ctl->getProperties();
            LOG_INFO(TAG, "Controller connected at slot %d", i);
            String modelStr = ctl->getModelName();
            LOG_INFO(TAG, "  Model: %s", modelStr.c_str());
            LOG_INFO(TAG, "  VID: 0x%04x  PID: 0x%04x", props.vendor_id, props.product_id);

            // Store model name in state
            strncpy(s_states[i].modelName, modelStr.c_str(), sizeof(s_states[i].modelName) - 1);
            s_states[i].modelName[sizeof(s_states[i].modelName) - 1] = '\0';
            break;
        }
    }

    if (!foundSlot) {
        LOG_WARN(TAG, "Controller connected but no empty slot available");
    }
}

void ControllerManager::onDisconnected(ControllerPtr ctl) {
    for (int i = 0; i < BP32_MAX_GAMEPADS; i++) {
        if (s_rawControllers[i] == ctl) {
            LOG_INFO(TAG, "Controller disconnected from slot %d", i);
            s_rawControllers[i] = nullptr;

            // Clear the state for this slot
            memset(&s_states[i], 0, sizeof(ControllerState));
            break;
        }
    }
}

// ---------------------------------------------------------------------------
// Public methods
// ---------------------------------------------------------------------------

void ControllerManager::begin() {
    LOG_INFO(TAG, "Initializing Bluepad32...");

    // Clear all states
    memset(s_states, 0, sizeof(s_states));

    // Setup Bluepad32 with our callbacks
    BP32.setup(&ControllerManager::onConnected, &ControllerManager::onDisconnected, true);

    // Don't forget Bluetooth keys on every boot (allow re-pairing)
    // Uncomment the next line if you want to clear paired devices on every boot:
    // BP32.forgetBluetoothKeys();

    // Disable virtual device (mouse emulation on DualSense etc.)
    BP32.enableVirtualDevice(false);

    // Disable BLE service
    BP32.enableBLEService(false);

    LOG_INFO(TAG, "Bluepad32 firmware: %s", BP32.firmwareVersion());

    const uint8_t* addr = BP32.localBdAddress();
    LOG_INFO(TAG, "Bluetooth address: %02X:%02X:%02X:%02X:%02X:%02X",
             addr[0], addr[1], addr[2], addr[3], addr[4], addr[5]);
    LOG_INFO(TAG, "Scanning for controllers...");
}

// BT update rate tracking
static volatile unsigned long s_btUpdateCount = 0;
static unsigned long s_btLastLogMs = 0;

bool ControllerManager::update() {
    // Poll Bluepad32 for new data
    bool dataUpdated = BP32.update();

    if (dataUpdated) {
        s_btUpdateCount = s_btUpdateCount + 1;

        for (int i = 0; i < BP32_MAX_GAMEPADS; i++) {
            ControllerPtr ctl = s_rawControllers[i];

            if (ctl && ctl->isConnected() && ctl->hasData() && ctl->isGamepad()) {
                s_states[i].connected = true;
                s_states[i].lx = applyDeadZone(ctl->axisX());
                s_states[i].ly = applyDeadZone(ctl->axisY());
                s_states[i].rx = applyDeadZone(ctl->axisRX());
                s_states[i].ry = applyDeadZone(ctl->axisRY());
                s_states[i].l2 = ctl->brake();
                s_states[i].r2 = ctl->throttle();
                s_states[i].buttons = ctl->buttons();
                s_states[i].miscButtons = ctl->miscButtons();
                s_states[i].dpad = ctl->dpad();
            } else if (s_rawControllers[i] == nullptr) {
                s_states[i].connected = false;
            }
        }
    }

    // Log BT update rate and button state every 2 seconds
    unsigned long now = millis();
    if ((now - s_btLastLogMs) >= 2000) {
        unsigned long count = s_btUpdateCount;
        unsigned long elapsed = now - s_btLastLogMs;
        if (elapsed > 0) {
            unsigned long hz = (count * 1000) / elapsed;
            LOG_INFO(TAG, "BT input rate: %lu Hz (%lu updates in %lu ms)",
                     hz, count, elapsed);
        }
        s_btUpdateCount = 0;
        s_btLastLogMs = now;

        // Dump all button/axis state for the first connected controller
        for (int i = 0; i < CONTROLLER_MAX_COUNT; i++) {
            if (s_states[i].connected) {
                LOG_INFO(TAG, "Slot%d btns=0x%04X misc=0x%04X dpad=0x%02X L2=%d R2=%d",
                         i, s_states[i].buttons, s_states[i].miscButtons,
                         s_states[i].dpad, s_states[i].l2, s_states[i].r2);
                break;
            }
        }
    }

    // Human-override detection for the link lease ("a human always wins")
    s_physNewPress = false;
    s_physActive = false;
    for (int i = 0; i < CONTROLLER_MAX_COUNT; i++) {
        const ControllerState& st = s_states[i];
        PhysicalPrev& prev = s_physPrev[i];
        if (!st.connected) {
            prev = {0, 0, 0};
            continue;
        }
        if ((st.buttons & ~prev.buttons) || (st.miscButtons & ~prev.misc) || (st.dpad & ~prev.dpad)) {
            s_physNewPress = true;
        }
        if (st.buttons || st.miscButtons || st.dpad || st.lx || st.ly || st.rx || st.ry ||
            st.l2 > R2_TRIGGER_DEADZONE || st.r2 > R2_TRIGGER_DEADZONE) {
            s_physActive = true;
        }
        prev.buttons = st.buttons;
        prev.misc = st.miscButtons;
        prev.dpad = st.dpad;
    }

    return dataUpdated;
}

const ControllerState& ControllerManager::getState(int index) const {
    if (index < 0 || index >= CONTROLLER_MAX_COUNT) {
        static ControllerState emptyState = {};
        return emptyState;
    }
    return s_states[index];
}

int ControllerManager::getConnectedCount() const {
    int count = 0;
    for (int i = 0; i < CONTROLLER_MAX_COUNT; i++) {
        if (s_states[i].connected) {
            count++;
        }
    }
    return count;
}

// ---------------------------------------------------------------------------
// Active input
// ---------------------------------------------------------------------------

static int16_t clampAxis(int16_t v) {
    if (v > 512) { return 512; }
    if (v < -512) { return -512; }
    return v;
}

static int16_t clampTrigger(uint16_t v) {
    return (int16_t)(v > 1023 ? 1023 : v);
}

void ControllerManager::setLinkInput(int16_t lx, int16_t ly, int16_t rx, int16_t ry,
                                     uint16_t l2, uint16_t r2, uint16_t buttons,
                                     uint8_t miscButtons, uint8_t dpad) {
    s_linkState.lx = applyDeadZone(clampAxis(lx));
    s_linkState.ly = applyDeadZone(clampAxis(ly));
    s_linkState.rx = applyDeadZone(clampAxis(rx));
    s_linkState.ry = applyDeadZone(clampAxis(ry));
    s_linkState.l2 = clampTrigger(l2);
    s_linkState.r2 = clampTrigger(r2);
    s_linkState.buttons = buttons;
    s_linkState.miscButtons = miscButtons;
    s_linkState.dpad = dpad;
}

void ControllerManager::clearLinkInput() {
    memset(&s_linkState, 0, sizeof(s_linkState));
}

void ControllerManager::selectActive(bool linkActive, bool blocked) {
    ControllerState next;
    InputSource source = InputSource::None;
    memset(&next, 0, sizeof(next));
    if (blocked) {
        // disconnected: control code reacts as to a gamepad disconnect
    } else if (linkActive) {
        next = s_linkState;
        next.connected = true;
        strncpy(next.modelName, "JRS link", sizeof(next.modelName) - 1);
        source = InputSource::Link;
    } else {
        for (int i = 0; i < CONTROLLER_MAX_COUNT; i++) {
            if (s_states[i].connected) {
                next = s_states[i];
                source = InputSource::Gamepad;
                break;
            }
        }
        if (source == InputSource::Gamepad) {
            jrs::robot::InputBits b = {next.buttons, next.miscButtons, next.dpad};
            s_swallow.apply(b);
            next.buttons = b.buttons;
            next.miscButtons = b.misc;
            next.dpad = b.dpad;
        }
    }
    portENTER_CRITICAL(&s_activeMux);
    s_activeState = next;
    portEXIT_CRITICAL(&s_activeMux);
    s_activeSource = source;
}

const ControllerState& ControllerManager::getActiveState() const {
    return s_activeState;
}

void ControllerManager::copyActiveState(ControllerState& out) const {
    portENTER_CRITICAL(&s_activeMux);
    out = s_activeState;
    portEXIT_CRITICAL(&s_activeMux);
}

InputSource ControllerManager::getActiveSource() const {
    return s_activeSource;
}

bool ControllerManager::physicalNewPress() const {
    return s_physNewPress;
}

bool ControllerManager::physicalActive() const {
    return s_physActive;
}

void ControllerManager::swallowHeldButtons() {
    for (int i = 0; i < CONTROLLER_MAX_COUNT; i++) {
        if (s_states[i].connected) {
            s_swallow.swallow({s_states[i].buttons, s_states[i].miscButtons, s_states[i].dpad});
            return;
        }
    }
}

int16_t ControllerManager::applyDeadZone(int16_t value) const {
    if (value > -CONTROLLER_DEADZONE && value < CONTROLLER_DEADZONE) {
        return 0;
    }
    return value;
}
