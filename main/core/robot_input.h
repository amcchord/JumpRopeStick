// =============================================================================
// Input helpers for link/gamepad arbitration (portable robot core, jrs::robot)
// =============================================================================
//   PressSwallow  after a human takes control back from the link, the
//                 buttons held at that moment are masked out of the active
//                 input until released, so the press that revoked the lease
//                 does not also trigger L1 / Y / X / d-pad trim etc.
//   SlackHold     "arms stay slack" latch (after MOTORS_OFF, lease loss,
//                 e-stop, OTA, a takeover that ended an ARM_TARGET override).
//                 It releases only on a neutral -> active transition of
//                 arm-relevant input from the same input source, never on
//                 input that was already held when the latch engaged.
// =============================================================================
#pragma once

#include <stdint.h>

namespace jrs {
namespace robot {

struct InputBits {
    uint16_t buttons;
    uint16_t misc;
    uint8_t dpad;
};

class PressSwallow {
public:
    void swallow(const InputBits& held) { _mask = held; }
    // Drop released bits from the mask, then clear masked bits from `io`.
    void apply(InputBits& io);
    bool active() const { return _mask.buttons || _mask.misc || _mask.dpad; }

private:
    InputBits _mask = {0, 0, 0};
};

// Arm-relevant input: any button except R1 (0x0020, drive full-speed
// modifier), misc buttons, d-pad, left stick, R2 beyond its dead zone.
// Axes are expected with the dead zone already applied.
bool armIntent(const InputBits& b, int16_t lx, int16_t ly, int16_t r2, int16_t r2Deadzone);

class SlackHold {
public:
    void engage() { _held = true; }
    void release() { _held = false; }
    bool held() const { return _held; }

    // Feed the active input once per loop. `source` identifies the input
    // (e.g. gamepad vs link); disconnected iterations are ignored and a
    // source change only re-seeds the previous state. Returns true when the
    // hold was released by this sample.
    bool update(bool connected, uint8_t source, bool intent);

private:
    bool _held = false;
    bool _prevIntent = false;
    uint8_t _prevSource = 0xFF;
};

}  // namespace robot
}  // namespace jrs
