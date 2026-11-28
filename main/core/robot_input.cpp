// Input arbitration helpers (see robot_input.h).
#include "robot_input.h"

namespace jrs {
namespace robot {

void PressSwallow::apply(InputBits& io) {
    _mask.buttons &= io.buttons;
    _mask.misc &= io.misc;
    _mask.dpad &= io.dpad;
    io.buttons &= (uint16_t)~_mask.buttons;
    io.misc &= (uint16_t)~_mask.misc;
    io.dpad &= (uint8_t)~_mask.dpad;
}

bool armIntent(const InputBits& b, int16_t lx, int16_t ly, int16_t r2, int16_t r2Deadzone) {
    return (b.buttons & (uint16_t)~0x0020u) || b.misc || b.dpad || lx || ly || r2 > r2Deadzone;
}

bool SlackHold::update(bool connected, uint8_t source, bool intent) {
    if (!connected) {
        return false;
    }
    bool rising = intent && !_prevIntent && source == _prevSource;
    _prevIntent = intent;
    _prevSource = source;
    if (_held && rising) {
        _held = false;
        return true;
    }
    return false;
}

}  // namespace robot
}  // namespace jrs
