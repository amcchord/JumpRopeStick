// Tests for takeover press swallowing and the slack-hold release rule
// (main/core/robot_input.*).
#include "minitest.h"
#include "robot_input.h"

using namespace jrs::robot;

TEST(input_swallow_masks_revoking_press_until_released) {
    PressSwallow sw;
    CHECK(!sw.active());
    // Human presses L1 (0x10) + d-pad up to take over from the link
    sw.swallow({0x0010, 0, 0x01});
    CHECK(sw.active());

    InputBits b{0x0010, 0, 0x01};
    sw.apply(b);
    CHECK_EQ(b.buttons, 0);  // L1 edge never reaches the control code
    CHECK_EQ(b.dpad, 0);     // nor the level-triggered trim

    // Another button pressed while L1 is still held passes through
    b = {0x0010 | 0x0004, 0, 0x01};
    sw.apply(b);
    CHECK_EQ(b.buttons, 0x0004);

    // L1 released (d-pad still held) -> L1 leaves the mask, d-pad stays masked
    b = {0x0000, 0, 0x01};
    sw.apply(b);
    CHECK_EQ(b.dpad, 0);
    CHECK(sw.active());
    // L1 pressed again works; d-pad released
    b = {0x0010, 0, 0x00};
    sw.apply(b);
    CHECK_EQ(b.buttons, 0x0010);
    CHECK(!sw.active());
    // d-pad pressed again works
    b = {0, 0, 0x01};
    sw.apply(b);
    CHECK_EQ(b.dpad, 0x01);
}

TEST(input_arm_intent_ignores_drive_controls) {
    CHECK(!armIntent({0, 0, 0}, 0, 0, 0, 20));
    CHECK(!armIntent({0x0020, 0, 0}, 0, 0, 0, 20));  // R1 = drive speed modifier
    CHECK(!armIntent({0, 0, 0}, 0, 0, 20, 20));      // R2 inside dead zone
    CHECK(armIntent({0x0001, 0, 0}, 0, 0, 0, 20));
    CHECK(armIntent({0, 0x02, 0}, 0, 0, 0, 20));
    CHECK(armIntent({0, 0, 0x04}, 0, 0, 0, 20));
    CHECK(armIntent({0, 0, 0}, 100, 0, 0, 20));
    CHECK(armIntent({0, 0, 0}, 0, -100, 0, 20));
    CHECK(armIntent({0, 0, 0}, 0, 0, 21, 20));
}

TEST(input_slack_hold_releases_only_on_neutral_to_active) {
    SlackHold h;
    const uint8_t PAD = 1;
    // Human holding a stick when the hold engages: no release while held
    h.update(true, PAD, true);
    h.engage();
    for (int i = 0; i < 5; i++) CHECK(!h.update(true, PAD, true));
    CHECK(h.held());
    // Released, then deflected again -> release
    CHECK(!h.update(true, PAD, false));
    CHECK(h.update(true, PAD, true));
    CHECK(!h.held());
}

TEST(input_slack_hold_ignores_disconnected_and_source_changes) {
    SlackHold h;
    const uint8_t PAD = 1, LINK = 2;
    h.update(true, LINK, false);
    h.engage();
    // Lease-loss pulse (input disconnected) does not count
    CHECK(!h.update(false, 0, false));
    // Source switches to a gamepad whose button is already held: only re-seeds
    CHECK(!h.update(true, PAD, true));
    CHECK(h.held());
    CHECK(!h.update(true, PAD, true));
    CHECK(!h.update(true, PAD, false));
    CHECK(h.update(true, PAD, true));

    // Link: neutral GAMEPAD then deflected GAMEPAD releases it
    SlackHold k;
    k.update(true, LINK, false);
    k.engage();
    CHECK(!k.update(true, LINK, false));
    CHECK(k.update(true, LINK, true));
}
