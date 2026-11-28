#include "ui.h"

#include <M5Unified.h>
#include <stdio.h>
#include <string.h>

#include "config.h"
#include "core/bridge_estop_controller.h"
#include "core/bridge_link_util.h"
#include "core/bridge_telemetry_peek.h"
#include "link_service.h"

using jrs::bridge::EstopController;

namespace ui {

namespace {

// ---- palette (RGB565) -------------------------------------------------------
constexpr uint16_t C_BG = 0x0000;
constexpr uint16_t C_FG = 0xFFFF;
constexpr uint16_t C_DIM = 0x8410;    // mid grey
constexpr uint16_t C_PANEL = 0x2124;  // very dark grey
constexpr uint16_t C_GREEN = 0x0400;
constexpr uint16_t C_LIME = 0x07E0;
constexpr uint16_t C_AMBER = 0xFD20;
constexpr uint16_t C_BLUE = 0x0019;
constexpr uint16_t C_GREY = 0x4208;
constexpr uint16_t C_RED = 0xF800;
constexpr uint16_t C_DARKRED = 0x8000;
constexpr uint16_t C_CYAN = 0x07FF;
constexpr uint16_t C_YELLOW = 0xFFE0;

constexpr int W = 320;
constexpr int H = 240;
constexpr int SCREENS = 2;
constexpr uint32_t BANNER_CONFIRM_MS = 3000;
constexpr uint32_t TOAST_MS = 3000;

M5Canvas s_canvas(&M5.Display);
lgfx::LovyanGFX* s_g = &M5.Display;  // canvas if it could be allocated, else the panel
bool s_useCanvas = false;

int s_screen = 0;
uint32_t s_lastFrameMs = 0;
bool s_dirty = true;
uint32_t s_vibeOffMs = 0;
uint32_t s_estopLocalUntil = 0;  // instant feedback before the next snapshot
bool s_bHoldFired = false;
bool s_cHoldFired = false;

linksvc::Snapshot s_snap;
bool s_haveSnap = false;
jrs::bridge::RateMeter s_rateTo;
jrs::bridge::RateMeter s_rateFrom;

void vibrate(uint32_t ms) {
    M5.Power.setVibration(160);
    s_vibeOffMs = millis() + ms;
    if (s_vibeOffMs == 0) {
        s_vibeOffMs = 1;
    }
}

const char* stateText(uint8_t st) {
    switch (st) {
        case jrs::BL_CONNECTED: return "CONNECTED";
        case jrs::BL_CONNECTING: return "CONNECTING";
        case jrs::BL_SCANNING: return "SCANNING";
        default: return "IDLE";
    }
}

uint16_t stateColor(uint8_t st) {
    switch (st) {
        case jrs::BL_CONNECTED: return C_GREEN;
        case jrs::BL_CONNECTING: return C_AMBER;
        case jrs::BL_SCANNING: return C_BLUE;
        default: return C_GREY;
    }
}

bool hostActive(const linksvc::Snapshot& s) {
    return s.hostSeen && (s.nowMs - s.lastHostMs) <= cfg::HOST_ACTIVE_MS;
}

void text(const char* str, int x, int y, const lgfx::IFont* font, uint16_t fg, textdatum_t datum = top_left) {
    s_g->setFont(font);
    s_g->setTextColor(fg);
    s_g->setTextDatum(datum);
    s_g->drawString(str, x, y);
}

// Small rounded "chip" drawn right-to-left; returns the new right edge.
int chip(int right, int y, const char* label, uint16_t bg, uint16_t fg) {
    s_g->setFont(&fonts::Font2);
    const int w = s_g->textWidth(label) + 10;
    const int x = right - w;
    s_g->fillRoundRect(x, y, w, 18, 4, bg);
    s_g->setTextColor(fg);
    s_g->setTextDatum(middle_center);
    s_g->drawString(label, x + w / 2, y + 9);
    return x - 4;
}

void drawHeader(const linksvc::Snapshot& s) {
    const uint8_t st = s.link.state;
    s_g->fillRect(0, 0, W, 32, stateColor(st));
    text(stateText(st), 8, 16, &fonts::FreeSansBold12pt7b, C_FG, middle_left);
    char right[40];
    if (st == jrs::BL_CONNECTED || st == jrs::BL_CONNECTING) {
        snprintf(right, sizeof(right), "%s", s.link.name);
    } else if (!s.ble.autoConnect) {
        snprintf(right, sizeof(right), "auto-connect off");
    } else {
        snprintf(right, sizeof(right), "%s", s.ble.target[0] ? s.ble.target : "any JRS-*");
    }
    text(right, W - 8, 16, &fonts::Font2, C_FG, middle_right);
}

void drawLinkLine(const linksvc::Snapshot& s) {
    char line[64];
    switch (s.link.state) {
        case jrs::BL_CONNECTED:
            snprintf(line, sizeof(line), "RSSI %d dBm   MTU %u   %.2f ms", (int)s.link.rssi, (unsigned)s.link.mtu,
                     s.ble.connInterval * 1.25f);
            break;
        case jrs::BL_CONNECTING:
            snprintf(line, sizeof(line), "connecting...");
            break;
        case jrs::BL_SCANNING:
            snprintf(line, sizeof(line), "searching for %s", s.ble.target[0] ? s.ble.target : "first JRS robot");
            break;
        default:
            snprintf(line, sizeof(line), "idle - hold C to reconnect");
            break;
    }
    text(line, 8, 38, &fonts::Font2, s.link.state == jrs::BL_CONNECTED ? C_FG : C_DIM);
}

// E-stop banner text for the current state. Returns false if no banner.
bool estopBanner(const linksvc::Snapshot& s, uint32_t now, uint16_t& color, const char*& title, char* sub, size_t subSize) {
    const auto state = (EstopController::State)s.estopState;
    const auto outcome = (EstopController::Outcome)s.estopOutcome;
    const bool connected = s.link.state == jrs::BL_CONNECTED;
    color = C_RED;
    title = "E-STOP";
    if (state == EstopController::State::EstopPending) {
        if (!connected) {
            snprintf(sub, subSize, "NO LINK - sends when robot connects");
        } else if (s.estopRejectStatus) {
            snprintf(sub, subSize, "robot rejected (status %u) - retrying", (unsigned)s.estopRejectStatus);
        } else {
            snprintf(sub, subSize, "sent - waiting for robot");
        }
        return true;
    }
    if (state == EstopController::State::ClearPending) {
        color = C_AMBER;
        title = "CLEARING";
        snprintf(sub, subSize, "waiting for robot");
        return true;
    }
    if (connected && s.estopReported) {
        snprintf(sub, subSize, "robot e-stopped - hold B 1 s to clear");
        return true;
    }
    if (outcome == EstopController::Outcome::EstopConfirmed && (now - s.estopOutcomeMs) < BANNER_CONFIRM_MS) {
        snprintf(sub, subSize, "confirmed by robot");
        return true;
    }
    if ((int32_t)(s_estopLocalUntil - now) > 0) {
        snprintf(sub, subSize, "sending...");
        return true;
    }
    return false;
}

void drawBanner(uint16_t color, const char* title, const char* sub) {
    s_g->fillRoundRect(6, 58, W - 12, 96, 8, color);
    s_g->drawRoundRect(6, 58, W - 12, 96, 8, C_FG);
    text(title, W / 2, 96, &fonts::FreeSansBold24pt7b, C_FG, middle_center);
    text(sub, W / 2, 136, &fonts::Font2, C_FG, middle_center);
}

void drawRobot(const linksvc::Snapshot& s) {
    char buf[48];
    // Mode
    text("mode", 8, 60, &fonts::Font2, C_DIM);
    if (s.modeKnown) {
        text(jrs::bridge::modeName(s.mode), 8, 78, &fonts::FreeSansBold12pt7b,
             s.mode == jrs::telemetry::MODE_ESTOP ? C_RED : C_FG);
    } else {
        text(s.link.state == jrs::BL_CONNECTED ? "waiting for STATUS" : "--", 8, 80, &fonts::Font2, C_DIM);
    }
    // Chips (right aligned)
    int right = W - 8;
    if (s.estopReported) {
        right = chip(right, 60, "E-STOP", C_RED, C_FG);
    }
    if (s.leaseHeld) {
        right = chip(right, 60, "LEASE", C_CYAN, C_BG);
    }
    if (s.statusFresh && s.gamepads > 0) {
        right = chip(right, 60, "PAD", C_BLUE, C_FG);
    }
    if (s.telemFresh && (s.flags & jrs::telemetry::FLAG_CAN_OK)) {
        chip(right, 60, "CAN", C_GREY, C_FG);
    }

    // Pitch
    text("pitch", 8, 106, &fonts::Font2, C_DIM);
    if (s.telemFresh) {
        snprintf(buf, sizeof(buf), "%.1f", s.pitchDeg);
        text(buf, 8, 122, &fonts::FreeSansBold24pt7b, C_FG);
        s_g->setFont(&fonts::FreeSansBold24pt7b);
        const int x = 8 + s_g->textWidth(buf) + 6;
        s_g->drawCircle(x + 4, 128, 4, C_FG);  // degree sign
        s_g->drawCircle(x + 4, 128, 3, C_FG);
    } else {
        text("--", 8, 122, &fonts::FreeSansBold24pt7b, C_DIM);
        if (s.schemaMismatch) {
            text("schema mismatch", 60, 136, &fonts::Font2, C_YELLOW);
        } else if (s.link.state == jrs::BL_CONNECTED) {
            text("no TELEM stream", 60, 136, &fonts::Font2, C_DIM);
        }
    }
    // Bus voltage
    text("bus", 214, 106, &fonts::Font2, C_DIM);
    if (s.telemFresh && s.vbusV > 0.1f) {
        snprintf(buf, sizeof(buf), "%.1f V", s.vbusV);
        text(buf, 214, 124, &fonts::FreeSansBold18pt7b, C_FG);
    } else {
        text("--", 214, 124, &fonts::FreeSansBold18pt7b, C_DIM);
    }
}

void drawTraffic(const linksvc::Snapshot& s, uint32_t now) {
    char buf[64];
    snprintf(buf, sizeof(buf), "host>robot %.0f/s   robot>host %.0f/s", s_rateTo.perSecond(), s_rateFrom.perSecond());
    text(buf, 8, 160, &fonts::Font2, C_FG);
    snprintf(buf, sizeof(buf), "drop %lu   crc %lu", (unsigned long)s.counters.dropped, (unsigned long)s.crcErrors);
    text(buf, 8, 180, &fonts::Font2, s.counters.dropped ? C_YELLOW : C_DIM);

    const bool active = hostActive(s);
    s_g->fillCircle(W - 16, 188, 7, active ? C_LIME : (s.hostSeen ? C_GREY : C_PANEL));
    s_g->drawCircle(W - 16, 188, 7, C_DIM);
    text(active ? "HOST" : (s.hostSeen ? "host idle" : "no host"), W - 30, 188, &fonts::Font2, active ? C_FG : C_DIM,
         middle_right);

    // Toast for clear outcomes, else uptime.
    const auto outcome = (EstopController::Outcome)s.estopOutcome;
    const bool recent = s.estopOutcomeMs && (now - s.estopOutcomeMs) < TOAST_MS;
    if (recent && outcome != EstopController::Outcome::EstopConfirmed && outcome != EstopController::Outcome::None) {
        const char* msg = "";
        switch (outcome) {
            case EstopController::Outcome::ClearConfirmed: msg = "e-stop cleared"; break;
            case EstopController::Outcome::ClearRejected: msg = "clear rejected by robot"; break;
            case EstopController::Outcome::ClearTimedOut: msg = "clear: no answer"; break;
            case EstopController::Outcome::ClearNoLink: msg = "clear: no link, not sent"; break;
            default: break;
        }
        text(msg, 8, 200, &fonts::Font2, outcome == EstopController::Outcome::ClearConfirmed ? C_LIME : C_YELLOW);
    } else {
        char up[24];
        jrs::bridge::formatUptime(s.nowMs, up, sizeof(up));
        snprintf(buf, sizeof(buf), "up %s", up);
        text(buf, 8, 200, &fonts::Font2, C_DIM);
    }
    snprintf(buf, sizeof(buf), "%d/%d", s_screen + 1, SCREENS);
    text(buf, W - 8, 200, &fonts::Font2, C_DIM, top_right);
}

void drawButtons(uint32_t now) {
    const int y = 220;
    const int h = 20;
    const int w = 100;
    const int xs[3] = {4, 110, 216};
    // A
    s_g->fillRoundRect(xs[0], y, w, h, 4, C_RED);
    text("E-STOP", xs[0] + w / 2, y + h / 2, &fonts::Font2, C_FG, middle_center);
    // B (hold progress)
    s_g->fillRoundRect(xs[1], y, w, h, 4, C_PANEL);
    if (M5.BtnB.isPressed() && !s_bHoldFired) {
        const uint32_t held = now - M5.BtnB.lastChange();
        const int pw = (int)(w * (held > cfg::HOLD_MS ? cfg::HOLD_MS : held) / cfg::HOLD_MS);
        s_g->fillRoundRect(xs[1], y, pw, h, 4, C_AMBER);
    }
    text("hold: CLEAR", xs[1] + w / 2, y + h / 2, &fonts::Font2, C_FG, middle_center);
    // C (tap / hold progress)
    s_g->fillRoundRect(xs[2], y, w, h, 4, C_PANEL);
    if (M5.BtnC.isPressed() && !s_cHoldFired) {
        const uint32_t held = now - M5.BtnC.lastChange();
        const int pw = (int)(w * (held > cfg::HOLD_MS ? cfg::HOLD_MS : held) / cfg::HOLD_MS);
        s_g->fillRoundRect(xs[2], y, pw, h, 4, C_BLUE);
    }
    text("NEXT / RECON", xs[2] + w / 2, y + h / 2, &fonts::Font2, C_FG, middle_center);
}

void drawLinkScreen(const linksvc::Snapshot& s, uint32_t now) {
    drawLinkLine(s);
    uint16_t color;
    const char* title;
    char sub[64];
    if (estopBanner(s, now, color, title, sub, sizeof(sub))) {
        drawBanner(color, title, sub);
    } else {
        drawRobot(s);
    }
    drawTraffic(s, now);
}

void drawStatsScreen(const linksvc::Snapshot& s, uint32_t now) {
    char buf[80];
    int y = 36;
    const int dy = 16;
    auto line = [&](uint16_t color) {
        text(buf, 6, y, &fonts::Font2, color);
        y += dy;
    };
    const jrs::bridge::RouterCounters& c = s.counters;
    snprintf(buf, sizeof(buf), "to robot %lu  from robot %lu  host %lu", (unsigned long)c.to_robot,
             (unsigned long)c.from_robot, (unsigned long)c.host_frames);
    line(C_FG);
    snprintf(buf, sizeof(buf), "drop %lu: busy %lu mtu %lu link %lu ser %lu ring %lu", (unsigned long)c.dropped,
             (unsigned long)c.drop_busy, (unsigned long)c.drop_too_long, (unsigned long)c.drop_not_connected,
             (unsigned long)c.drop_serial_full, (unsigned long)c.drop_external);
    line(c.dropped ? C_YELLOW : C_FG);
    snprintf(buf, sizeof(buf), "crc %lu  bad type %lu  bad robot %lu  ring peak %lu", (unsigned long)s.crcErrors,
             (unsigned long)c.drop_bad_type, (unsigned long)c.drop_bad_robot, (unsigned long)s.ble.ringHighWater);
    line(C_FG);
    snprintf(buf, sizeof(buf), "BLE conn %lu disc %lu fail %lu  last 0x%03X", (unsigned long)s.ble.connects,
             (unsigned long)s.ble.disconnects, (unsigned long)s.ble.connectFailures,
             (unsigned)s.ble.lastDisconnectReason);
    line(C_FG);
    snprintf(buf, sizeof(buf), "target \"%s\"  auto %s%s", s.ble.target, s.ble.autoConnect ? "on" : "off",
             s.ble.hostScanActive ? "  scanning" : "");
    line(C_FG);
    if (s.infoValid) {
        snprintf(buf, sizeof(buf), "robot fw %s%s", s.robotFw, s.schemaMismatch ? "  SCHEMA!" : "");
    } else {
        snprintf(buf, sizeof(buf), "robot fw ? (no INFO reply yet)");
    }
    line(s.schemaMismatch ? C_YELLOW : C_DIM);
    snprintf(buf, sizeof(buf), "bridge %s  heap %luk  psram %luk", JRS_BRIDGE_VERSION,
             (unsigned long)(ESP.getFreeHeap() / 1024), (unsigned long)(ESP.getFreePsram() / 1024));
    line(C_DIM);

    // Recent BRIDGE_LOG lines (also sent to the host).
    s_g->drawFastHLine(0, y + 1, W, C_GREY);
    y += 4;
    s_g->setFont(&fonts::Font0);
    s_g->setTextDatum(top_left);
    for (uint8_t i = 0; i < s.logCount && y < 212; i++) {
        const uint8_t lvl = s.logLevel[i];
        s_g->setTextColor(lvl == jrs::LL_ERROR ? C_RED : (lvl == jrs::LL_WARN ? C_YELLOW : C_FG));
        char l[54];
        strncpy(l, s.logText[i], sizeof(l) - 1);
        l[sizeof(l) - 1] = '\0';
        s_g->drawString(l, 4, y);
        y += 10;
    }
    (void)now;
}

void render(uint32_t now) {
    if (s_useCanvas) {
        s_g->fillScreen(C_BG);
    } else {
        M5.Display.startWrite();
        M5.Display.fillScreen(C_BG);
    }
    if (!s_haveSnap) {
        text("JRS bridge " JRS_BRIDGE_VERSION, W / 2, H / 2, &fonts::FreeSansBold12pt7b, C_FG, middle_center);
    } else {
        drawHeader(s_snap);
        if (s_screen == 0) {
            drawLinkScreen(s_snap, now);
        } else {
            drawStatsScreen(s_snap, now);
        }
    }
    drawButtons(now);
    if (s_useCanvas) {
        s_canvas.pushSprite(0, 0);
    } else {
        M5.Display.endWrite();
    }
}

void handleButtons(uint32_t now) {
    if (M5.BtnA.wasPressed()) {
        linksvc::post(linksvc::UiCommand::Estop);
        s_estopLocalUntil = now + 1500;
        s_screen = 0;  // make sure the banner is visible
        vibrate(200);
        s_dirty = true;
    }

    if (M5.BtnB.wasReleased()) {
        s_bHoldFired = false;
        s_dirty = true;
    } else if (M5.BtnB.isPressed()) {
        if (!s_bHoldFired && M5.BtnB.pressedFor(cfg::HOLD_MS)) {
            s_bHoldFired = true;
            linksvc::post(linksvc::UiCommand::ClearEstop);
            s_estopLocalUntil = 0;
            vibrate(80);
        }
        s_dirty = true;
    }

    if (M5.BtnC.wasReleased()) {
        if (!s_cHoldFired) {
            s_screen = (s_screen + 1) % SCREENS;
        }
        s_cHoldFired = false;
        s_dirty = true;
    } else if (M5.BtnC.isPressed()) {
        if (!s_cHoldFired && M5.BtnC.pressedFor(cfg::HOLD_MS)) {
            s_cHoldFired = true;
            linksvc::post(linksvc::UiCommand::Reconnect);
            vibrate(80);
        }
        s_dirty = true;
    }
}

}  // namespace

void begin() {
    M5.Display.setBrightness(cfg::BRIGHTNESS);
    M5.Display.fillScreen(C_BG);
    s_canvas.setColorDepth(16);
    s_canvas.setPsram(true);
    if (s_canvas.createSprite(W, H)) {
        s_useCanvas = true;
        s_g = &s_canvas;
    } else {
        s_useCanvas = false;
        s_g = &M5.Display;  // no PSRAM: draw straight to the panel (flickers, still works)
    }
    render(millis());
}

void loop() {
    M5.update();
    const uint32_t now = millis();
    handleButtons(now);

    if (s_vibeOffMs && (int32_t)(now - s_vibeOffMs) >= 0) {
        M5.Power.setVibration(0);
        s_vibeOffMs = 0;
    }

    const uint32_t since = now - s_lastFrameMs;
    if ((s_dirty && since >= cfg::UI_MIN_FRAME_MS) || since >= cfg::UI_IDLE_FRAME_MS) {
        if (linksvc::snapshot(s_snap)) {
            s_haveSnap = true;
            s_rateTo.update(s_snap.counters.to_robot, s_snap.nowMs);
            s_rateFrom.update(s_snap.counters.from_robot, s_snap.nowMs);
        }
        render(now);
        s_lastFrameMs = now;
        s_dirty = false;
    }
    delay(5);
}

}  // namespace ui
