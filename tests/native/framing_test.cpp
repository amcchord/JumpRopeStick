// Tests for shared/jrs_protocol framing (COBS + CRC) and message helpers.
#include <cstdlib>
#include <vector>

#include "jrs/framing.h"
#include "jrs/protocol.h"
#include "jrs/telemetry_schema.h"
#include "minitest.h"

using namespace jrs;

TEST(crc16_check_value) {
    const char* s = "123456789";
    CHECK_EQ(crc16((const uint8_t*)s, 9), 0x29B1);
}

TEST(cobs_roundtrip_edge_cases) {
    std::vector<std::vector<uint8_t>> cases = {
        {0x00},
        {0x00, 0x00},
        {0x11, 0x22, 0x00, 0x33},
        {0x11, 0x00, 0x00, 0x00},
    };
    // 253, 254, 255 and 600 non-zero bytes exercise the 0xFF block boundary.
    for (size_t n : {253u, 254u, 255u, 600u}) {
        std::vector<uint8_t> v(n);
        for (size_t i = 0; i < n; i++) v[i] = (uint8_t)(1 + (i % 255));
        cases.push_back(v);
    }
    for (auto& c : cases) {
        std::vector<uint8_t> enc(cobsMaxEncoded(c.size()));
        size_t n = cobsEncode(c.data(), c.size(), enc.data(), enc.size());
        CHECK(n > 0);
        for (size_t i = 0; i < n; i++) CHECK(enc[i] != 0);
        std::vector<uint8_t> dec(c.size() + 4);
        size_t m = cobsDecode(enc.data(), n, dec.data(), dec.size());
        CHECK_EQ(m, c.size());
        CHECK(memcmp(dec.data(), c.data(), c.size()) == 0);
    }
}

TEST(frame_roundtrip_through_stream_decoder_with_garbage) {
    uint8_t msg[64];
    PingPayload p{0x12345678};
    size_t len = buildMessage(msg, sizeof(msg), MSG_PING, 0, 7, &p, sizeof(p));
    CHECK_EQ(len, HEADER_SIZE + sizeof(p));

    uint8_t frame[MAX_FRAME];
    size_t flen = encodeFrame(msg, len, frame, sizeof(frame));
    CHECK(flen > len);
    CHECK_EQ(frame[0], 0);
    CHECK_EQ(frame[flen - 1], 0);

    // Boot-ROM style garbage, then two copies of the frame.
    std::vector<uint8_t> stream = {'e', 't', 's', ' ', 'J', 'u', 'n', 0x00, 0xFF, 0x13};
    stream.insert(stream.end(), frame, frame + flen);
    stream.insert(stream.end(), frame, frame + flen);

    FrameDecoder dec;
    int got = 0;
    for (uint8_t b : stream) {
        const uint8_t* out;
        size_t outLen;
        if (dec.push(b, out, outLen)) {
            MsgHeader h;
            CHECK(parseHeader(out, outLen, h));
            CHECK_EQ(h.type, MSG_PING);
            CHECK_EQ(h.seq, 7);
            PingPayload rp;
            CHECK(readPayload(out, outLen, rp));
            CHECK_EQ(rp.host_ms, 0x12345678u);
            got++;
        }
    }
    CHECK_EQ(got, 2);
    CHECK(dec.crcErrors() >= 1);  // the garbage before the first 0x00
}

TEST(frame_rejects_corruption) {
    uint8_t msg[16];
    size_t len = buildMessage(msg, sizeof(msg), MSG_GET_INFO, 0, 1, nullptr, 0);
    uint8_t frame[MAX_FRAME];
    size_t flen = encodeFrame(msg, len, frame, sizeof(frame));
    frame[2] ^= 0x40;  // flip a bit (stays non-zero)
    FrameDecoder dec;
    const uint8_t* out;
    size_t outLen;
    bool any = false;
    for (size_t i = 0; i < flen; i++) any |= dec.push(frame[i], out, outLen);
    CHECK(!any);
    CHECK_EQ(dec.crcErrors(), 1u);
}

TEST(max_size_message_fits_frame) {
    std::vector<uint8_t> msg(MAX_MESSAGE, 0xAB);
    msg[0] = MSG_TELEM;
    std::vector<uint8_t> frame(MAX_FRAME);
    size_t flen = encodeFrame(msg.data(), msg.size(), frame.data(), frame.size());
    CHECK(flen > 0 && flen <= MAX_FRAME);
    FrameDecoder dec;
    const uint8_t* out = nullptr;
    size_t outLen = 0;
    bool ok = false;
    for (size_t i = 0; i < flen; i++) ok |= dec.push(frame[i], out, outLen);
    CHECK(ok);
    CHECK_EQ(outLen, MAX_MESSAGE);
}

TEST(type_ranges) {
    CHECK(isRobotBound(MSG_PING));
    CHECK(isRobotBound(MSG_OTA_ABORT));
    CHECK(isRobotOrigin(MSG_TELEM));
    CHECK(isBridgeCommand(MSG_BRIDGE_SCAN));
    CHECK(isBridgeOrigin(MSG_BRIDGE_STATUS));
    CHECK(!isRobotBound(MSG_BRIDGE_STATUS));
}

TEST(telemetry_samples_fit_link_mtu) {
    // At the minimum supported MTU at least one sample must fit in a TELEM message.
    size_t room = MIN_LINK_MTU - 3 - HEADER_SIZE - sizeof(TelemHeader);
    CHECK(room >= telemetry::SAMPLE_SIZE);
    // At the bridge's requested MTU (517) three samples fit.
    size_t room517 = 517 - 3 - HEADER_SIZE - sizeof(TelemHeader);
    CHECK(room517 / telemetry::SAMPLE_SIZE >= 3);
    CHECK_EQ(telemetry::FIELDS[0].offset, 0);
    CHECK_EQ(telemetry::SCHEMA_JSON_LEN, strlen(telemetry::SCHEMA_JSON));
}
