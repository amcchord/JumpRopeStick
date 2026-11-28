// Link dispatcher implementation (see robot_link.h).
#include "robot_link.h"

#include <math.h>
#include <string.h>

namespace jrs {
namespace robot {

namespace {

// All sessions run on one thread (see robot_link.h), so they share one
// message build buffer instead of 512 bytes of internal RAM each.
uint8_t s_scratch[MAX_MESSAGE];

uint8_t* payloadPtr() { return s_scratch + HEADER_SIZE; }

}  // namespace

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

uint8_t setParamRecorded(RobotApi& robot, uint16_t id, float value, float* applied) {
    float v = 0.0f;
    uint8_t st = robot.params().set(id, value, &v);
    if (st == ST_OK) {
        const ParamDef* d = ParamRegistry::defById(id);
        robot.events().record(telemetry::EV_PARAM_SET, (float)id, v, robot.nowMs(), d ? d->name : nullptr);
        if (applied) {
            *applied = v;
        }
    }
    return st;
}

bool fillParamValue(const ParamRegistry& params, uint16_t id, ParamValuePayload& out) {
    const ParamDef* d = ParamRegistry::defById(id);
    if (d == nullptr) {
        return false;
    }
    memset(&out, 0, sizeof(out));
    out.id = d->id;
    out.count = ParamRegistry::count();
    out.value = params.get(id);
    out.min = d->min;
    out.max = d->max;
    out.def = d->def;
    out.flags = d->flags;
    copyFixedString(out.name, sizeof(out.name), d->name);
    copyFixedString(out.unit, sizeof(out.unit), d->unit);
    return true;
}

// ---------------------------------------------------------------------------
// Session basics
// ---------------------------------------------------------------------------

LinkSession::LinkSession(RobotApi& robot, LinkOutput& out, uint8_t source, bool streaming)
    : _robot(robot), _out(out), _source(source), _streaming(streaming) {}

void LinkSession::reset() {
    _stream = false;
    _divider = (uint8_t)_robot.params().getInt(P_TELEM_DIVIDER);
    if (_divider == 0) {
        _divider = 1;
    }
    if (_logs) {
        _robot.setLogForwarding(false);
    }
    _logs = false;
    _telemCursor = _robot.telemetry().newestSeq();
    _telemDropped = 0;
    _telemSent = 0;
    _eventCursor = _robot.events().newestIndex();
    _lastStatusMs = 0;
    _statusSentOnce = false;
    _txSeq = 0;
    _estopAckWindowMs = 0;
    _estopAcksInWindow = 0;
    _dump = DumpJob();
    _list = ListJob();
    _evReplay = EventReplayJob();
}

void LinkSession::cancelJobs() {
    _dump = DumpJob();
    _list = ListJob();
    _evReplay = EventReplayJob();
}

size_t LinkSession::samplesPerMessage() const {
    size_t max = _out.maxMessage();
    if (max > MAX_MESSAGE) {
        max = MAX_MESSAGE;
    }
    const size_t overhead = HEADER_SIZE + sizeof(TelemHeader);
    if (max < overhead + telemetry::SAMPLE_SIZE) {
        return 0;
    }
    size_t k = (max - overhead) / telemetry::SAMPLE_SIZE;
    return k > 255 ? 255 : k;
}

bool LinkSession::send(uint8_t type, uint8_t flags, uint16_t seq, const void* payload, size_t len,
                       const void* tail, size_t tailLen) {
    size_t cap = _out.maxMessage();
    if (cap > MAX_MESSAGE) {
        cap = MAX_MESSAGE;
    }
    if (cap == 0 || _out.freeSlots() == 0) {
        return false;
    }
    size_t total = HEADER_SIZE + len + tailLen;
    if (total > cap) {
        return false;
    }
    MsgHeader h;
    h.type = type;
    h.flags = flags;
    h.seq = seq;
    memcpy(s_scratch, &h, HEADER_SIZE);
    // payload may already live in the scratch buffer (packed telemetry)
    if (len && payload != payloadPtr()) {
        memmove(s_scratch + HEADER_SIZE, payload, len);
    }
    if (tailLen) {
        memcpy(s_scratch + HEADER_SIZE + len, tail, tailLen);
    }
    return _out.send(s_scratch, total);
}

void LinkSession::ack(uint8_t forType, uint16_t seq, uint8_t status, int32_t value, uint8_t extraFlags) {
    AckPayload a;
    a.for_type = forType;
    a.status = status;
    a.reserved = 0;
    a.value = value;
    send(MSG_ACK, (uint8_t)(HF_REPLY | extraFlags), seq, &a, sizeof(a));
}

bool LinkSession::takeMotion(uint8_t forType, uint16_t seq) {
    uint8_t st;
    if (_robot.otaActive()) {
        st = ST_BUSY;
    } else {
        st = _robot.arbiter().motion(_source, _robot.nowMs(), (uint32_t)_robot.params().getInt(P_LINK_HOLDOFF_MS));
    }
    if (st != ST_OK) {
        bool fireAndForget = forType != MSG_ACTION;
        if (st == ST_ESTOPPED && fireAndForget) {
            uint32_t now = _robot.nowMs();
            if (now - _estopAckWindowMs >= 1000) {
                _estopAckWindowMs = now;
                _estopAcksInWindow = 0;
            }
            if (_estopAcksInWindow >= MAX_ESTOP_ACKS_PER_S) {
                return false;
            }
            _estopAcksInWindow++;
        }
        ack(forType, seq, st);
        return false;
    }
    return true;
}

// ---------------------------------------------------------------------------
// Request handling
// ---------------------------------------------------------------------------

void LinkSession::handle(const uint8_t* msg, size_t len) {
    MsgHeader h;
    if (!parseHeader(msg, len, h)) {
        return;
    }
    if (!isRobotBound(h.type)) {
        return;  // never answer robot/bridge-originated types (avoids loops)
    }
    const uint16_t seq = h.seq;
    const uint32_t now = _robot.nowMs();

    switch (h.type) {
        case MSG_PING: {
            PingPayload p;
            if (!readPayload(msg, len, p)) {
                ack(h.type, seq, ST_BAD_LENGTH);
                return;
            }
            PongPayload r;
            r.host_ms = p.host_ms;
            r.robot_ms = now;
            send(MSG_PONG, HF_REPLY, seq, &r, sizeof(r));
            return;
        }

        case MSG_GET_INFO: {
            InfoPayload info;
            memset(&info, 0, sizeof(info));
            _robot.fillInfo(info);
            info.link_mtu = _out.linkMtu();
            send(MSG_INFO, HF_REPLY, seq, &info, sizeof(info));
            return;
        }

        case MSG_HEARTBEAT:
            takeMotion(h.type, seq);
            return;

        case MSG_STREAM_CONFIG: {
            StreamConfigPayload p;
            if (!readPayload(msg, len, p)) {
                ack(h.type, seq, ST_BAD_LENGTH);
                return;
            }
            if (!_streaming) {
                ack(h.type, seq, ST_NOT_ALLOWED);
                return;
            }
            uint8_t div = p.divider ? p.divider : (uint8_t)_robot.params().getInt(P_TELEM_DIVIDER);
            if (div == 0) {
                div = 1;
            }
            bool wasStreaming = _stream;
            _stream = p.enable != 0;
            _divider = div;
            if (_stream && !wasStreaming) {
                _telemCursor = _robot.telemetry().newestSeq();
            }
            bool logs = p.logs != 0;
            if (logs != _logs) {
                _logs = logs;
                _robot.setLogForwarding(logs);
            }
            ack(h.type, seq, ST_OK, _divider);
            return;
        }

        case MSG_GAMEPAD: {
            GamepadPayload g;
            if (!readPayload(msg, len, g)) {
                ack(h.type, seq, ST_BAD_LENGTH);
                return;
            }
            if (takeMotion(h.type, seq)) {
                _robot.setVirtualGamepad(g);
            }
            return;
        }

        case MSG_ACTION:
            onAction(msg, len, seq);
            return;

        case MSG_ARM_TARGET: {
            ArmTargetPayload p;
            if (!readPayload(msg, len, p)) {
                ack(h.type, seq, ST_BAD_LENGTH);
                return;
            }
            // The only fire-and-forget command that ACKs a bad value: targets
            // must be finite and within +-link.arm_limit_rad.
            const float lim = _robot.params().get(P_LINK_ARM_LIMIT);
            if (!isfinite(p.left) || !isfinite(p.right) || fabsf(p.left) > lim || fabsf(p.right) > lim) {
                ack(h.type, seq, ST_BAD_ARG);
                return;
            }
            if (takeMotion(h.type, seq)) {
                _robot.setArmTarget(p.left, p.right);
            }
            return;
        }

        case MSG_DRIVE: {
            DrivePayload p;
            if (!readPayload(msg, len, p)) {
                ack(h.type, seq, ST_BAD_LENGTH);
                return;
            }
            if (!isfinite(p.left) || !isfinite(p.right)) {
                ack(h.type, seq, ST_BAD_ARG);
                return;
            }
            float l = p.left < -1.0f ? -1.0f : (p.left > 1.0f ? 1.0f : p.left);
            float r = p.right < -1.0f ? -1.0f : (p.right > 1.0f ? 1.0f : p.right);
            if (takeMotion(h.type, seq)) {
                _robot.setDrive(l, r);
            }
            return;
        }

        case MSG_PARAM_GET: {
            ParamGetPayload p;
            if (!readPayload(msg, len, p)) {
                ack(h.type, seq, ST_BAD_LENGTH);
                return;
            }
            ParamValuePayload v;
            if (!fillParamValue(_robot.params(), p.id, v)) {
                ack(h.type, seq, ST_UNKNOWN_PARAM, p.id);
                return;
            }
            send(MSG_PARAM_VALUE, HF_REPLY, seq, &v, sizeof(v));
            return;
        }

        case MSG_PARAM_SET: {
            ParamSetPayload p;
            if (!readPayload(msg, len, p)) {
                ack(h.type, seq, ST_BAD_LENGTH);
                return;
            }
            uint8_t st = setParamRecorded(_robot, p.id, p.value, nullptr);
            if (st != ST_OK) {
                ack(h.type, seq, st, p.id);
                return;
            }
            ParamValuePayload v;
            fillParamValue(_robot.params(), p.id, v);
            send(MSG_PARAM_VALUE, HF_REPLY, seq, &v, sizeof(v));
            return;
        }

        case MSG_PARAM_LIST: {
            ParamGetPayload p;
            p.id = 0;
            readPayload(msg, len, p);  // optional: missing payload lists everything
            uint16_t start = p.id == 0 ? 1 : p.id;
            if (start > ParamRegistry::count()) {
                ack(h.type, seq, ST_UNKNOWN_PARAM, p.id);
                return;
            }
            if (_list.active) {
                ack(h.type, seq, ST_BUSY);
                return;
            }
            _list.active = true;
            _list.seq = seq;
            _list.nextId = start;
            pumpJobs();
            return;
        }

        case MSG_PARAM_STORE: {
            ParamStorePayload p;
            if (!readPayload(msg, len, p)) {
                ack(h.type, seq, ST_BAD_LENGTH);
                return;
            }
            if (p.op > PSTORE_DEFAULTS) {
                ack(h.type, seq, ST_BAD_ARG, p.op);
                return;
            }
            ack(h.type, seq, _robot.paramStore(p.op), p.op);
            return;
        }

        case MSG_MARK: {
            MarkPayload p;
            if (!readPayload(msg, len, p)) {
                ack(h.type, seq, ST_BAD_LENGTH);
                return;
            }
            size_t tlen = 0;
            const uint8_t* t = tailData(msg, len, sizeof(MarkPayload), tlen);
            uint32_t idx = _robot.events().record(telemetry::EV_MARK, (float)p.code, 0.0f, now,
                                                  (const char*)t, t ? tlen : 0);
            ack(h.type, seq, ST_OK, (int32_t)idx);
            return;
        }

        case MSG_DUMP:
            onDump(msg, len, seq);
            return;

        case MSG_DUMP_CANCEL:
            onDumpCancel(seq);
            return;

        case MSG_SCHEMA_GET:
            onSchemaGet(msg, len, seq);
            return;

        case MSG_REBOOT: {
            RebootPayload p;
            if (!readPayload(msg, len, p)) {
                ack(h.type, seq, ST_BAD_LENGTH);
                return;
            }
            if (p.magic != REBOOT_MAGIC) {
                ack(h.type, seq, ST_BAD_ARG);
                return;
            }
            // Never reboot under the robot: arms could be loaded, and a reboot
            // must not silently clear a latched e-stop.
            uint8_t st = ST_OK;
            if (_robot.otaActive()) {
                st = ST_BUSY;
            } else if (_robot.arbiter().estopped()) {
                st = ST_ESTOPPED;
            } else if (!_robot.motionIdle()) {
                st = ST_NOT_ALLOWED;
            }
            ack(h.type, seq, st);
            if (st == ST_OK) {
                _robot.requestReboot(500);
            }
            return;
        }

        case MSG_EVENTS_GET: {
            EventsGetPayload p;
            if (!readPayload(msg, len, p)) {
                ack(h.type, seq, ST_BAD_LENGTH);
                return;
            }
            if (_evReplay.active) {
                ack(h.type, seq, ST_BUSY);
                return;
            }
            _evReplay.active = true;
            _evReplay.seq = seq;
            _evReplay.cursor = p.since_index;
            _evReplay.last = _robot.events().newestIndex();
            _evReplay.sent = 0;
            pumpJobs();
            return;
        }

        case MSG_OTA_BEGIN: {
            OtaBeginPayload p;
            if (!readPayload(msg, len, p)) {
                ack(h.type, seq, ST_BAD_LENGTH);
                return;
            }
            // Allowed while e-stopped (motors are stopped then); not while
            // anything moves, and not while a post-OTA reboot is pending.
            uint8_t st;
            if (_robot.rebootPending()) {
                st = ST_BUSY;
            } else if (!_robot.motionIdle()) {
                st = ST_NOT_ALLOWED;
            } else {
                st = _robot.otaBegin(p.size, p.sha256);
            }
            ack(h.type, seq, st, 0);
            return;
        }

        case MSG_OTA_DATA: {
            OtaDataPayload p;
            if (!readPayload(msg, len, p)) {
                ack(h.type, seq, ST_BAD_LENGTH);
                return;
            }
            size_t dlen = 0;
            const uint8_t* d = tailData(msg, len, sizeof(OtaDataPayload), dlen);
            OtaStatusPayload r;
            r.received = 0;
            r.status = _robot.otaData(p.offset, d, d ? dlen : 0, &r.received);
            send(MSG_OTA_STATUS, HF_REPLY, seq, &r, sizeof(r));
            return;
        }

        case MSG_OTA_END:
            ack(h.type, seq, _robot.otaEnd());
            return;

        case MSG_OTA_ABORT:
            _robot.otaAbort();
            ack(h.type, seq, ST_OK);
            return;

        default:
            ack(h.type, seq, ST_UNKNOWN_TYPE);
            return;
    }
}

void LinkSession::onAction(const uint8_t* msg, size_t len, uint16_t seq) {
    ActionPayload a;
    if (!readPayload(msg, len, a)) {
        ack(MSG_ACTION, seq, ST_BAD_LENGTH);
        return;
    }
    const uint32_t now = _robot.nowMs();
    ControlArbiter& arb = _robot.arbiter();
    uint8_t st = ST_OK;
    bool repeat = false;  // ESTOP while latched / CLEAR while clear: ACK only

    switch (a.action) {
        case ACT_ESTOP: {
            // EV_ESTOP source: 1 = bridge screen (bridge-originated seq range
            // or arg0 == 1), otherwise 0 = link. Repeats are idempotent (the
            // bridge resends until it sees this ACK).
            uint8_t src = (seq >= BRIDGE_SEQ_FIRST || a.arg0 == 1.0f) ? 1 : 0;
            repeat = arb.estopped();
            arb.estop(src, now);
            break;
        }
        case ACT_CLEAR_ESTOP:
            repeat = !arb.estopped();
            arb.clearEstop(now);
            break;
        case ACT_RELEASE:
            arb.release(_source, now);
            break;
        case ACT_BALANCE_START:
        case ACT_BALANCE_STOP:
        case ACT_SELF_RIGHT:
        case ACT_ARMS_HOME:
        case ACT_SET_ZERO:
            if (!takeMotion(MSG_ACTION, seq)) {
                return;  // ACK already sent
            }
            st = _robot.action(a.action, a.arg0, a.arg1);
            break;
        case ACT_MOTORS_OFF:
            st = _robot.action(a.action, a.arg0, a.arg1);
            break;
        case ACT_BALANCE_ARM_OFFSET:
            st = setParamRecorded(_robot, P_ND_OFFSET_L, a.arg0, nullptr);
            if (st == ST_OK) {
                st = setParamRecorded(_robot, P_ND_OFFSET_R, a.arg1, nullptr);
            }
            break;
        case ACT_WIFI_ENABLE:
            if (!isfinite(a.arg0)) {
                st = ST_BAD_ARG;
            } else {
                st = setParamRecorded(_robot, P_WIFI_ENABLED, a.arg0 != 0.0f ? 1.0f : 0.0f, nullptr);
            }
            break;
        default:
            st = ST_BAD_ARG;
            break;
    }
    if (st == ST_OK && !repeat) {
        _robot.events().record(telemetry::EV_ACTION, (float)a.action, isfinite(a.arg0) ? a.arg0 : 0.0f, now);
    }
    ack(MSG_ACTION, seq, st, a.action);
}

void LinkSession::onSchemaGet(const uint8_t* msg, size_t len, uint16_t seq) {
    SchemaGetPayload p;
    if (!readPayload(msg, len, p)) {
        ack(MSG_SCHEMA_GET, seq, ST_BAD_LENGTH);
        return;
    }
    const uint32_t total = (uint32_t)telemetry::SCHEMA_JSON_LEN;
    if (p.offset > total) {
        ack(MSG_SCHEMA_GET, seq, ST_BAD_ARG, (int32_t)total);
        return;
    }
    size_t cap = _out.maxMessage();
    if (cap > MAX_MESSAGE) {
        cap = MAX_MESSAGE;
    }
    const size_t overhead = HEADER_SIZE + sizeof(SchemaChunkHeader);
    if (cap <= overhead) {
        return;  // link MTU too small to carry anything
    }
    size_t chunk = total - p.offset;
    if (chunk > cap - overhead) {
        chunk = cap - overhead;
    }
    SchemaChunkHeader ch;
    ch.offset = p.offset;
    ch.total = total;
    uint8_t flags = HF_REPLY;
    if (p.offset + chunk >= total) {
        flags |= HF_LAST;
    }
    send(MSG_SCHEMA_CHUNK, flags, seq, &ch, sizeof(ch), telemetry::SCHEMA_JSON + p.offset, chunk);
}

void LinkSession::onDump(const uint8_t* msg, size_t len, uint16_t seq) {
    DumpPayload p;
    if (!readPayload(msg, len, p)) {
        ack(MSG_DUMP, seq, ST_BAD_LENGTH);
        return;
    }
    if (!_streaming) {
        ack(MSG_DUMP, seq, ST_NOT_ALLOWED);  // WiFi: use GET /api/telemetry
        return;
    }
    if (_dump.active) {
        DumpEndPayload e;
        memset(&e, 0, sizeof(e));
        e.status = ST_BUSY;
        send(MSG_DUMP_END, HF_REPLY | HF_LAST, seq, &e, sizeof(e));
        return;
    }
    TelemetryRing& ring = _robot.telemetry();
    uint32_t oldest = ring.oldestSeq();
    uint32_t newest = ring.newestSeq();
    _dump = DumpJob();
    _dump.active = true;
    _dump.seq = seq;
    if (newest == 0) {
        finishDump(ST_OK, seq);
        return;
    }
    uint32_t start = (p.from_seq == 0 || p.from_seq < oldest) ? oldest : p.from_seq;
    uint32_t last = newest;
    if (p.max_count > 0 && (uint64_t)start + p.max_count - 1 < last) {
        last = start + p.max_count - 1;
    }
    _dump.next = start;
    _dump.last = last;
    if (start > last) {
        finishDump(ST_OK, seq);
        return;
    }
    pumpJobs();
}

void LinkSession::onDumpCancel(uint16_t seq) {
    if (_dump.active) {
        finishDump(ST_BUSY, seq);
        return;
    }
    DumpEndPayload e;
    memset(&e, 0, sizeof(e));
    e.status = ST_OK;
    send(MSG_DUMP_END, HF_REPLY | HF_LAST, seq, &e, sizeof(e));
}

void LinkSession::finishDump(uint8_t status, uint16_t seq) {
    DumpEndPayload e;
    e.count = _dump.count;
    e.first_seq = _dump.firstSeq;
    e.last_seq = _dump.lastSeq;
    e.status = status;
    _dump = DumpJob();
    send(MSG_DUMP_END, HF_REPLY | HF_LAST, seq, &e, sizeof(e));
}

// ---------------------------------------------------------------------------
// Pumping
// ---------------------------------------------------------------------------

void LinkSession::pump() {
    if (_streaming) {
        pumpStatus();
        pumpLiveEvents();
    }
    pumpJobs();
    if (_streaming) {
        pumpTelem();
        pumpLogs();
    }
}

void LinkSession::pumpJobs() {
    for (int i = 0; i < MAX_JOB_MSGS_PER_PUMP; i++) {
        if (_out.freeSlots() <= RESERVE_JOBS) {
            return;
        }
        bool progressed = false;
        if (_list.active) {
            progressed = stepParamList();
        } else if (_evReplay.active) {
            progressed = stepEventReplay();
        } else if (_dump.active) {
            progressed = stepDump();
        }
        if (!progressed) {
            return;
        }
    }
}

void LinkSession::pumpStatus() {
    uint32_t now = _robot.nowMs();
    if (_statusSentOnce && (now - _lastStatusMs) < STATUS_PERIOD_MS) {
        return;
    }
    if (_out.maxMessage() < HEADER_SIZE + sizeof(StatusPayload) || _out.freeSlots() < 2) {
        return;
    }
    StatusPayload st;
    memset(&st, 0, sizeof(st));
    _robot.fillStatus(st);
    st.telem_dropped = _telemDropped;
    if (send(MSG_STATUS, 0, _txSeq, &st, sizeof(st))) {
        _txSeq++;
        _lastStatusMs = now;
        _statusSentOnce = true;
    }
}

void LinkSession::pumpLiveEvents() {
    for (int i = 0; i < MAX_EVENTS_PER_PUMP; i++) {
        if (_out.freeSlots() < 2) {
            return;
        }
        EventEntry e;
        if (_robot.events().copySince(_eventCursor, &e, 1) == 0) {
            return;
        }
        if (!send(MSG_EVENT, 0, _txSeq, &e.ev, sizeof(e.ev), e.text, e.textLen)) {
            return;
        }
        _txSeq++;
        _eventCursor = e.ev.index;
    }
}

size_t LinkSession::packSamples(uint8_t* buf, size_t cap, uint32_t& next, uint32_t last, uint32_t step,
                                size_t maxCount, uint32_t* firstSent, uint32_t* lastSent, uint32_t* skipped) {
    TelemetryRing& ring = _robot.telemetry();
    size_t count = 0;
    uint8_t* p = buf + sizeof(TelemHeader);
    while (count < maxCount && next <= last &&
           (size_t)(p - buf) + telemetry::SAMPLE_SIZE <= cap) {
        Sample s;
        if (ring.copySeq(next, &s)) {
            memcpy(p, &s, telemetry::SAMPLE_SIZE);
            p += telemetry::SAMPLE_SIZE;
            if (count == 0 && firstSent) {
                *firstSent = next;
            }
            if (lastSent) {
                *lastSent = next;
            }
            count++;
        } else if (skipped) {
            (*skipped)++;
        }
        next += step;
    }
    TelemHeader th;
    th.count = (uint8_t)count;
    th.reserved = 0;
    th.sample_size = (uint16_t)telemetry::SAMPLE_SIZE;
    memcpy(buf, &th, sizeof(th));
    return count;
}

void LinkSession::pumpTelem() {
    if (!_stream) {
        return;
    }
    TelemetryRing& ring = _robot.telemetry();
    const uint32_t newest = ring.newestSeq();
    if (newest <= _telemCursor) {
        return;
    }
    const uint32_t d = _divider ? _divider : 1;
    const uint32_t oldest = ring.oldestSeq();
    if (oldest > 0 && _telemCursor + 1 < oldest) {
        // Fell behind the ring (cannot normally happen): count what is gone.
        _telemDropped += (oldest - 1) / d - _telemCursor / d;
        _telemCursor = oldest - 1;
    }
    const size_t k = samplesPerMessage();
    for (int m = 0; m < MAX_TELEM_MSGS_PER_PUMP; m++) {
        uint32_t pending = newest / d - _telemCursor / d;
        if (pending == 0) {
            return;
        }
        uint32_t first = (_telemCursor / d + 1) * d;
        if (k == 0) {
            _telemDropped += pending;  // MTU too small for even one sample
            _telemCursor = newest;
            return;
        }
        bool due = pending >= k || (newest - first) >= TELEM_MAX_LATENCY_TICKS;
        if (!due) {
            return;
        }
        if (_out.freeSlots() <= RESERVE_LIVE) {
            _telemDropped += pending;  // never block control: drop and move on
            _telemCursor = newest;
            return;
        }
        size_t n = pending < k ? pending : k;
        uint32_t next = first;
        uint32_t skipped = 0;
        uint32_t last = first + (uint32_t)(n - 1) * d;
        size_t cnt = packSamples(payloadPtr(), MAX_MESSAGE - HEADER_SIZE, next, last, d, n, nullptr, nullptr,
                                 &skipped);
        _telemCursor = last;
        _telemDropped += skipped;
        if (cnt == 0) {
            continue;
        }
        size_t plen = sizeof(TelemHeader) + cnt * telemetry::SAMPLE_SIZE;
        if (send(MSG_TELEM, 0, _txSeq, payloadPtr(), plen)) {
            _txSeq++;
            _telemSent += (uint32_t)cnt;
        } else {
            _telemDropped += (uint32_t)cnt;
        }
    }
}

void LinkSession::pumpLogs() {
    if (!_logs) {
        return;
    }
    for (int i = 0; i < MAX_LOGS_PER_PUMP; i++) {
        LogPayload hdr;
        char text[160];
        size_t tlen = 0;
        if (!_robot.popLog(hdr, text, sizeof(text), &tlen)) {
            return;
        }
        if (_out.freeSlots() <= RESERVE_LIVE) {
            continue;  // drop the line
        }
        size_t cap = _out.maxMessage();
        if (cap > MAX_MESSAGE) {
            cap = MAX_MESSAGE;
        }
        if (cap <= HEADER_SIZE + sizeof(LogPayload)) {
            continue;
        }
        if (tlen > cap - HEADER_SIZE - sizeof(LogPayload)) {
            tlen = cap - HEADER_SIZE - sizeof(LogPayload);
        }
        if (send(MSG_LOG, 0, _txSeq, &hdr, sizeof(hdr), text, tlen)) {
            _txSeq++;
        }
    }
}

bool LinkSession::stepDump() {
    TelemetryRing& ring = _robot.telemetry();
    uint32_t oldest = ring.oldestSeq();
    if (oldest > 0 && _dump.next < oldest) {
        _dump.next = oldest;  // overwritten while dumping
    }
    if (_dump.next > _dump.last) {
        finishDump(ST_OK, _dump.seq);
        return true;
    }
    size_t k = samplesPerMessage();
    if (k == 0) {
        finishDump(ST_FAILED, _dump.seq);
        return true;
    }
    uint32_t saved = _dump.next;
    uint32_t firstSent = 0, lastSent = 0;
    size_t cnt = packSamples(payloadPtr(), MAX_MESSAGE - HEADER_SIZE, _dump.next, _dump.last, 1, k, &firstSent,
                             &lastSent, nullptr);
    if (cnt == 0) {
        return true;  // everything in range was gone; next step finishes
    }
    size_t plen = sizeof(TelemHeader) + cnt * telemetry::SAMPLE_SIZE;
    if (!send(MSG_DUMP_DATA, HF_REPLY | HF_REPLAY, _dump.seq, payloadPtr(), plen)) {
        _dump.next = saved;  // retry later
        return false;
    }
    if (_dump.count == 0) {
        _dump.firstSeq = firstSent;
    }
    _dump.lastSeq = lastSent;
    _dump.count += (uint32_t)cnt;
    return true;
}

bool LinkSession::stepParamList() {
    const uint16_t count = ParamRegistry::count();
    if (_list.nextId == 0 || _list.nextId > count) {
        _list = ListJob();
        return false;
    }
    ParamValuePayload v;
    fillParamValue(_robot.params(), _list.nextId, v);
    uint8_t flags = HF_REPLY;
    if (_list.nextId == count) {
        flags |= HF_LAST;
    }
    if (!send(MSG_PARAM_VALUE, flags, _list.seq, &v, sizeof(v))) {
        return false;
    }
    _list.nextId++;
    if (_list.nextId > count) {
        _list = ListJob();
    }
    return true;
}

bool LinkSession::stepEventReplay() {
    EventEntry e;
    size_t n = _robot.events().copySince(_evReplay.cursor, &e, 1);
    if (n == 0 || e.ev.index > _evReplay.last) {
        uint16_t seq = _evReplay.seq;
        uint32_t sent = _evReplay.sent;
        _evReplay = EventReplayJob();
        ack(MSG_EVENTS_GET, seq, ST_OK, (int32_t)sent, HF_LAST);
        return true;
    }
    if (!send(MSG_EVENT, HF_REPLY, _evReplay.seq, &e.ev, sizeof(e.ev), e.text, e.textLen)) {
        return false;
    }
    _evReplay.cursor = e.ev.index;
    _evReplay.sent++;
    return true;
}

}  // namespace robot
}  // namespace jrs
