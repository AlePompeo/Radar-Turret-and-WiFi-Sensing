#include "ld2450.h"
#include "../config.h"
#include <string.h>
#include <math.h>

// Frame: AA FF 03 00 | [target0 8B][target1 8B][target2 8B] | 55 CC
// LD2450 coordinate encoding — all fields are sign-magnitude (asymmetric sign-bit polarity):
//   X:     bit15=0 → positive (right),   bit15=1 → negative (left)     [same as Speed]
//   Y:     bit15=1 → positive (forward), bit15=0 → negative (behind)   [inverted]
//   Speed: bit15=0 → positive (receding),bit15=1 → negative (approach)
static constexpr uint8_t FRAME_LEN = 30;
static constexpr uint8_t HDR[4]    = {0xAA, 0xFF, 0x03, 0x00};
static constexpr uint8_t TAL0 = 0x55, TAL1 = 0xCC;

static int16_t decodeCoord(uint8_t lo, uint8_t hi) {
    uint16_t raw = (uint16_t)lo | ((uint16_t)hi << 8);
    if (raw & 0x8000) return  (int16_t)(raw & 0x7FFF);
    return                   -(int16_t)(raw & 0x7FFF);
}

static int16_t decodeSpeed(uint8_t lo, uint8_t hi) {
    uint16_t raw = (uint16_t)lo | ((uint16_t)hi << 8);
    if (raw & 0x8000) return -(int16_t)(raw & 0x7FFF);
    return                    (int16_t)(raw & 0x7FFF);
}

bool LD2450::begin(HardwareSerial& serial) {
    _serial      = &serial;
    _bufIdx      = 0;
    _hasFrame    = false;
    _lastFrameMs = millis();
    bool ok = false;
    for (int attempt = 0; attempt < 2 && !ok; attempt++) {
        ok = configure();
        if (!ok) delay(100);
    }
    Serial.printf("[RADAR] config %s\n", ok ? "acknowledged" : "NOT acknowledged (running with sensor defaults)");
    return ok;
}

// Sends one config frame and waits for its ACK:
//   FD FC FB FA | len(2) | cmd_lo 0x01 | status(2, 0 = OK) | ... | 04 03 02 01
bool LD2450::sendCmd(const uint8_t* frame, size_t len, uint8_t cmd) {
    static constexpr uint8_t H[4] = {0xFD, 0xFC, 0xFB, 0xFA};
    while (_serial->available()) _serial->read();   // drop streaming data frames
    _serial->write(frame, len);

    uint8_t  ack[32];
    size_t   idx = 0, need = 0;
    uint32_t t0  = millis();
    while (millis() - t0 < 200) {
        if (!_serial->available()) { delay(1); continue; }
        uint8_t b = _serial->read();
        if (idx < 4) {                       // hunt for the ACK header
            if (b == H[idx]) ack[idx++] = b;
            else if (b == H[0]) { ack[0] = b; idx = 1; }
            else idx = 0;
            continue;
        }
        if (idx < sizeof(ack)) ack[idx++] = b;
        if (idx == 6) {
            need = 6u + (ack[4] | (ack[5] << 8)) + 4u;
            if (need > sizeof(ack)) return false;
        }
        if (need && idx >= need) break;
    }
    return need && idx >= need && ack[6] == cmd && ack[7] == 0x01 && ack[8] == 0 && ack[9] == 0;
}

bool LD2450::configure() {
    // Config frame: [FD FC FB FA] [len_lo len_hi] [cmd_lo cmd_hi] [value...] [04 03 02 01]
    static const uint8_t kEnterCfg[]     = {0xFD,0xFC,0xFB,0xFA, 0x04,0x00, 0xFF,0x00, 0x01,0x00, 0x04,0x03,0x02,0x01};
    static const uint8_t kMultiTgt[]     = {0xFD,0xFC,0xFB,0xFA, 0x02,0x00, 0x90,0x00, 0x04,0x03,0x02,0x01};
    // Region filter OFF (type 0x0000 + 24 zero bytes of coordinates): full field of view.
    // Per the LD2450 protocol the "set region" command word is 0xC2.
    static const uint8_t kNoZoneFilter[] = {0xFD,0xFC,0xFB,0xFA, 0x1C,0x00, 0xC2,0x00, 0x00,0x00,
                                            0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
                                            0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
                                            0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
                                            0x04,0x03,0x02,0x01};
    static const uint8_t kExitCfg[]      = {0xFD,0xFC,0xFB,0xFA, 0x02,0x00, 0xFE,0x00, 0x04,0x03,0x02,0x01};

    if (!sendCmd(kEnterCfg, sizeof(kEnterCfg), 0xFF)) return false;
    bool ok  = sendCmd(kMultiTgt,     sizeof(kMultiTgt),     0x90);
    ok      &= sendCmd(kNoZoneFilter, sizeof(kNoZoneFilter), 0xC2);
    sendCmd(kExitCfg, sizeof(kExitCfg), 0xFE);   // always try to leave config mode
    delay(50);
    while (_serial->available()) _serial->read();
    _bufIdx = 0;
    return ok;
}

bool LD2450::update() {
    bool changed = false;

    // Bulk reads: HardwareSerial::read() per byte takes the IDF UART mutex each time
    // (~30 µs/byte measured on the ESP32); read(buf, n) takes it once per chunk.
    uint8_t chunk[64];
    int avail;
    while ((avail = _serial->available()) > 0) {
        size_t got = _serial->read(chunk, avail < (int)sizeof(chunk) ? (size_t)avail : sizeof(chunk));
        if (got == 0) break;
        _rxBytes += got;

        for (size_t k = 0; k < got; k++) {
            uint8_t b = chunk[k];

            if (_bufIdx < 4) {               // header hunt: O(1) per byte, no memmove
                if (b == HDR[_bufIdx]) _buf[_bufIdx++] = b;
                else if (b == HDR[0])  { _buf[0] = b; _bufIdx = 1; }
                else                   _bufIdx = 0;
                continue;
            }

            _buf[_bufIdx++] = b;
            if (_bufIdx == FRAME_LEN) {
                _bufIdx = 0;
                if (_buf[28] == TAL0 && _buf[29] == TAL1) {
                    parseFrame();
                    _lastFrameMs = millis();
                    _hasFrame    = true;
                    _frameSeq++;
                    changed      = true;
                }
            }
        }
    }

    // Watchdog: stale targets would keep the buzzer and servo active forever.
    if (_hasFrame && (millis() - _lastFrameMs) > RADAR_TIMEOUT_MS) {
        memset(_targets, 0, sizeof(_targets));
        _hasFrame = false;
        changed   = true;
        Serial.println("[RADAR] no frames — targets cleared");
    }
    return changed;
}

void LD2450::parseFrame() {
    // Computed once at first call — RADAR_AZIMUTH_OFFSET_DEG is a compile-time constant.
    static const float kCos = cosf(RADAR_AZIMUTH_OFFSET_DEG * 0.017453f);
    static const float kSin = sinf(RADAR_AZIMUTH_OFFSET_DEG * 0.017453f);

    for (uint8_t i = 0; i < MAX_TARGETS; i++) {
        uint8_t base = 4 + i * 8;
        int16_t x    = decodeSpeed(_buf[base],   _buf[base+1]);
        int16_t y    = decodeCoord(_buf[base+2], _buf[base+3]);

        if (x == 0 && y == 0) {              // empty slot: skip the trig work
            _targets[i] = {};
            continue;
        }
        int16_t  spd = decodeSpeed(_buf[base+4], _buf[base+5]);
        uint16_t res = (uint16_t)(_buf[base+6] | (_buf[base+7] << 8));

        int16_t xc = (int16_t)(x * kCos - y * kSin);
        int16_t yc = (int16_t)(x * kSin + y * kCos);

        // Compute dist and angle once here — all callers read the cached values.
        float dist  = sqrtf((float)xc*xc + (float)yc*yc);
        float angle = atan2f((float)xc, (float)yc) * 57.2958f;
        bool  valid = dist >= RADAR_MIN_DIST_MM;

        _targets[i] = {xc, yc, spd, res, valid, dist, angle};
    }
#if RADAR_CLUTTER_LEARN
    processClutter(millis());
#endif
}

uint8_t LD2450::clutterCount() const {
    uint8_t n = 0;
    for (const auto& c : _clutter) if (c.used) n++;
    return n;
}

static inline int32_t dist2(int16_t ax, int16_t ay, int16_t bx, int16_t by) {
    int32_t dx = (int32_t)ax - bx, dy = (int32_t)ay - by;
    return dx * dx + dy * dy;
}

void LD2450::storeClutter(int16_t x, int16_t y, uint32_t now) {
    Spot* slot = &_clutter[0];
    for (auto& c : _clutter) { if (!c.used) { slot = &c; break; } if (c.lastMs < slot->lastMs) slot = &c; }
    *slot = {x, y, now, now, 0, true, 0.0f};
    Serial.printf("[RADAR] radar-fixed ghost learned at x=%d y=%d (%.0f mm) -> masked (%u entries)\n",
                  x, y, sqrtf((float)x * x + (float)y * y), (unsigned)clutterCount());
}

void LD2450::addClutter(int16_t x, int16_t y) {
    const int32_t m2 = (int32_t)RADAR_CLUTTER_MATCH_MM * RADAR_CLUTTER_MATCH_MM;
    for (const auto& c : _clutter)                     // already masked here
        if (c.used && dist2(x, y, c.x, c.y) <= m2) return;
    storeClutter(x, y, millis());
}

// Learns echoes that stay put in the RADAR frame while the turret rotates, and masks them.
void LD2450::processClutter(uint32_t now) {
    uint32_t dt = now - _lastFrameClutterMs;
    _lastFrameClutterMs = now;
    if (dt > 250) dt = 250;                                   // after a gap, don't over-credit

    const int32_t match2 = (int32_t)RADAR_CLUTTER_MATCH_MM * RADAR_CLUTTER_MATCH_MM;
    const int32_t mask2  = (int32_t)RADAR_CLUTTER_MASK_MM  * RADAR_CLUTTER_MASK_MM;

    for (auto& c : _clutter)                                  // forget clutter that vanished
        if (c.used && now - c.lastMs > RADAR_CLUTTER_EXPIRE_MS) c.used = false;
    // A radar-fixed echo shows up in EVERY frame (~90 ms apart): a candidate must be matched
    // continuously. Someone who merely passes through the same spot again and again is a person.
    for (auto& c : _cand)
        if (c.used && now - c.lastMs > 500) c.used = false;

    for (uint8_t i = 0; i < MAX_TARGETS; i++) {
        RadarTarget& t = _targets[i];
        if (!t.valid) continue;

        bool masked = false;
        for (auto& c : _clutter)
            if (c.used && dist2(t.x_mm, t.y_mm, c.x, c.y) <= mask2) {
                if (abs((int)t.speed_cms) > RADAR_CLUTTER_RELEASE_SPEED) {   // moving: a real person
                    c.used = false;
                    Serial.printf("[RADAR] masked spot released (target moving %d cm/s)\n", (int)t.speed_cms);
                } else { c.lastMs = now; masked = true; }
            }
        if (masked) { t.valid = false; continue; }

        if (abs((int)t.speed_cms) > RADAR_CLUTTER_MAX_SPEED) continue;   // moving: not clutter

        Spot* m = nullptr;
        for (auto& c : _cand)
            if (c.used && dist2(t.x_mm, t.y_mm, c.x, c.y) <= match2) { m = &c; break; }

        if (!m) {                                             // new candidate (reuse oldest slot)
            Spot* slot = &_cand[0];
            for (auto& c : _cand) { if (!c.used) { slot = &c; break; } if (c.lastMs < slot->lastMs) slot = &c; }
            *slot = {t.x_mm, t.y_mm, now, now, 0, true, _rotDeg};   // anchor stays fixed: drift ⇒ real object
            continue;
        }
        m->lastMs = now;
        if (_turning) m->turnMs += dt;
        if (m->turnMs >= RADAR_CLUTTER_LEARN_MS &&
            fabsf(_rotDeg - m->rot0) >= RADAR_CLUTTER_MIN_ROT_DEG) {
            storeClutter(m->x, m->y, now);
            m->used = false;
            t.valid = false;
        }
    }
}

uint8_t LD2450::activeTargets() const {
    uint8_t n = 0;
    for (const auto& t : _targets) if (t.valid) n++;
    return n;
}

float LD2450::nearestDistance() const {
    float nearest = 1e9f;
    for (const auto& t : _targets)
        if (t.valid) nearest = min(nearest, t.distance_mm());
    return nearest < 1e9f ? nearest : 0.0f;
}
