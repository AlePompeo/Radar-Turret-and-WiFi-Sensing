#include "servo_tracker.h"
#include "../config.h"
#include <ESP32Servo.h>
#include <Preferences.h>
#include <math.h>

static Servo       _servo;
static Preferences _prefs;

void ServoTracker::begin() {
    _prefs.begin("servo", true);
    _stopTrim = _prefs.getInt("trim", SERVO_STOP_TRIM);
    _prefs.end();

    _servo.setPeriodHertz(50);
    // attach() returns the LEDC channel number (0 for the first servo), NOT a bool:
    // channel 0 would read as failure. attached() is the reliable check.
    int  ch = _servo.attach(SERVO_PIN, SERVO_MIN_US, SERVO_MAX_US);
    bool ok = _servo.attached();
    Serial.printf("[SERVO] attach GPIO%d stop=%d min=%d max=%d -> %s (LEDC ch %d)\n",
                  SERVO_PIN, SERVO_STOP_US, SERVO_MIN_US, SERVO_MAX_US,
                  ok ? "OK" : "FAIL", ch);
    _lastOutUs = SERVO_STOP_US + _stopTrim;
    _servo.writeMicroseconds(_lastOutUs);
    _lastUpdateMs = millis();
    Serial.printf("[SERVO] stopped (neutral %d us, trim %+d)\n",
                  SERVO_STOP_US + (int)_stopTrim, (int)_stopTrim);
}

void ServoTracker::setControl(ServoControl c) {
    if (c == _control) return;
    _stepUntilMs  = 0;                       // cancel any step in progress
    _control      = c;
    _resetPending = true;
    Serial.printf("[SERVO] control -> %s\n", c == ServoControl::MANUAL ? "MANUAL" : "AUTO");
}

void ServoTracker::manualStep(int dir) {
    if (_control != ServoControl::MANUAL || dir == 0) return;
    dir = dir > 0 ? 1 : -1;
    const float degPerS = (dir > 0 ? SERVO_DEG_PER_S_RIGHT : SERVO_DEG_PER_S_LEFT)
                          * (float)SERVO_MANUAL_SPEED_PCT / 100.0f;
    const uint32_t stepMs = (uint32_t)(SERVO_MANUAL_STEP_DEG / degPerS * 1000.0f);
    const uint32_t now    = millis();

    if (_stepDir == dir && (int32_t)(_stepUntilMs - now) > 0) {      // same way, still moving: add
        uint32_t remaining = _stepUntilMs - now;
        uint32_t maxMs     = stepMs * SERVO_MANUAL_MAX_STEPS;
        if (remaining < maxMs) _stepUntilMs += (remaining + stepMs > maxMs) ? (maxMs - remaining) : stepMs;
    } else {                                                          // new / opposite: start fresh
        _stepUntilMs = 0;
        _stepDir     = dir;
        _stepUntilMs = now + stepMs;
    }
}

int ServoTracker::manualDeviation(uint32_t now) const {
    if ((int32_t)(_stepUntilMs - now) <= 0) return 0;                 // step finished → stop
    // +1 = swing the radar to the RIGHT: same sign tracking uses for a target on the right.
    float sign = (SERVO_INVERT ? -1.0f : 1.0f) * (float)_stepDir;
    int   cap  = sign < 0 ? SERVO_MAX_DEV_NEG : SERVO_MAX_DEV_POS;
    return (int)(sign * (float)cap * (float)SERVO_MANUAL_SPEED_PCT / 100.0f);
}

void ServoTracker::setStopTrim(int us) {
    if (us == _stopTrim) return;
    _stopTrim = us;
    _prefs.begin("servo", false);
    _prefs.putInt("trim", us);
    _prefs.end();
}

void ServoTracker::update(LD2450& radar) {
    if (_sweeping) return;   // diagnostic sweep owns the output

    const uint32_t now = millis();

    if (_resetPending) {                      // control mode changed: restart from a clean state
        _resetPending  = false;
        _state         = ServoState::IDLE;
        _inDeadband    = false;
        _targetAzimuth = 0.0f;
        _lastTargetDev = 0;
        _confirm       = 0;
        _faultUntilMs  = 0;
        _faultCount    = 0;
        _lastSettledMs = now;
    }
    if (_control == ServoControl::MANUAL) {   // radar is ignored; arrows drive the turret
        _state         = ServoState::MANUAL;
        _targetAzimuth = 0.0f;
        drive(manualDeviation(now), now, SERVO_MANUAL_RAMP_US_PER_S, SERVO_MANUAL_RAMP_US_PER_S);
        return;
    }

    float azimuth = selectAzimuth(radar);
    int   targetDeviation = 0;

    // ── Runaway cooldown: turret was stopped because it never settled ──
    if (_faultUntilMs) {
        if ((int32_t)(now - _faultUntilMs) < 0) {
            azimuth = NAN;                       // ignore radar while cooling down
            _confirm = 0;
        } else {
            _faultUntilMs  = 0;
            _lastSettledMs = now;
            Serial.println("[SERVO] cooldown over, tracking resumed");
        }
    }

    // ── Acquisition confirmation: reject one-frame ghosts ──
    bool seen = !isnan(azimuth);
    if (!seen) {
        _confirm = 0;
    } else if (radar.frameSeq() != _confirmSeq) {
        _confirmSeq = radar.frameSeq();
        if (_confirm < 255) _confirm++;
    }
    if (seen && _state != ServoState::TRACKING && _confirm < SERVO_CONFIRM_FRAMES)
        azimuth = NAN;                           // not confirmed yet: keep still

    if (!isnan(azimuth)) {
        // Low-pass once per radar frame (not per 10 ms call), restart on acquisition.
        if (_state != ServoState::TRACKING) {
            _targetAzimuth = azimuth;
            _lastSeq       = radar.frameSeq();
        } else if (radar.frameSeq() != _lastSeq) {
            _lastSeq       = radar.frameSeq();
            _targetAzimuth += SERVO_AZ_ALPHA * (azimuth - _targetAzimuth);
        }
        _lastTargetMs = now;
        _state        = ServoState::TRACKING;

        // Hysteresis deadband: enter stop zone at DEADBAND_DEG, leave only at REACTIVATE_DEG.
        float a = fabsf(_targetAzimuth);
        if (a <= SERVO_DEADBAND_DEG)          _inDeadband = true;
        else if (a >= SERVO_REACTIVATE_DEG)   _inDeadband = false;

        if (!_inDeadband) {
            float dir = SERVO_INVERT ? -1.0f : 1.0f;
            targetDeviation = (int)(dir * SERVO_KP * _targetAzimuth);
            targetDeviation = constrain(targetDeviation, -SERVO_MAX_DEV_NEG, SERVO_MAX_DEV_POS);
        }
        _lastTargetDev = targetDeviation;

        // Runaway guard: tracking but never reaching the deadband for too long.
        if (_inDeadband) { _lastSettledMs = now; _faultCount = 0; _refSet = false; }  // genuinely centred
        else if (!_refSet) { _refX = _selX; _refY = _selY; _refSet = true; }         // chase just began
        if (!_inDeadband && now - _lastSettledMs > SERVO_RUNAWAY_MS) {
            // A person the turret follows ends up centred. A target that is still where it was in the
            // RADAR frame after 5 s of chasing rides with the turret: an echo, not a person.
            float gx = _selX - _refX, gy = _selY - _refY;
            if (_refSet && gx * gx + gy * gy <= (float)SERVO_GHOST_STAY_MM * SERVO_GHOST_STAY_MM)
                radar.addClutter((int16_t)_selX, (int16_t)_selY);
            _refSet = false;
            uint32_t pause = SERVO_COOLDOWN_MS;
            for (uint8_t i = 0; i < _faultCount && pause < SERVO_COOLDOWN_MAX_MS; i++) pause *= 2;
            if (pause > SERVO_COOLDOWN_MAX_MS) pause = SERVO_COOLDOWN_MAX_MS;
            if (_faultCount < 250) _faultCount++;
            Serial.printf("[SERVO] runaway guard: no settle for %u ms (az %.1f deg) -> stop %u ms\n",
                          (unsigned)(now - _lastSettledMs), _targetAzimuth, (unsigned)pause);
            _faultUntilMs  = now + pause;
            _state         = ServoState::IDLE;
            _inDeadband    = false;
            _targetAzimuth = 0.0f;
            _lastTargetDev = 0;
            targetDeviation = 0;
        }

    } else if (_state == ServoState::TRACKING && (now - _lastTargetMs) < SERVO_HOLD_MS) {
        // Bridge dropped radar frames: keep the last command instead of stopping.
        targetDeviation = _lastTargetDev;

    } else {
        _state         = ServoState::IDLE;
        _inDeadband    = false;
        _targetAzimuth = 0.0f;
        _lastTargetDev = 0;
        _lastSettledMs = now;                    // idle counts as settled
        _refSet        = false;
        // targetDeviation stays 0 → servo decelerates to stop via the slew limiter
    }

    drive(targetDeviation, now);
}

void ServoTracker::drive(int targetDeviation, uint32_t now, float accel, float brake) {
    const int stopUs = SERVO_STOP_US + _stopTrim;
    // Time-based slew limiter on OUTPUT: loop-rate independent, brakes faster than it
    // accelerates, and a direction reversal always passes through neutral.
    uint32_t dtMs = now - _lastUpdateMs;
    _lastUpdateMs = now;
    if (dtMs > 50) dtMs = 50;                       // after a stall, don't jump
    float goal = (float)targetDeviation;
    if (_currentDeviation * goal < 0.0f) goal = 0.0f;
    float rate = (fabsf(goal) < fabsf(_currentDeviation)) ? brake : accel;
    float maxStep = rate * (float)dtMs * 0.001f;
    float step    = goal - _currentDeviation;
    if (step >  maxStep) step =  maxStep;
    if (step < -maxStep) step = -maxStep;
    _currentDeviation += step;

    // Open-loop estimate of how far the turret has turned (for ghost-vs-person decisions).
    {   float dirSign = SERVO_INVERT ? -1.0f : 1.0f;      // deviation sign that turns RIGHT
        float right   = _currentDeviation * dirSign;      // >0: turning right, <0: left
        float cap     = right >= 0 ? (SERVO_INVERT ? SERVO_MAX_DEV_NEG : SERVO_MAX_DEV_POS)
                                    : (SERVO_INVERT ? SERVO_MAX_DEV_POS : SERVO_MAX_DEV_NEG);
        float rate    = (right / cap) * (right >= 0 ? SERVO_DEG_PER_S_RIGHT : SERVO_DEG_PER_S_LEFT);
        _rotEstDeg   += rate * (float)dtMs * 0.001f; }

    int outUs = stopUs + (int)lroundf(_currentDeviation);
    if (outUs != _lastOutUs) {                       // skip redundant LEDC writes
        _servo.writeMicroseconds(outUs);
        _lastOutUs = outUs;
    }
}

void ServoTracker::sweep() {
    if (_sweeping) return;
    _sweeping = true;
    const int stopUs = SERVO_STOP_US + _stopTrim;
    Serial.println("[SERVO] sweep start");
    // Continuous rotation: pulse < neutral = one direction, > neutral = the other
    struct { int us; int ms; } steps[] = {
        {SERVO_MIN_US,  600},   // full speed dir A
        {stopUs,        300},   // stop
        {SERVO_MAX_US,  600},   // full speed dir B
        {stopUs,        300},   // stop
    };
    for (auto& s : steps) {
        _servo.writeMicroseconds(s.us);
        Serial.printf("[SERVO] sweep -> %d us\n", s.us);
        vTaskDelay(pdMS_TO_TICKS(s.ms));
    }
    _currentDeviation = 0.0f;   // tracker resumes from neutral
    _lastTargetDev    = 0;
    _lastOutUs        = stopUs;
    _lastUpdateMs     = millis();
    _sweeping         = false;
    Serial.println("[SERVO] sweep done");
}

float ServoTracker::selectAzimuth(const LD2450& radar) {
    const uint32_t now = millis();

    if (_mode == ServoTrackMode::AVERAGE) {
        float sumX = 0, sumY = 0;
        uint8_t n = 0;
        for (uint8_t i = 0; i < LD2450::MAX_TARGETS; i++) {
            const RadarTarget& t = radar.target(i);
            if (!t.valid || t.distance_mm() < SERVO_MIN_TRACK_DIST_MM || t.distance_mm() > SERVO_MAX_TRACK_DIST_MM) continue;
            sumX += t.x_mm; sumY += t.y_mm; n++;
        }
        if (n == 0) return NAN;
        _selX = sumX / n; _selY = sumY / n;
        return atan2f(_selX, _selY) * 57.2958f;
    }

    // THREAT / NEAREST with a lock on the current target, so that several similar people
    // do not make the turret flip between them every frame.
    const RadarTarget* best = nullptr;
    float  bestScore  = -1.0f;
    bool   bestIsLock = false, lockPresent = false;
    for (uint8_t i = 0; i < LD2450::MAX_TARGETS; i++) {
        const RadarTarget& t = radar.target(i);
        if (!t.valid || t.distance_mm() < SERVO_MIN_TRACK_DIST_MM || t.distance_mm() > SERVO_MAX_TRACK_DIST_MM) continue;
        float score = (_mode == ServoTrackMode::NEAREST) ? 1.0e6f / (t.distance_mm() + 1.0f)
                                                         : threatScore(t);
        bool isLock = _hasLock && fabsf(t.angle_deg() - _lockAz)     <= SERVO_LOCK_AZ_DEG &&
                                  fabsf(t.distance_mm() - _lockDist) <= SERVO_LOCK_DIST_MM;
        if (isLock) { lockPresent = true; score *= SERVO_LOCK_BONUS; }
        if (score > bestScore) { bestScore = score; best = &t; bestIsLock = isLock; }
    }

    if (!best) {
        if (_hasLock && (now - _lockSeenMs) > 2 * SERVO_HOLD_MS) _hasLock = false;
        return NAN;
    }
    // The locked person flickered out of the frame while others are visible: wait (the servo
    // holds its command) instead of jumping to somebody else straight away.
    if (_hasLock && !lockPresent && (now - _lockSeenMs) < SERVO_HOLD_MS) return NAN;

    _hasLock     = true;
    _lockAz      = best->angle_deg();
    _lockDist    = best->distance_mm();
    _lockSeenMs  = now;
    _selX = best->x_mm; _selY = best->y_mm;
    (void)bestIsLock;
    return best->angle_deg();
}

float ServoTracker::threatScore(const RadarTarget& t) const {
    float distScore  = 8000.0f / (t.distance_mm() + 1.0f);
    float speedScore = max(0.0f, -(float)t.speed_cms) * 0.05f;
    return distScore + speedScore;
}
