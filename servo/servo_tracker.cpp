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

void ServoTracker::setStopTrim(int us) {
    if (us == _stopTrim) return;
    _stopTrim = us;
    _prefs.begin("servo", false);
    _prefs.putInt("trim", us);
    _prefs.end();
}

void ServoTracker::update(const LD2450& radar) {
    if (_sweeping) return;   // diagnostic sweep owns the output

    const int stopUs = SERVO_STOP_US + _stopTrim;
    const uint32_t now = millis();

    float azimuth = selectAzimuth(radar);
    int   targetDeviation = 0;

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

    } else if (_state == ServoState::TRACKING && (now - _lastTargetMs) < SERVO_HOLD_MS) {
        // Bridge dropped radar frames: keep the last command instead of stopping.
        targetDeviation = _lastTargetDev;

    } else {
        _state         = ServoState::IDLE;
        _inDeadband    = false;
        _targetAzimuth = 0.0f;
        _lastTargetDev = 0;
        // targetDeviation stays 0 → servo decelerates to stop via the slew limiter
    }

    // Time-based slew limiter on OUTPUT: loop-rate independent, brakes faster than it
    // accelerates, and a direction reversal always passes through neutral.
    uint32_t dtMs = now - _lastUpdateMs;
    _lastUpdateMs = now;
    if (dtMs > 50) dtMs = 50;                       // after a stall, don't jump
    float goal = (float)targetDeviation;
    if (_currentDeviation * goal < 0.0f) goal = 0.0f;
    float rate = (fabsf(goal) < fabsf(_currentDeviation)) ? SERVO_BRAKE_US_PER_S
                                                          : SERVO_ACCEL_US_PER_S;
    float maxStep = rate * (float)dtMs * 0.001f;
    float step    = goal - _currentDeviation;
    if (step >  maxStep) step =  maxStep;
    if (step < -maxStep) step = -maxStep;
    _currentDeviation += step;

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

float ServoTracker::selectAzimuth(const LD2450& radar) const {
    switch (_mode) {
        case ServoTrackMode::HIGHEST_THREAT: {
            float bestScore = -1.0f;
            const RadarTarget* best = nullptr;
            for (uint8_t i = 0; i < LD2450::MAX_TARGETS; i++) {
                const RadarTarget& t = radar.target(i);
                if (!t.valid) continue;
                float s = threatScore(t);
                if (s > bestScore) { bestScore = s; best = &t; }
            }
            return best ? best->angle_deg() : NAN;
        }
        case ServoTrackMode::NEAREST: {
            float minDist = 1e9f;
            const RadarTarget* nearest = nullptr;
            for (uint8_t i = 0; i < LD2450::MAX_TARGETS; i++) {
                const RadarTarget& t = radar.target(i);
                if (!t.valid) continue;
                float d = t.distance_mm();
                if (d < minDist) { minDist = d; nearest = &t; }
            }
            return nearest ? nearest->angle_deg() : NAN;
        }
        case ServoTrackMode::AVERAGE: {
            float sumX = 0, sumY = 0;
            uint8_t n = 0;
            for (uint8_t i = 0; i < LD2450::MAX_TARGETS; i++) {
                const RadarTarget& t = radar.target(i);
                if (!t.valid) continue;
                sumX += t.x_mm; sumY += t.y_mm; n++;
            }
            if (n == 0) return NAN;
            return atan2f(sumX / n, sumY / n) * 57.2958f;
        }
    }
    return NAN;
}

float ServoTracker::threatScore(const RadarTarget& t) const {
    float distScore  = 8000.0f / (t.distance_mm() + 1.0f);
    float speedScore = max(0.0f, -(float)t.speed_cms) * 0.05f;
    return distScore + speedScore;
}
