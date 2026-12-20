#pragma once
#include <Arduino.h>
#include "../config.h"
#include "../radar/ld2450.h"

enum class ServoTrackMode : uint8_t {
    HIGHEST_THREAT = 0,
    NEAREST        = 1,
    AVERAGE        = 2
};

enum class ServoState : uint8_t {
    IDLE,       // no target, or hold time expired
    TRACKING,   // target visible (or held through a dropped frame)
    SEARCHING   // reserved — not implemented, kept for web UI compatibility
};

class ServoTracker {
public:
    void begin();
    void update(const LD2450& radar);
    void sweep();  // diagnostic: full-speed A → stop → B → stop. Blocks; run from its own task.

    // Tracked azimuth mapped to 0-180° (90 = straight ahead) for the web UI.
    // The servo is continuous-rotation, so this is NOT a servo shaft angle.
    float           displayAngleDeg() const { return _targetAzimuth + 90.0f; }
    ServoTrackMode  mode()            const { return _mode; }
    ServoState      state()           const { return _state; }
    bool            sweeping()        const { return _sweeping; }
    // True while the output is far enough from neutral that the turret actually rotates.
    bool            turning()         const { return fabsf(_currentDeviation) > 15.0f; }
    bool            inCooldown()      const { return _faultUntilMs && (int32_t)(millis() - _faultUntilMs) < 0; }
    void            setMode(ServoTrackMode m) { _mode = m; }
    void            setStopTrim(int us);   // persisted in NVS

private:
    volatile ServoTrackMode _mode      = ServoTrackMode::HIGHEST_THREAT;
    ServoState     _state             = ServoState::IDLE;
    float          _targetAzimuth     = 0.0f;   // filtered azimuth
    float          _currentDeviation  = 0.0f;   // µs actually output (after slew limit)
    uint32_t       _lastUpdateMs      = 0;
    int            _lastOutUs         = 0;      // last pulse written (skip redundant writes)
    int            _lastTargetDev     = 0;      // last commanded target, reused during hold
    bool           _inDeadband        = false;
    uint32_t       _lastTargetMs      = 0;
    uint32_t       _lastSeq           = 0;
    volatile int   _stopTrim          = SERVO_STOP_TRIM;
    volatile bool  _sweeping          = false;
    // ghost / runaway protection
    uint8_t        _confirm           = 0;      // consecutive frames with a target (acquisition)
    uint32_t       _confirmSeq        = 0;
    uint32_t       _lastSettledMs     = 0;      // last time the turret was idle or inside the deadband
    uint32_t       _faultUntilMs      = 0;      // radar ignored until then (runaway cooldown)
    uint8_t        _faultCount        = 0;      // consecutive runaways without settling

    // Returns the radar azimuth to track, or NaN if no valid target.
    float selectAzimuth(const LD2450& radar) const;
    float threatScore(const RadarTarget& t) const;
};
