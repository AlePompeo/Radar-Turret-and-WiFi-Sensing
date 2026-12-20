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
    MANUAL      // driven by the dashboard arrows
};

enum class ServoControl : uint8_t {
    AUTO   = 0,   // follows radar targets (default at every boot)
    MANUAL = 1    // radar ignored, dashboard arrows drive the turret
};

class ServoTracker {
public:
    void begin();
    void update(LD2450& radar);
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
    void            setMode(ServoTrackMode m) { _mode = m; _hasLock = false; }
    // Estimated net rotation since boot, degrees, + = turned right (open loop, from the output).
    float           rotationEstimateDeg() const { return _rotEstDeg; }
    ServoControl    control()         const { return _control; }
    int             stopTrim()        const { return _stopTrim; }
    void            setControl(ServoControl c);        // AUTO or MANUAL
    // One tap: turn SERVO_MANUAL_STEP_DEG to the left (-1) or right (+1), then stop.
    // Open loop (timed). Repeated taps while moving accumulate. Ignored in AUTO.
    void            manualStep(int dir);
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
    volatile ServoControl _control    = ServoControl::AUTO;
    volatile bool  _resetPending      = false;  // set by setControl(), applied inside update()
    volatile int   _stepDir           = 0;
    volatile uint32_t _stepUntilMs    = 0;      // step pulse ends at this time
    // multi-target lock (keep following the same person)
    bool           _hasLock           = false;
    float          _lockAz            = 0.0f;
    float          _lockDist          = 0.0f;
    uint32_t       _lockSeenMs        = 0;
    float          _rotEstDeg         = 0.0f;
    // ghost / runaway protection
    uint8_t        _confirm           = 0;      // consecutive frames with a target (acquisition)
    uint32_t       _confirmSeq        = 0;
    uint32_t       _lastSettledMs     = 0;      // last time the turret was idle or inside the deadband
    uint32_t       _faultUntilMs      = 0;      // radar ignored until then (runaway cooldown)
    uint8_t        _faultCount        = 0;      // consecutive runaways without settling

    // slew limiter + PWM output (accel/brake in us per second)
    void drive(int targetDeviation, uint32_t now,
               float accel = SERVO_ACCEL_US_PER_S, float brake = SERVO_BRAKE_US_PER_S);
    int  manualDeviation(uint32_t now) const;

    // Returns the radar azimuth to track, or NaN if no valid target.
    float selectAzimuth(const LD2450& radar);
    float          _selX = 0, _selY = 0;     // radar-frame position of the target last selected
    float          _refX = 0, _refY = 0;     // where it was when the turret started chasing it
    bool           _refSet = false;
    float threatScore(const RadarTarget& t) const;
};
