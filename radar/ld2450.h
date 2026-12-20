#pragma once
#include <Arduino.h>
#include "../config.h"

struct RadarTarget {
    int16_t  x_mm;        // negative = left, positive = right
    int16_t  y_mm;        // positive = forward
    int16_t  speed_cms;   // negative = approaching, positive = receding
    uint16_t res_mm;
    bool     valid;
    float    cachedDist;  // precomputed sqrtf — avoids repeated calls per frame
    float    cachedAngle; // precomputed atan2f — avoids repeated calls per frame

    // angle in degrees: 0 = straight ahead, negative = left, positive = right
    float distance_mm() const { return cachedDist; }
    float angle_deg()   const { return cachedAngle; }
};

class LD2450 {
public:
    static constexpr uint8_t MAX_TARGETS = 3;

    // Returns true if the sensor acknowledged the configuration commands.
    bool begin(HardwareSerial& serial);

    // Drains the UART. Returns true when target data changed: a new frame was
    // parsed, or the watchdog invalidated stale targets.
    bool update();

    // Tell the driver whether the turret is currently rotating (enables clutter learning).
    void setTurning(bool t) { _turning = t; }
    // Estimated cumulative turret rotation (deg, + = right) — a real static object only looks
    // 'fixed' in the radar frame if the turret has NOT really turned.
    void setRotation(float deg) { _rotDeg = deg; }
    uint8_t clutterCount() const;
    // Mask a radar-frame position as a fixed ghost (called by the servo's runaway guard).
    void    addClutter(int16_t x, int16_t y);

    const RadarTarget& target(uint8_t i) const { return _targets[i]; }
    uint8_t  activeTargets() const;
    float    nearestDistance() const;          // 0 if no valid targets
    uint32_t frameSeq() const { return _frameSeq; }  // increments per parsed frame
    bool     online() const   { return _hasFrame; }  // frames arriving within timeout
    uint32_t rxBytes() const  { return _rxBytes; }   // raw bytes seen (diagnostics)

private:
    HardwareSerial* _serial = nullptr;
    RadarTarget     _targets[MAX_TARGETS]{};
    uint8_t         _buf[30]{};
    uint8_t         _bufIdx      = 0;
    uint32_t        _lastFrameMs = 0;
    uint32_t        _frameSeq    = 0;
    uint32_t        _rxBytes     = 0;
    bool            _hasFrame    = false;

    struct Spot { int16_t x, y; uint32_t firstMs, lastMs, turnMs; bool used; float rot0; };
    Spot    _cand[6]{};                       // candidate radar-frame-fixed echoes
    Spot    _clutter[RADAR_CLUTTER_MAX]{};    // learned, masked
    bool    _turning       = false;
    float   _rotDeg        = 0.0f;
    uint32_t _lastFrameClutterMs = 0;
    void processClutter(uint32_t now);
    void storeClutter(int16_t x, int16_t y, uint32_t now);

    void parseFrame();
    bool configure();
    bool sendCmd(const uint8_t* frame, size_t len, uint8_t cmd);
};
