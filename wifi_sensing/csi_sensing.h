#pragma once
#include <Arduino.h>
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/portmacro.h"

class CsiSensing {
public:
    void begin();
    // radarBusy: true while the LD2450 sees someone — the room is known occupied,
    // so the baselines must not learn from it. Otherwise they track slow drift.
    void update(bool radarBusy = false);

    bool   humanPresent()  const { return _present; }
    float  presenceScore() const { return _score; }
    float  csiScore()      const { return _csiScore; }
    float  rssiScore()     const { return _rssiScore; }
    int8_t lastRssi()      const { return _lastRssi; }
    bool   csiFresh()      const { return _csiFresh; }
    bool   csiCalibrated() const { return _csiCalib; }
    bool   rssiCalibrated()const { return _rssiCalib; }

    void _onCsi(wifi_csi_info_t* info);

private:
    // CSI variance window
    static constexpr uint8_t  CSI_WIN    = 40;
    static constexpr float    CSI_THRESH = 2.5f;
    static constexpr uint32_t CSI_STALE_MS = 1500;  // no CSI packets for this long → data is stale
    static constexpr float    BASE_ALPHA   = 0.002f; // baseline adaptation per update() when room is quiet

    portMUX_TYPE _csiMux  = portMUX_INITIALIZER_UNLOCKED;
    float    _csiWin[CSI_WIN]{};
    uint8_t  _csiIdx      = 0;
    uint8_t  _csiCount    = 0;
    float    _csiBaseline = 0.0f;
    bool     _csiCalib    = false;
    uint32_t _calStart    = 0;
    float    _csiScore    = 0.0f;
    volatile uint32_t _lastCsiMs = 0;
    bool     _csiFresh    = false;

    // RSSI variance from connected AP clients
    static constexpr uint8_t  RSSI_WIN    = 20;
    static constexpr uint32_t RSSI_PERIOD = 200;  // ms

    float    _rssiWin[RSSI_WIN]{};
    uint8_t  _rssiIdx      = 0;
    uint8_t  _rssiCount    = 0;
    float    _rssiBaseline = 0.0f;
    bool     _rssiCalib    = false;
    uint32_t _lastRssiMs   = 0;
    uint32_t _lastStaMs    = 0;   // last time a station was actually seen
    int8_t   _lastRssi     = -100;
    float    _rssiScore    = 0.0f;

    float  _score   = 0.0f;
    bool   _present = false;

    bool  sampleRssi();
    float variance(const float* buf, uint8_t n) const;
};
