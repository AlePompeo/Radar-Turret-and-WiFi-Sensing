#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <esp_wifi.h>

#include "config.h"
#include "sensor_snapshot.h"
#include "radar/ld2450.h"
#include "imu/bno055_imu.h"
#include "hud/led_hud.h"
#include "buzzer/alert.h"
#include "wifi_sensing/csi_sensing.h"
#include "web/web_server.h"
#include "servo/servo_tracker.h"

static SemaphoreHandle_t gMutex;
static SensorSnapshot    gSnap;

static LD2450        radar;
static IMU           imuSensor;
static LedHud        hud;
static Buzzer        buzzer;
static CsiSensing    csiSensor;
static WebApp        webApp;
static ServoTracker  servoTracker;

static AlertLevel computeAlert(float nearestMm, bool wifiPresent) {
    if (nearestMm > 0 && nearestMm < DIST_NEAR)                 return AlertLevel::NEAR;
    if (nearestMm > 0 && nearestMm < DIST_MEDIUM)               return AlertLevel::MEDIUM;
    if ((nearestMm > 0 && nearestMm < DIST_FAR) || wifiPresent) return AlertLevel::FAR;
    return AlertLevel::NONE;
}

static TaskHandle_t hIO = nullptr, hWeb = nullptr;

#if DEBUG_PERF_LOG
static volatile uint32_t gMaxLoopUs = 0, gMaxGapUs = 0;
// Per-section worst case (µs), split by loops that parsed a radar frame vs idle loops,
// plus a histogram of loop time to separate "rare spike" from "typical cost".
static volatile uint32_t gMaxRadar = 0, gMaxServo = 0, gMaxMutex = 0, gMaxHud = 0;
static volatile uint32_t gMaxFrameLoop = 0, gMaxIdleLoop = 0;
static volatile uint32_t gLoops = 0, gFrameLoops = 0;
static volatile uint64_t gSumUs = 0;
static volatile uint32_t gHist[5] = {0};   // <50, <100, <250, <500, >=500 µs
static inline void perfMax(volatile uint32_t& m, uint32_t v) { if (v > m) m = v; }
#endif

// Core 1, priority 8 — radar poll + servo + HUD + buzzer. Nothing here may block:
// all slow I/O (I2C IMU, WiFi, Serial logging) lives in other tasks.
static void taskIO(void*) {
    TickType_t      lastWake    = xTaskGetTickCount();
    HeadOrientation head{};
    float           lastHudYaw  = 1e9f;
    bool            wifiPresent = false; // refreshed once per loop, a few ms stale is fine
#if DEBUG_PERF_LOG
    uint32_t        prevStart   = micros();
#endif

    for (;;) {
#if DEBUG_PERF_LOG
        uint32_t t0 = micros();
        if (t0 - prevStart > gMaxGapUs) gMaxGapUs = t0 - prevStart;
        prevStart = t0;
#endif
        // Radar read + servo update first — no blocking code in between
        radar.setTurning(servoTracker.turning());
        radar.setRotation(servoTracker.rotationEstimateDeg());
        bool radarChanged = radar.update();   // new frame, or watchdog cleared stale targets
#if DEBUG_PERF_LOG
        uint32_t t1 = micros();
#endif
        servoTracker.update(radar);
#if DEBUG_PERF_LOG
        uint32_t t2 = micros();
#endif

        float      nearest = radar.nearestDistance();
        AlertLevel alert   = computeAlert(nearest, wifiPresent);
        buzzer.setLevel(alert);
        buzzer.update();

        // Single mutex take per loop: publish radar/servo state, fetch IMU + WiFi state
        xSemaphoreTake(gMutex, portMAX_DELAY);
        for (uint8_t i = 0; i < LD2450::MAX_TARGETS; i++)
            gSnap.targets[i] = radar.target(i);
        gSnap.activeTargets  = radar.activeTargets();
        gSnap.nearestMm      = nearest;
        gSnap.alert          = alert;
        gSnap.servoAngleDeg  = servoTracker.displayAngleDeg();
        gSnap.servoMode      = servoTracker.mode();
        gSnap.servoState     = servoTracker.state();
        gSnap.servoCtl       = servoTracker.control();
        head                 = gSnap.head;          // written by taskImu
        wifiPresent          = gSnap.humanPresent;  // written by taskSense
        xSemaphoreGive(gMutex);
#if DEBUG_PERF_LOG
        uint32_t t3 = micros();
#endif

        // Wake the web task right away instead of waiting for its timer.
        if (radarChanged && hWeb) xTaskNotifyGive(hWeb);

        // LEDs: redraw only on new radar data or a >1° head turn (FastLED.show blocks ~1 ms).
        if (radarChanged || fabsf(head.yaw - lastHudYaw) > 1.0f) {
            hud.update(radar, head);
            lastHudYaw = head.yaw;
        }

#if DEBUG_PERF_LOG
        uint32_t t4 = micros();
        uint32_t dt = t4 - t0;
        perfMax(gMaxLoopUs, dt);
        perfMax(gMaxRadar, t1 - t0);  perfMax(gMaxServo, t2 - t1);
        perfMax(gMaxMutex, t3 - t2);  perfMax(gMaxHud,   t4 - t3);
        if (radarChanged) { gFrameLoops++; perfMax(gMaxFrameLoop, dt); } else perfMax(gMaxIdleLoop, dt);
        gLoops++; gSumUs += dt;
        gHist[dt < 50 ? 0 : dt < 100 ? 1 : dt < 250 ? 2 : dt < 500 ? 3 : 4]++;
#endif
        vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(IO_LOOP_MS));
    }
}

// Core 1, priority 4 — BNO055 over I2C. Isolated because the chip stretches the
// I2C clock; a slow read here must never delay the radar/servo loop.
static void taskImu(void*) {
    TickType_t lastWake = xTaskGetTickCount();
    for (;;) {
        HeadOrientation h = imuSensor.read();
        xSemaphoreTake(gMutex, portMAX_DELAY);
        gSnap.head = h;
        xSemaphoreGive(gMutex);
        vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(IMU_PERIOD_MS));
    }
}

// Core 1, priority 3 — CSI variance + RSSI scoring
static void taskSense(void*) {
    for (;;) {
        xSemaphoreTake(gMutex, portMAX_DELAY);
        bool radarBusy = gSnap.activeTargets > 0;
        xSemaphoreGive(gMutex);

        csiSensor.update(radarBusy);

        xSemaphoreTake(gMutex, portMAX_DELAY);
        gSnap.csiScore      = csiSensor.csiScore();
        gSnap.rssiScore     = csiSensor.rssiScore();
        gSnap.presenceScore = csiSensor.presenceScore();
        gSnap.humanPresent  = csiSensor.humanPresent();
        gSnap.lastRssi      = csiSensor.lastRssi();
        xSemaphoreGive(gMutex);

        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

// Core 0, priority 2 — WebSocket push. Event-driven: woken by taskIO on every new
// radar frame (latency ≈ 0), rate-limited, with a WEB_PUSH_MS heartbeat.
static void taskWeb(void*) {
    uint32_t lastPush = 0;
#if DEBUG_PERF_LOG
    uint32_t lastLog = 0;
#endif
    for (;;) {
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(WEB_PUSH_MS));

        uint32_t since = millis() - lastPush;
        if (since < WEB_MIN_PUSH_MS) vTaskDelay(pdMS_TO_TICKS(WEB_MIN_PUSH_MS - since));
        lastPush = millis();

        SensorSnapshot snap;
        xSemaphoreTake(gMutex, portMAX_DELAY);
        snap = gSnap;
        xSemaphoreGive(gMutex);

        webApp.pushUpdate(snap);

#if DEBUG_RADAR_TRACE
        if (snap.activeTargets || snap.servoState != ServoState::IDLE) {
            Serial.printf("[TRACE] %lu act=%u near=%dmm servo=%u az=%.1f",
                          (unsigned long)millis(), (unsigned)snap.activeTargets,
                          (int)snap.nearestMm, (unsigned)snap.servoState, snap.servoAngleDeg - 90.0f);
            for (uint8_t i = 0; i < LD2450::MAX_TARGETS; i++)
                if (snap.targets[i].valid)
                    Serial.printf(" | T%u x=%d y=%d v=%d ang=%.0f", i, snap.targets[i].x_mm,
                                  snap.targets[i].y_mm, snap.targets[i].speed_cms,
                                  snap.targets[i].cachedAngle);
            Serial.println();
        }
#endif

#if DEBUG_PERF_LOG
        if (millis() - lastLog > 5000) {
            lastLog = millis();
            uint32_t n = gLoops ? gLoops : 1;
            Serial.printf("[PERF] loop avg=%uus max=%uus (frame-loops max=%u n=%u | idle-loops max=%u) gap max=%uus\n",
                          (unsigned)(gSumUs / n), (unsigned)gMaxLoopUs, (unsigned)gMaxFrameLoop,
                          (unsigned)gFrameLoops, (unsigned)gMaxIdleLoop, (unsigned)gMaxGapUs);
            Serial.printf("[PERF] section max: radar=%u servo=%u mutex=%u hud=%u us | hist <50:%u <100:%u <250:%u <500:%u >=500:%u\n",
                          (unsigned)gMaxRadar, (unsigned)gMaxServo, (unsigned)gMaxMutex, (unsigned)gMaxHud,
                          (unsigned)gHist[0], (unsigned)gHist[1], (unsigned)gHist[2], (unsigned)gHist[3], (unsigned)gHist[4]);
            Serial.printf("[PERF] stack free IO=%uB web=%uB heap=%u min=%u | radar bytes=%u frames=%u online=%d\n",
                          (unsigned)uxTaskGetStackHighWaterMark(hIO), (unsigned)uxTaskGetStackHighWaterMark(nullptr),
                          ESP.getFreeHeap(), ESP.getMinFreeHeap(),
                          (unsigned)radar.rxBytes(), (unsigned)radar.frameSeq(), (int)radar.online());
            gMaxLoopUs = gMaxGapUs = gMaxRadar = gMaxServo = gMaxMutex = gMaxHud = 0;
            gMaxFrameLoop = gMaxIdleLoop = gLoops = gFrameLoops = 0; gSumUs = 0;
            for (auto& h : gHist) h = 0;
        }
#endif
    }
}

void setup() {
    Serial.begin(115200);

    gMutex = xSemaphoreCreateMutex();   // before anything that can touch gSnap

    Serial2.setRxBufferSize(512);       // must precede begin(); survives long I2C/NVS stalls
    Serial2.begin(RADAR_BAUD, SERIAL_8N1, RADAR_RX_PIN, RADAR_TX_PIN);
    radar.begin(Serial2);

    Wire.begin(IMU_SDA_PIN, IMU_SCL_PIN);
    Wire.setClock(400000);   // BNO055 supports fast mode: shorter bus occupancy per read
    if (!imuSensor.begin()) Serial.println("[WARN] BNO055 not found");

    hud.begin();
    buzzer.begin();

    WiFi.mode(WIFI_RADIO_MODE);
    WiFi.softAP(WIFI_SSID, WIFI_PASS);
    WiFi.setSleep(false);                // after mode(): make sure power-save is really off
    esp_wifi_set_ps(WIFI_PS_NONE);
    Serial.print("[INFO] AP IP: ");
    Serial.println(WiFi.softAPIP());

    csiSensor.begin();
    servoTracker.begin();
    webApp.setServoTracker(&servoTracker);
    webApp.begin();

    // Web first: taskIO notifies it by handle.
    xTaskCreatePinnedToCore(taskWeb,   "taskWeb",   8192, nullptr, 2, &hWeb, 0);
    xTaskCreatePinnedToCore(taskSense, "taskSense", 4096, nullptr, 3, nullptr, 1);
    if (imuSensor.ready())
        xTaskCreatePinnedToCore(taskImu, "taskImu", 3072, nullptr, 4, nullptr, 1);
    xTaskCreatePinnedToCore(taskIO,    "taskIO",    8192, nullptr, 8, &hIO, 1);

    vTaskDelete(nullptr);   // free the Arduino loop task's 8 KB stack; loop() is never used
}

void loop() {}
