#pragma once

// LD2450 radar – UART2
#define RADAR_RX_PIN     26
#define RADAR_TX_PIN     27
#define RADAR_BAUD       256000
// Mounting angle correction: if targets appear N° to the RIGHT when you're
// directly in front, set this to +N. Applies a 2D rotation to all targets.
#define RADAR_AZIMUTH_OFFSET_DEG  12.0f

// BNO055 IMU – I2C
#define IMU_SDA_PIN      21
#define IMU_SCL_PIN      22

// WS2812 LED strips (8 LEDs each)
#define LED_LEFT_PIN     13
#define LED_RIGHT_PIN    12
#define LED_COUNT        8
#define LED_BRIGHTNESS   40

// Passive buzzer
#define BUZZER_PIN       25
#define BUZZER_LEDC_CH   14   // fixed LEDC channel — must not overlap ESP32Servo channels (0-13)

// WiFi radio mode. CSI is collected on received frames; WIFI_AP_STA is the
// tested configuration. WIFI_AP alone may lower overhead (STA is never used) —
// try it and confirm CSI scores still move before keeping it.
#define WIFI_RADIO_MODE  WIFI_AP_STA

// 1 = every 5 s print worst-case loop time / loop gap, stack headroom and heap.
// Use it to measure on the real board before and after tuning.
#define DEBUG_PERF_LOG   0

// WiFi soft-AP
#define WIFI_SSID        "Sensing"
#define WIFI_PASS        "defence123"

// Radar watchdog: if no valid frame arrives for this long, all targets are
// invalidated (stops buzzer/servo acting on stale data after a cable fault).
#define RADAR_TIMEOUT_MS   500

// Minimum valid target distance — filters near-field ghost echoes after fast departures (mm)
#define RADAR_MIN_DIST_MM  700

// Detection distance thresholds (mm)
#define DIST_NEAR        1000   // < 1 m  → CRITICAL
#define DIST_MEDIUM      3000   // < 3 m  → WARNING
#define DIST_FAR         8000   // < 8 m  → ALERT

// Buzzer tone frequencies (Hz)
#define BUZZ_FREQ_NEAR   2000
#define BUZZ_FREQ_MED    1500
#define BUZZ_FREQ_FAR    1000

// Web push: sent as soon as a new radar frame arrives (event-driven), never
// faster than WEB_MIN_PUSH_MS, and at least every WEB_PUSH_MS (heartbeat for IMU/WiFi data).
#define WEB_PUSH_MS      150
#define WEB_MIN_PUSH_MS  40

// Main I/O loop period (radar poll + servo). The LD2450 frame is fully received
// ~1 ms after it starts, so the poll period is added latency: keep it small.
#define IO_LOOP_MS       5
// BNO055 runs in its own task so I2C clock-stretching can never stall the servo.
#define IMU_PERIOD_MS    20

// SM-S430R continuous rotation servo tracker
#define SERVO_PIN          33      // GPIO for servo signal
#define SERVO_STOP_US      1500   // nominal neutral pulse (servo stops)
#define SERVO_STOP_TRIM    0      // ±us offset to calibrate this servo's true neutral
                                  // if servo drifts CW at rest → increase (e.g. +20)
                                  // if servo drifts CCW at rest → decrease (e.g. -20)
#define SERVO_MIN_US       1000   // full speed direction A
#define SERVO_MAX_US       2000   // full speed direction B
// P-controller: us = SERVO_STOP_US + SERVO_KP * azimuth_deg
#define SERVO_KP               4.0f
#define SERVO_DEADBAND_DEG     8.0f   // stop rotating when within ±8° of center
#define SERVO_REACTIVATE_DEG   14.0f  // resume rotating when error exceeds ±14° (hysteresis)
// After the last target disappears the servo keeps its previous command for this
// long before decelerating. The LD2450 often drops single frames (~100 ms each);
// without this the turret stutters on every missed frame.
#define SERVO_HOLD_MS          250
// Azimuth low-pass applied once per radar frame (1.0 = off). Radar jitter is ~1-2°,
// well inside the deadband, so filtering mostly adds lag (~67 ms at 0.6, 10 frames/s).
#define SERVO_AZ_ALPHA         1.0f
// Set to true if rotation direction is inverted on your mount
#define SERVO_INVERT         true
// Slew limits on the servo OUTPUT, in µs/s (time-based, independent of loop rate).
// ACCEL limits how fast speed builds up; BRAKE is faster so the turret stops promptly
// when centred (less overshoot → ACCEL can stay gentle). Reversing goes through neutral.
#define SERVO_ACCEL_US_PER_S   500
#define SERVO_BRAKE_US_PER_S   1500
// Asymmetric speed caps to compensate physical CW/CCW speed difference of the servo.
// With SERVO_INVERT=true: NEG = left-to-right (physically faster), POS = right-to-left (slower).
// Reduce SERVO_MAX_DEV_NEG until both directions feel equally fast.
#define SERVO_MAX_DEV_POS      110   // slow direction cap (µs from neutral)
#define SERVO_MAX_DEV_NEG       30   // fast direction cap — increase if too slow L→R
