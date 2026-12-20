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
// 1 = print every radar frame that has targets (and the servo state) to Serial, to catch
// ghost targets in the act. Runs in the web task, never in the control loop.
#define DEBUG_RADAR_TRACE 0

// WiFi soft-AP
#define WIFI_SSID        "Sensing"
#define WIFI_PASS        "defence123"

// Radar watchdog: if no valid frame arrives for this long, all targets are
// invalidated (stops buzzer/servo acting on stale data after a cable fault).
#define RADAR_TIMEOUT_MS   500

// Radar-fixed ghost rejection (needs the radar to ride on the turret). A real stationary
// object changes position in the radar frame while the turret turns; an echo from the
// turret/chassis itself does not. A near-static target that stays within RADAR_CLUTTER_MATCH_MM
// of the same radar-frame spot for RADAR_CLUTTER_LEARN_MS of *turret rotation* is learned as
// clutter and masked within RADAR_CLUTTER_MASK_MM. Entries expire if never seen again.
#define RADAR_CLUTTER_LEARN      1
#define RADAR_CLUTTER_LEARN_MS   3000
// ...and the estimated net turret rotation over that time must be at least this. Deliberately
// large: a walking person that the turret follows ALSO stays put in the radar frame, so only a
// long, one-way rotation is trusted here. The faster path is the runaway guard in ServoTracker,
// which learns the target it failed to centre (a followed person gets centred, an echo never does):
#define RADAR_CLUTTER_MIN_ROT_DEG 150.0f
#define RADAR_CLUTTER_MATCH_MM   200
#define RADAR_CLUTTER_MASK_MM    400
#define RADAR_CLUTTER_MAX        4
#define RADAR_CLUTTER_MAX_SPEED  16        // cm/s: faster targets are never learned
#define RADAR_CLUTTER_EXPIRE_MS  180000
// A learned spot is released as soon as a target there moves faster than this (cm/s): echoes
// have ~zero Doppler, a person walking into the masked area does not.
#define RADAR_CLUTTER_RELEASE_SPEED 40
// The runaway guard learns the unsettled target as clutter only if it stayed within this
// distance (radar-frame mm) of where it was when the turret started chasing it:
#define SERVO_GHOST_STAY_MM      150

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
#define SERVO_STOP_TRIM    4      // ±us offset to calibrate this servo's true neutral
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
// Near-field echoes: a body right behind or beside the radar is reported as a CLOSE target in
// front (the antenna is not blind to the rear). The servo ignores targets closer than this;
// buzzer, LEDs and dashboard still show them.
// Far limit for TRACKING only (the dashboard still shows everything). Measured: the room produces
// static multipath echoes at 3.2-4.3 m that the turret would chase one after another.
#define SERVO_MAX_TRACK_DIST_MM  3000
#define SERVO_MIN_TRACK_DIST_MM 1200

// Manual control (dashboard arrows): one tap = one small step, then the turret stops by itself.
// The turret has NO position sensor, so a step is a timed pulse: time = angle / angular speed.
// Calibrate SERVO_DEG_PER_S_* on the real hardware (see README) — the defaults are
// estimates. Taps made while a step is still running add to it (up to SERVO_MANUAL_MAX_STEPS).
#define SERVO_MANUAL_STEP_DEG        5.0f
#define SERVO_DEG_PER_S_RIGHT   21.0f   // turret angular speed at the speed cap, turning right
#define SERVO_DEG_PER_S_LEFT    21.0f   // ... and left (the two caps equalise it roughly)
#define SERVO_MANUAL_MAX_STEPS       5
// Manual steps are short, so they use a much faster ramp than tracking: with the slow tracking
// ramp a left step (cap 110 us) would spend most of its time still accelerating.
#define SERVO_MANUAL_RAMP_US_PER_S   3000
// Percentage of the per-direction tracking speed caps (SERVO_MAX_DEV_*) used while stepping.
// Lower = slower and more precise; scale DEG_PER_S accordingly if you change it.
#define SERVO_MANUAL_SPEED_PCT       100

// Several targets: keep following the one already being tracked. A different target must score
// SERVO_LOCK_BONUS times higher to take over, otherwise two similar people would make the turret
// flip between them on every radar frame. "Same target" = within these gates of the last pick.
#define SERVO_LOCK_AZ_DEG       15.0f
#define SERVO_LOCK_DIST_MM      600.0f
#define SERVO_LOCK_BONUS        1.7f

// Ghost / runaway protection.
// A target must be seen in this many consecutive radar frames before the turret starts to
// move (acquisition only; once tracking there is no extra delay). 1 = react immediately.
#define SERVO_CONFIRM_FRAMES   2
// The radar rides on the turret, so a "target" that follows the radar (chassis/cable echo, or
// the whole room appearing to move while the turret turns) can never be centred and the turret
// would spin forever. If the turret has not settled inside the deadband for this long, it is
// stopped and radar targets are ignored for SERVO_COOLDOWN_MS, then tracking resumes. If it
// happens again before the turret ever settles, the pause doubles (up to SERVO_COOLDOWN_MAX_MS).
#define SERVO_RUNAWAY_MS       5000
#define SERVO_COOLDOWN_MS      3000
#define SERVO_COOLDOWN_MAX_MS  30000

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
